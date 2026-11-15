"""轮腿平衡机器人控制器节点（大作业）。

契约（wheel_leg_sim 定义的接口，见文档 09 第 5 节）：
    订阅 /imu           sensor_msgs/Imu         orientation(x,y,z,w) + angular_velocity
    订阅 /joint_states  sensor_msgs/JointState  right1,right2,left1,left2,rightwheel,leftwheel
    订阅 /cmd_vel       geometry_msgs/Twist     目标速度（映射到 LQR 的 v_set / 偏航目标）
    发布 /actuator_cmd  rm_msgs/WheelLegCmd     6 个力矩，顺序 = robot.xml 的 <actuator> = data.ctrl[0..5]

本节点**不含 mujoco**，也不推进仿真，只做两件事：收状态 → 解算 → 发力矩。

【为什么用回调驱动、不用 create_timer】
仿真节点是"指令驱动"的：每收到一条 /actuator_cmd 才 mj_step 一个 dt(0.002 s)，
然后发 /imu + /joint_states。所以控制器要"收到状态就算一次、发一条"，形成
1 状态 = 1 指令 = 1 dt 的闭环。用 timer 按墙钟发，步数就对不上，K 矩阵（按
dt=0.002 离散整定）直接失配。
注意它一次先发 /imu 再发 /joint_states，所以用 /joint_states 的到达作为节拍。
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from geometry_msgs.msg import Twist
from rm_msgs.msg import WheelLegCmd

JOINTS = ('right1', 'right2', 'left1', 'left2', 'rightwheel', 'leftwheel')


def _clip(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def _euler_from_quat(x, y, z, w):
    """四元数 -> (roll, pitch, yaw)，与 robot_info_update.py 的公式完全一致。"""
    t0 = 2.0 * (w * x + y * z)
    t1 = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = 2.0 * (w * y - z * x)
    t2 = max(-1.0, min(1.0, t2))
    pitch = math.asin(t2)

    t3 = 2.0 * (w * z + x * y)
    t4 = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    return roll, pitch, yaw


class WheelLegController(Node):

    def __init__(self):
        super().__init__('wheel_leg_controller')

        # ---------- 参数 ----------
        self.declare_parameter('dt', 0.002)               # 必须等于仿真 timestep
        self.declare_parameter('base_length', 0.1)        # 站桩目标腿长 m
        self.declare_parameter('leg_torque_limit', 6.0)   # robot.xml ctrlrange
        self.declare_parameter('wheel_torque_limit', 2.0)
        self.declare_parameter('v_max', 0.6)              # cmd_vel 限幅 m/s
        self.declare_parameter('w_max', 2.0)              # cmd_vel 限幅 rad/s
        self.declare_parameter('cmd_vel_timeout', 0.5)    # s，断流按 0 处理
        # mode: balance（阶段 3/4：LQR+VMC 全解算） | wheel_pi（阶段 1/2：只做轮速环）
        self.declare_parameter('mode', 'balance')
        # 纯调试用：把 6 个力矩强制为固定值，验证链路（阶段 1）
        self.declare_parameter('zero_torque', False)

        self.dt = float(self.get_parameter('dt').value)
        self.leg_lim = float(self.get_parameter('leg_torque_limit').value)
        self.wheel_lim = float(self.get_parameter('wheel_torque_limit').value)
        self.v_max = float(self.get_parameter('v_max').value)
        self.w_max = float(self.get_parameter('w_max').value)
        self.cmd_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self.mode = str(self.get_parameter('mode').value)
        self.zero_torque = bool(self.get_parameter('zero_torque').value)

        # ---------- 状态缓存 ----------
        self.qpos = {n: 0.0 for n in JOINTS}
        self.qvel = {n: 0.0 for n in JOINTS}
        self.quat = (0.0, 0.0, 0.0, 1.0)
        self.gyro = (0.0, 0.0, 0.0)
        self.have_imu = False
        self.v_target = 0.0
        self.w_target = 0.0
        self.last_cmd_vel = self.get_clock().now()
        self.steps = 0

        # ---------- 接口 ----------
        self.cmd_pub = self.create_publisher(WheelLegCmd, 'actuator_cmd', 10)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)

        # ---------- 算法层 ----------
        self.algo = None
        if self.mode == 'balance':
            from wheel_leg_controller.algo import WheelLegAlgo
            self.algo = WheelLegAlgo(
                dt=self.dt,
                base_length=float(self.get_parameter('base_length').value))
        else:
            # 阶段 2 用的纯轮速环（不接 LQR/VMC）
            from wheel_leg_controller.algo import PIDController, VelocityRampFilter
            self.pid_common = PIDController(0.8, 0.0, 0.0, 1.5, 0.0)
            self.pid_yaw = PIDController(0.5, 0.0, 1.0, 2.0, 0.0)
            self.v_filter = VelocityRampFilter(dt=self.dt, accel_rate=0.8, decel_rate=1.4)
            self.current_v = 0.0

        self.get_logger().info(
            f'控制器已启动 mode={self.mode}（每条 /joint_states = 一次解算 = 一条力矩指令）')

    # ============================ 回调 ============================

    def on_imu(self, msg):
        q = msg.orientation
        self.quat = (q.x, q.y, q.z, q.w)
        self.gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        self.have_imu = True

    def on_cmd_vel(self, msg):
        self.v_target = _clip(msg.linear.x, -self.v_max, self.v_max)
        self.w_target = _clip(msg.angular.z, -self.w_max, self.w_max)
        self.last_cmd_vel = self.get_clock().now()

    def on_joint_states(self, msg):
        """一次状态 -> 一次解算 -> 一条指令。闭环的节拍器在这里。"""
        for name, pos, vel in zip(msg.name, msg.position, msg.velocity):
            if name in self.qpos:
                self.qpos[name] = pos
                self.qvel[name] = vel
        if not self.have_imu:
            # 还没收到 IMU，先不动（避免拿错姿态把车顶翻）
            return
        self.steps += 1
        self.step()

    # ============================ 主循环 ============================

    def step(self):
        if self.zero_torque:
            self.publish_cmd(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            return

        # cmd_vel 断流保护
        age = (self.get_clock().now() - self.last_cmd_vel).nanoseconds * 1e-9
        v_target = 0.0 if age > self.cmd_timeout else self.v_target
        w_target = 0.0 if age > self.cmd_timeout else self.w_target

        roll_e, pitch_e, _ = _euler_from_quat(*self.quat)
        # 符号口径与 robot_control_main.py 一致（那边对 roll/pitch/gyro_pitch 都取了负）
        state = {
            'qpos': self.qpos,
            'qvel': self.qvel,
            'roll': -roll_e,
            'pitch': -pitch_e,
            'gyro_pitch': -self.gyro[1],
            'gyro_yaw': self.gyro[0],
            'v_target': v_target,
            'w_target': w_target,
            'dt': self.dt,
        }

        if self.algo is not None:
            torques = self.algo.step(state)
        else:
            torques = self.wheel_pi_step(state)

        # 按执行器限幅：前 4 个腿关节 ±6.0，后 2 个轮 ±2.0
        t = list(torques)
        for i in range(4):
            t[i] = _clip(float(t[i]), -self.leg_lim, self.leg_lim)
        for i in range(4, 6):
            t[i] = _clip(float(t[i]), -self.wheel_lim, self.wheel_lim)
        self.publish_cmd(*t)

    # ---------- 阶段 2：只有轮速环（车会倒，正常）----------
    def wheel_pi_step(self, state):
        qvel, qpos = state['qvel'], state['qpos']
        r = 0.06
        common_speed = (qvel['leftwheel'] - qvel['rightwheel']) / 2.0
        self.current_v = self.v_filter.update(self.current_v, state['v_target'])

        u = self.pid_common.compute(common_speed, self.current_v / r)
        yaw_u = self.pid_yaw.compute(state['gyro_yaw'], state['w_target'])
        left_wheel = -u - yaw_u
        right_wheel = u - yaw_u
        return (0.0, 0.0, 0.0, 0.0, right_wheel, left_wheel)

    # ---------- 发布 ----------
    def publish_cmd(self, t_right1, t_right4, t_left1, t_left4, t_rightwheel, t_leftwheel):
        msg = WheelLegCmd()
        msg.right_phi1 = float(t_right1)       # ctrl[0]
        msg.right_phi4 = float(t_right4)       # ctrl[1]
        msg.left_phi1 = float(t_left1)         # ctrl[2]
        msg.left_phi4 = float(t_left4)         # ctrl[3]
        msg.right_wheel = float(t_rightwheel)  # ctrl[4]
        msg.left_wheel = float(t_leftwheel)    # ctrl[5]
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WheelLegController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
