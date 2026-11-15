"""算法层：把原工程 Wheel_Leg/LQR_VMC 的控制回路原样移植成 ROS2 里的一个类。

来源（这就是作业允许的"复用现成算法"）：
    Wheel_Leg/LQR_VMC/vmc_cal.py            五连杆正运动学 + VMC 力矩映射
    Wheel_Leg/LQR_VMC/lqr_update.py         LQR 状态更新 + K 矩阵多项式
    Wheel_Leg/LQR_VMC/roll_leg_control.py   横滚：左右腿长差模分配
    Wheel_Leg/LQR_VMC/robot_control_main.py 主循环里的控制流（control_left_leg / control_right_leg）
    Wheel_Leg/LQR_VMC/util/climb_traj.py    速度爬坡滤波
    wheel_leg_sim 提供的契约：dt = 0.002 s，一条指令 = 一个 dt

本文件**不含 mujoco**，只做纯数值解算。两个"不能顺手修"的点已在注释里标了 [原版行为]。
"""

import math

# ============================================================
# 1. 五连杆正运动学 + VMC 力矩映射（vmc_cal.py 原样移植）
# ============================================================

class FiveLinkParam:

    def __init__(self, dt):
        # up link / down link / fixed link（单位 m，与 robot.xml 一致）
        self.l_1 = 0.075
        self.l_4 = 0.075
        self.l_2 = 0.14
        self.l_3 = 0.14
        self.l_5 = 0.08
        self.dt = dt

    def forward_kinematics_cal(self, leg_flag, motor1_angle, motor2_angle, pitch, gyro_pitch):
        """leg_flag: 0=右腿, 1=左腿。输入关节角(rad)、pitch、陀螺 pitch 角速度。"""
        # 1. 角度量纲转换与零点调整
        if leg_flag == 0:      # right
            self.phi_1 = motor1_angle + math.pi / 2.0
            self.phi_4 = motor2_angle + math.pi / 2.0
        elif leg_flag == 1:    # left
            self.phi_1 = -motor1_angle + math.pi / 2.0
            self.phi_4 = -motor2_angle + math.pi / 2.0

        # 2. 正向运动学几何计算
        self.y_D = self.l_4 * math.sin(self.phi_4)
        self.x_D = self.l_5 + self.l_4 * math.cos(self.phi_4)

        self.y_B = self.l_1 * math.sin(self.phi_1)
        self.x_B = self.l_1 * math.cos(self.phi_1)

        self.A_0 = 2.0 * self.l_2 * (self.x_D - self.x_B)
        self.B_0 = 2.0 * self.l_2 * (self.y_D - self.y_B)
        self.l_BD = math.sqrt((self.x_D - self.x_B) ** 2 + (self.y_D - self.y_B) ** 2)
        self.C_0 = self.l_2 ** 2 + self.l_BD ** 2 - self.l_3 ** 2

        # 3. 开方保护（机械死点/噪声）
        sqrt_arg = self.A_0 ** 2 + self.B_0 ** 2 - self.C_0 ** 2
        if sqrt_arg < 0.0:
            sqrt_arg = 0.0
        sqrt_val = math.sqrt(sqrt_arg)

        self.phi_2 = 2.0 * math.atan2(self.B_0 + sqrt_val, self.A_0 + self.C_0)
        self.phi_3 = math.atan2(self.y_B - self.y_D + self.l_2 * math.sin(self.phi_2),
                                self.x_B - self.x_D + self.l_2 * math.cos(self.phi_2))

        self.x_C = self.l_1 * math.cos(self.phi_1) + self.l_2 * math.cos(self.phi_2)
        self.y_C = self.l_1 * math.sin(self.phi_1) + self.l_2 * math.sin(self.phi_2)

        # 虚拟腿长 L_0 与相对角度 phi_0
        self.L_0 = math.sqrt((self.x_C - self.l_5 / 2.0) ** 2 + self.y_C ** 2)
        # [原版行为] last_L_0 在这行就被更新成当前值，所以 d_L_0 恒为 0。别"修好"。
        self.last_L_0 = self.L_0
        self.d_L_0 = (self.L_0 - self.last_L_0) / self.dt

        self.phi_0 = math.atan2(self.y_C, (self.x_C - self.l_5 / 2.0))
        # [原版行为] 同上，d_phi_0 恒为 0。
        self.last_phi_0 = self.phi_0
        if self.dt > 0.0:
            self.d_phi_0 = (self.phi_0 - self.last_phi_0) / self.dt
        else:
            self.d_phi_0 = 0.0

        # 4. 状态变量解算
        gyro_rad = gyro_pitch

        self.alpha = math.pi / 2.0 - self.phi_0      # 摆杆相对机体垂直线的偏角
        # [原版行为] d_alpha 恒为 0。
        self.last_alpha = self.alpha
        self.d_alpha = (self.alpha - self.last_alpha) / self.dt

        self.theta = self.alpha - pitch              # 相对角
        self.d_theta = -self.d_phi_0 - gyro_rad

    def VMC_torque_cal(self, F_0, T_p):
        """把极坐标虚拟力 [F_0, T_p] 映射回两个髋关节力矩 [T1, T2]。"""
        denom = math.sin(self.phi_3 - self.phi_2)
        if math.isclose(denom, 0.0, abs_tol=1e-6):
            denom = 1e-6 * (1 if denom >= 0 else -1)

        L0_safe = self.L_0 if self.L_0 > 1e-6 else 1e-6

        J11 = (self.l_1 * math.sin(self.phi_0 - self.phi_3) * math.sin(self.phi_1 - self.phi_2)) / denom
        J12 = (self.l_1 * math.cos(self.phi_0 - self.phi_3) * math.sin(self.phi_1 - self.phi_2)) / (L0_safe * denom)
        J21 = (self.l_4 * math.sin(self.phi_0 - self.phi_2) * math.sin(self.phi_3 - self.phi_4)) / denom
        J22 = (self.l_4 * math.cos(self.phi_0 - self.phi_2) * math.sin(self.phi_3 - self.phi_4)) / (L0_safe * denom)

        T1 = J11 * F_0 + J12 * T_p
        T2 = J21 * F_0 + J22 * T_p

        T1 = _clip(T1, -1.8, 1.8)
        T2 = _clip(T2, -1.8, 1.8)
        return T1, T2


# ============================================================
# 2. LQR（lqr_update.py 原样移植）
# ============================================================

# 12 个 K 系数，每个是关于腿长 L_0 的三次多项式：K = ((c0*L + c1)*L + c2)*L + c3
POLY_COEFFICIENT = (
    (635.852855, -133.635363, -50.923516, 0.387987),
    (1967.300994, -1494.178758, 344.621817, -13.691384),
    (112.968771, -29.467594, -8.645454, 0.276152),
    (302.569026, -241.898339, 57.949493, -2.113770),
    (313.900380, -111.142936, 4.229136, -1.153871),
    (906.946695, -576.201838, 119.175430, -5.726742),
    (397.606417, -145.981712, 8.759654, -1.773861),
    (1426.561369, -835.355111, 161.339682, -7.470983),
    (214.431806, -85.604193, -5.658215, 6.843320),
    (-809.213632, 229.580360, 26.905963, 7.722442),
    (6.319481, -2.298235, -1.392479, 0.830905),
    (-144.708159, 57.133242, -3.309786, 1.121277),
)


class LQRController:

    def __init__(self, dt):
        self.dt = dt
        self.x_set = 0.0
        self.v_set = 0.0

        self.x_b_set = 0.0      # 冻结的参考位移（见下面 states_update 的注释）
        self.phi = 0.0
        self.d_phi = 0.0
        self.theta = 0.0
        self.d_theta = 0.0
        self.w = 0.0
        self.v_b = 0.0
        self.v_b_whole = 0.0
        self.x_b = 0.0
        self.K = [0.0] * 12

    def states_update(self, leg_flag, five_links, pitch, gyro_pitch,
                      motor_pos, motor_speed, wheel_radius):
        self.phi = pitch
        self.d_phi = gyro_pitch
        self.theta = five_links.theta
        self.d_theta = five_links.d_theta

        # 左右电机安装反向：统一到"前进为正"的口径
        if leg_flag == 0:      # right
            self.w = -motor_speed
            self.x_b = -motor_pos * wheel_radius
        elif leg_flag == 1:    # left
            self.w = motor_speed
            self.x_b = motor_pos * wheel_radius

        self.v_b = self.w * wheel_radius
        self.v_b_whole = self.v_b

    def calc_k_matrix_from_poly(self, L_0):
        for i in range(12):
            c = POLY_COEFFICIENT[i]
            self.K[i] = ((c[0] * L_0 + c[1]) * L_0 + c[2]) * L_0 + c[3]
        return self.K


# ============================================================
# 3. 小工具：PID / 爬坡滤波 / 横滚分配（原样移植）
# ============================================================

class PIDController:
    """注意 [原版行为]：max_i 传 0.0 时积分项被裁到 0，即实际是 PD。"""

    def __init__(self, kp, ki, kd, max_out, max_i, feedforward=0.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.max_i = max_i
        self.feedforward = feedforward
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, current, target):
        error = target - current
        self.integral += error
        self.integral = _clip(self.integral, -self.max_i, self.max_i)
        derivative = error - self.prev_error
        self.prev_error = error
        output = self.kp * error + self.ki * self.integral + self.kd * derivative + self.feedforward
        return _clip(output, -self.max_out, self.max_out)


class VelocityRampFilter:

    def __init__(self, dt=0.002, accel_rate=0.8, decel_rate=1.4):
        self.dt = dt
        self.accel_rate = accel_rate
        self.decel_rate = decel_rate

    def update(self, current_v, target_v):
        if abs(target_v) > abs(current_v) and target_v * current_v >= 0:
            ramp_rate = self.accel_rate
        else:
            ramp_rate = self.decel_rate
        max_step_size = abs(self.dt * ramp_rate)
        step = _clip(target_v - current_v, -max_step_size, max_step_size)
        out_v = current_v + step
        if abs(out_v) < 0.001 and target_v == 0.0:
            out_v = 0.0
        return out_v


class RollLegController:

    def __init__(self, kp=1.0, ki=0.0, kd=0.0, max_out=0.14, min_leg=0.10, max_leg=0.14):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.min_leg = min_leg
        self.max_leg = max_leg
        self.integral = 0.0
        self.prev_error = 0.0

    def compute_leg_lengths(self, current_roll, target_roll, base_length):
        error = target_roll - current_roll
        self.integral += error
        derivative = error - self.prev_error
        self.prev_error = error
        delta_L = _clip(self.kp * error + self.ki * self.integral + self.kd * derivative,
                        -self.max_out, self.max_out)
        target_length_left = _clip(base_length - delta_L, self.min_leg, self.max_leg)
        target_length_right = _clip(base_length + delta_L, self.min_leg, self.max_leg)
        return float(target_length_left), float(target_length_right)


def _clip(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


# ============================================================
# 4. 一条腿的控制（robot_control_main.py 的 control_*_leg）
# ============================================================

class WheelLegAlgo:
    """控制器节点调用的唯一入口：step(state) -> 6 个力矩。

    与原版差异只有一处：离地检测 / 空中保护（ground_detection）没有启用，
    因为作业阶段 4 只要求"原地平衡"。要加的话照 control_left_leg 的 if 分支搬即可。
    """

    WHEEL_RADIUS = 0.06
    LEG_T_LIMIT = 1.8        # VMC 内部已裁，这里只做执行器限幅 6.0
    WHEEL_T_LIMIT = 1.5      # 原版 clip(-1.5, 1.5)

    def __init__(self, dt=0.002, base_length=0.1, enable_ground_detection=False):
        self.dt = dt
        self.wheel_radius = self.WHEEL_RADIUS
        self.base_length = base_length
        self.enable_ground_detection = enable_ground_detection

        self.fl_right = FiveLinkParam(dt)
        self.fl_left = FiveLinkParam(dt)
        self.lqr_right = LQRController(dt)
        self.lqr_left = LQRController(dt)

        self.l0_pid_right = PIDController(700.0, 0.0, 5.0, 150.0, 0.0)
        self.l0_pid_left = PIDController(700.0, 0.0, 5.0, 150.0, 0.0)
        self.yaw_pid_right = PIDController(0.5, 0.0, 1.0, 2.0, 0.0)
        self.yaw_pid_left = PIDController(0.5, 0.0, 1.0, 2.0, 0.0)

        self.v_filter = VelocityRampFilter(dt=dt, accel_rate=0.8, decel_rate=1.4)
        self.roll_balancer = RollLegController(kp=1.0, ki=0.0, kd=0.0,
                                               max_out=0.14, min_leg=0.10, max_leg=0.14)

        self.current_v = 0.0
        self.robot_is_airborne = False

    # ----------------------------------------------------------
    def step(self, state):
        qpos, qvel = state['qpos'], state['qvel']
        pitch = state['pitch']
        gyro_pitch = state['gyro_pitch']
        gyro_yaw = state['gyro_yaw']
        roll = state['roll']
        target_v = state['v_target']
        target_w = state['w_target']

        # ---- 共模提取（左右轮取半差，把"前后运动"和"转向"解耦）----
        common_motor_speed = (qvel['leftwheel'] - qvel['rightwheel']) / 2.0
        common_motor_pos = (qpos['leftwheel'] - qpos['rightwheel']) / 2.0

        # ---- 速度爬坡 + x_b_set 冻结逻辑 ----
        # [关键] 站桩时（current_v == 0 且 target_v == 0）不更新 x_b_set。
        # 若每步都写，x_b - x_b_set ≡ 0，位置环失效：车能站住但会匀速一直滑走。
        self.current_v = self.v_filter.update(self.current_v, target_v)
        if not (self.current_v == 0.0 and target_v == 0):
            self.lqr_left.x_b_set = common_motor_pos * self.wheel_radius
            self.lqr_right.x_b_set = common_motor_pos * self.wheel_radius

        self.lqr_left.v_set = self.current_v
        self.lqr_right.v_set = self.current_v

        # ---- 横滚：左右腿长差模分配 ----
        target_length_left, target_length_right = self.roll_balancer.compute_leg_lengths(
            current_roll=roll, target_roll=0.0, base_length=self.base_length)

        # ---- 右腿 ----
        tr0, tr1, right_wheel_T, _ = self._control_leg(
            leg_flag=0,
            five_links=self.fl_right,
            lqr=self.lqr_right,
            l0_pid=self.l0_pid_right,
            yaw_pid=self.yaw_pid_right,
            motor1=qpos['right1'], motor2=qpos['right2'],
            pitch=pitch, gyro_pitch=gyro_pitch, gyro_yaw=gyro_yaw,
            target_w=target_w, target_length=target_length_right,
            # 右腿把共模取负传进去，抵消电机安装反向
            motor_pos=-common_motor_pos, motor_speed=-common_motor_speed,
        )

        # ---- 左腿 ----
        tl0, tl1, left_wheel_T, _ = self._control_leg(
            leg_flag=1,
            five_links=self.fl_left,
            lqr=self.lqr_left,
            l0_pid=self.l0_pid_left,
            yaw_pid=self.yaw_pid_left,
            motor1=qpos['left1'], motor2=qpos['left2'],
            pitch=pitch, gyro_pitch=gyro_pitch, gyro_yaw=gyro_yaw,
            target_w=target_w, target_length=target_length_left,
            motor_pos=common_motor_pos, motor_speed=common_motor_speed,
        )

        # ---- 与 ctrl[0..5] 对齐的顺序：右φ1, 右φ4, 左φ1, 左φ4, 右轮, 左轮 ----
        return (tr0, tr1, tl0, tl1, right_wheel_T, left_wheel_T)

    # ----------------------------------------------------------
    def _control_leg(self, leg_flag, five_links, lqr, l0_pid, yaw_pid,
                     motor1, motor2, pitch, gyro_pitch, gyro_yaw,
                     target_w, target_length, motor_pos, motor_speed):
        """一条腿的完整解算，等价于原版 control_left_leg / control_right_leg。"""
        wheel_radius = self.wheel_radius

        # 1. 运动学与状态更新
        five_links.forward_kinematics_cal(leg_flag, motor1, motor2, pitch, gyro_pitch)
        lqr.states_update(leg_flag, five_links, pitch, gyro_pitch,
                          motor_pos, motor_speed, wheel_radius)
        lqr.calc_k_matrix_from_poly(five_links.L_0)

        # 2. 虚拟腿力：重力前馈 4/cos(theta) + 腿长 PD
        F_0_ctrl = l0_pid.compute(five_links.L_0, target_length)
        cos_t = math.cos(five_links.theta)
        F_0 = (4.0 / cos_t if cos_t != 0 else 0.0) + F_0_ctrl
        F_0 = _clip(F_0, -100.0, 100.0)

        # 3. 虚拟摆力矩 T_p（腿）
        T_p = (lqr.K[1] * (lqr.theta - 0.0)
               + lqr.K[3] * (lqr.d_theta - 0.0)
               + lqr.K[5] * (lqr.x_b - lqr.x_b_set)
               + lqr.K[7] * (lqr.v_b_whole - lqr.v_set)
               + lqr.K[9] * (lqr.phi - 0.0)
               + lqr.K[11] * (lqr.d_phi - 0.0))

        # 4. 轮力矩（平衡 + 偏航）
        yaw_ctrl = yaw_pid.compute(gyro_yaw, target_w)
        wheel_T = (lqr.K[0] * (lqr.theta - 0.0)
                   + lqr.K[2] * (lqr.d_theta - 0.0)
                   + lqr.K[4] * (lqr.x_b - lqr.x_b_set)
                   + lqr.K[6] * (lqr.v_b_whole - lqr.v_set)
                   + lqr.K[8] * (lqr.phi - 0.0)
                   + lqr.K[10] * (lqr.d_phi - 0.0))

        if leg_flag == 1:
            wheel_cmd = -wheel_T - yaw_ctrl
        else:
            wheel_cmd = wheel_T - yaw_ctrl
        wheel_cmd = _clip(wheel_cmd, -self.WHEEL_T_LIMIT, self.WHEEL_T_LIMIT)

        # 5. VMC 力矩映射（左右腿符号相反，与原版一致）
        T1, T2 = five_links.VMC_torque_cal(F_0, T_p)
        if leg_flag == 1:
            return -T1, -T2, wheel_cmd, 0
        return T1, T2, wheel_cmd, 0
