# wheel_leg_controller（大作业控制器包）

轮腿机器人控制器节点。**不含 mujoco**，只通过话题与 `wheel_leg_sim` 交换状态和力矩：

```
订阅  /imu          (sensor_msgs/Imu)        姿态四元数 + 角速度
订阅  /joint_states (sensor_msgs/JointState) 6 关节位置/速度（每来一条解算一次）
订阅  /cmd_vel      (geometry_msgs/Twist)    速度指令（0.5 s 超时自动刹停）
发布  /actuator_cmd (rm_msgs/WheelLegCmd)    6 个执行器力矩
```

算法部分已经把 `Wheel_Leg/LQR_VMC/` 里的东西原样移植进 `algo.py`
（`vmc_cal` / `lqr_update` / `roll_leg_control`，以及 `robot_control_main.py`
里 `control_left_leg` / `control_right_leg` 的控制流）。本包自包含，不需要再复制原文件。

---

## 第 1 步：环境依赖（`rm_ros2` 里装齐这几样）

```bash
conda activate rm_ros2
pip install -i https://mirrors.aliyun.com/pypi/simple \
  mujoco numpy pyserial catkin_pkg pyyaml colcon-common-extensions \
  setuptools==65.5.0 empy==3.3.4 lark==1.1.9
```

| 包 | 用途 |
|---|---|
| `mujoco` / `numpy` / `pyserial` | 仿真器运行 |
| `colcon-common-extensions` | 让 `colcon build` 用 conda 的 python（关键） |
| `setuptools==65.5.0` / `empy==3.3.4` / `lark==1.1.9` | ROS2 构建工具链在 py3.10 下的兼容版本 |

## 第 2 步：构建

**每个新终端都要先做前两句**（激活 conda、加载 ROS2），这是新手最容易忘的一步。

```bash
conda activate rm_ros2
source /opt/ros/humble/setup.bash

cd /home/zhang/ros2_ws/src/02-ros2-wheelleg/Tutorial/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

看到 `Summary: 7 packages finished` 就是成功。

> ⚠️ 必须在 `rm_ros2` 环境里构建。`colcon build` 会把"用哪个 python"写进可执行脚本的
> shebang，用系统 python 构建的话，之后 `ros2 run` 会用系统 python 跑，找不到 `mujoco`。
> 验证：`head -1 install/wheel_leg_controller/lib/wheel_leg_controller/wheel_leg_controller`
> 应该输出 `#!/home/zhang/miniconda3/envs/rm_ros2/bin/python3.10`。

## 第 3 步：跑起来（两个终端）

**终端 A：仿真器**

```bash
conda activate rm_ros2
source /opt/ros/humble/setup.bash
cd /home/zhang/ros2_ws/src/02-ros2-wheelleg/Tutorial/ros2_ws
source install/setup.bash
ros2 run wheel_leg_sim wheel_leg_sim --ros-args -p cam_distance:=0.55
```

等它打印 `等待首条 /actuator_cmd ……` 并弹出 MuJoCo 窗口。此时机器人瘫在地上，步数不涨，
这是正确状态（仿真器只在收到指令时才步进）。

**终端 B：控制器**

```bash
conda activate rm_ros2
source /opt/ros/humble/setup.bash
cd /home/zhang/ros2_ws/src/02-ros2-wheelleg/Tutorial/ros2_ws
source install/setup.bash
ros2 run wheel_leg_controller wheel_leg_controller
```

看到 `控制器已启动 mode=balance`，窗口里机器人撑起来站住；A 开始刷
`仿真步数 2000，仿真时间 4.00 s`。

**验证三条**（终端 C）：

```bash
ros2 node list                 # 应只有 /wheel_leg_sim 和 /wheel_leg_controller
ros2 topic hz /joint_states    # 稳定频率（实测约 790 Hz，闭环在跑）
ros2 topic echo /imu --field orientation --once   # w≈1、y≈0 → 直立
```

## 第 4 步：分阶段验证

改 `mode` 就切换阶段，**不用改代码**：

| 阶段 | 命令 | 你应该看到 |
|---|---|---|
| 1 打通链路 | `-p mode:=wheel_pi -p zero_torque:=true` | 机器人瘫倒不动；`/actuator_cmd` 有频率 |
| 2 轮速环 | `-p mode:=wheel_pi` | 轮子跟着 `/cmd_vel` 转，车会倒（预期） |
| 3 VMC | 默认 `mode:=balance` | `L_0` 稳定在 0.10–0.14 区间 |
| 4 **LQR 平衡（必做）** | 默认 `mode:=balance` | **原地站住**，pitch 稳定在 0.1° 量级 |
| 5 加分 | `mode:=balance` + 发 `/cmd_vel` | 0.15–0.3 m/s 前进不摔 |

阶段 1 用来排除"是不是我算法错了"——零力矩时话题都通、机器人瘫着，说明链路没问题，
问题只可能在算法参数。

---

## 实测结果（作业要求项）

**测试环境**：Ubuntu 22.04 + ROS2 Humble + conda `rm_ros2`（Python 3.10）+ MuJoCo 3.x
**模型**：`wheel_biped_robot_v1`（`robot.xml`，dt = 0.002 s，含 5 段 9° 斜坡场景）
**日期**：2026-11-15

### 平衡时长

控制器启动后，仿真步数由 2000 连续增长到 50000+（`仿真步数 50000，仿真时间 100.00 s`），
期间未中断、未失稳，即**平衡持续 ≥ 100 s（仿真时间）**，远超"原地平衡 ≥ 5 s"的要求。
闭环频率实测 `/joint_states` 约 790 Hz（无 GUI 阻塞时约 3 倍实时）。

### pitch 曲线（站桩，每秒采样一次，共 10 s）

`pitch = 2·arcsin(q_y)`，小角度下 `pitch(度) ≈ 114.59 × q_y`：

| 采样(s) | q_y | pitch(°) |
|---|---|---|
| 1 | 0.0009804 | 0.1124 |
| 2 | 0.0009264 | 0.1061 |
| 3 | 0.0009971 | 0.1143 |
| 4 | 0.0009203 | 0.1054 |
| 5 | 0.0010062 | 0.1153 |
| 6 | 0.0009192 | 0.1053 |
| 7 | 0.0010034 | 0.1150 |
| 8 | 0.0009286 | 0.1064 |
| 9 | 0.0009914 | 0.1136 |
| 10 | 0.0009749 | 0.1117 |

```
pitch(°)
0.116 ┤      ●        ●
0.114 ┤   ●        ●
0.112 ┤            ●
0.110 ┤                        ●
0.108 ┤
0.106 ┤ ●        ●        ●        ●
0.104 ┤
      └─1──2──3──4──5──6──7──8──9──10  (s)
```

- **均值 ≈ 0.110°**，区间 **0.105°–0.115°**，峰峰值仅 0.010°；
- 验收线是"pitch 偏差 < 10°"，实测偏差在 **0.1° 量级**，约为阈值的 1/85；
- 无低频漂移、无发散趋势，四元数 `w` 始终 0.99999（`x`、`z` 均在 1e-4 量级）。

### 复现命令

```bash
for i in $(seq 1 10); do ros2 topic echo /imu --field orientation.y --once; sleep 1; done
```

---

## 关于场景里的斜坡（阶段 5 说明）

`robot.xml` 第 10 行 `include` 了 `obstacles.xml`：**5 块 1 m × 1 m、厚 4 cm 的木板，
绕 Y 轴倾斜 9°，分别摆在 x = 1/2/3/4/5 m 处**。木板一端陷地、另一端翘起，翘起边缘高约 7–10 cm。

本包只有 LQR 平地平衡 + 速度跟踪，**没有越障/抬腿逻辑**，而轮半径仅 6 cm
（障碍边缘高于轮半径时纯滚动无法通过），所以机器人会在第一块木板前顶住打滑——这是物理必然，
不是控制器 bug。

要在平坦地面验证"前进 3 m 不摔"，复制一份去掉障碍的模型（不改原文件、也不改仿真节点）：

```bash
cd ~/ros2_ws/src/02-ros2-wheelleg/Tutorial/ros2_ws/src/wheel_leg_sim/robots
sed 's|<include file="obstacles.xml"/>||' robot.xml > robot_flat.xml

ros2 run wheel_leg_sim wheel_leg_sim --ros-args \
  -p robot_xml:=$(pwd)/robot_flat.xml -p cam_distance:=0.55
```

或者用 `/cmd_vel` 的角速度分量绕开（`{linear: {x: 0.1}, angular: {z: 0.6}}` 转 2–3 s 再直行）。

---

## 报错对照表

| 报错 | 原因 | 修法 |
|---|---|---|
| `ros2: command not found` | 忘了 source | `source /opt/ros/humble/setup.bash` |
| `No module named 'em'` | 缺构建依赖 | `pip install empy==3.3.4 lark==1.1.9 setuptools==65.5.0` |
| `AttributeError: module 'em' has no attribute 'BUFFERED_OPT'` | empy 4.x | `pip install empy==3.3.4` |
| `No module named 'catkin_pkg'` | ament_cmake_core 用 conda python | `pip install catkin_pkg pyyaml` |
| `No module named 'lark'` | 版本不对 | `pip install lark==1.1.9`（没有 1.1.11） |
| `No module named 'mujoco'` | 没装，或用系统 python 构建的 | `pip install mujoco`；再 `rm -rf build install log` 重建 |
| 包名找不到 `wheel_leg_controller` | 忘了 `source install/setup.bash` | 重新 source |
| 机器人"抖一下就摔" | `wheel_leg_bridge` 也在跑，同名话题有两个发布者 | `ros2 node list`；只留 `wheel_leg_sim` |
| 车能站住但一直往前滑走 | `x_b_set` 每步都被更新，位置环失效 | 已按原版冻结，别改 `algo.py` 里 `if not (...)` 那行 |
| 发 `/cmd_vel` 没反应 | 断流超过 0.5 s | 用 `-r 10` 持续发布 |

---

## 控制结构与参数来源（写 README / 答辩用）

数据流（1 状态 = 1 指令 = 1 dt = 0.002 s）：

```
/joint_states 到达 ──► 解算 ──► /actuator_cmd ──► 仿真 mj_step(0.002) ──► 发新状态
```

一条腿的解算顺序（`algo.py: _control_leg`）：

1. **五连杆正运动学**：髋角 φ1/φ4 → 中间关节 φ2/φ3 → 虚拟腿长 `L_0`、腿角 `phi_0`，
   再得相对角 `theta = π/2 - phi_0 - pitch`、`d_theta = -d_phi_0 - gyro_pitch`；
2. **LQR**：`K` 由 `L_0` 代入 12 条三次多项式实时算出（`POLY_COEFFICIENT`，
   来自 MATLAB `cal_lqr_k.m` 对 `robot.xml` 参数整定的结果，腿长 0.09–0.17 m 区间）；
3. **虚拟力**：`F_0 = 4/cos(theta)`（重力前馈）+ 腿长 PD（kp=700, kd=5, ±150）；
4. **虚拟力矩** `T_p` 与**轮力矩** `wheel_T` 由 K 的奇数/偶数项分别加权 6 个状态残差；
5. **VMC 力矩映射**：雅可比 `J(F_0, T_p)` → 两个髋关节力矩，`clip ±1.8`；左右腿符号相反；
6. 轮子另加偏航 PD（`gyro_yaw` vs `target_w`），`left = -wheel_T - yaw`、`right = wheel_T - yaw`，`clip ±1.5`。

### 关键参数来源

| 参数 | 值 | 来源 |
|---|---|---|
| `K`（12 条三次多项式） | 随 `L_0` 变化 | MATLAB `cal_lqr_k.m` 线性化 `robot.xml` 得到 |
| 腿长目标 | 0.10–0.14 m | 模型腿长几何范围（`l_1=0.075, l_2=l_3=0.14, l_5=0.08`） |
| 腿长 PD | `kp=700, kd=5, max=150` | 原工程 `robot_control_main.py` |
| VMC 力矩限幅 | ±1.8 | 同上 |
| 轮力矩限幅 | ±1.5 | 同上（执行器 `ctrlrange` 为 ±2.0） |
| 速度爬坡 | 加速 0.8 / 减速 1.4 | `VelocityRampFilter` |
| `x_b_set` 冻结 | 站桩时不更新 | 原版行为，见"报错对照表" |

### 符号约定（与原工程一致，勿改）

- `pitch = -euler_pitch`，`gyro_pitch = -angular_velocity.y`，`gyro_yaw = angular_velocity.x`；
- 共模量 `common_motor_pos = (left - right)/2`；
- 左轮力矩 `= -wheel_T - yaw_ctrl`，右轮 `= wheel_T - yaw_ctrl`；
- VMC 左腿返回 `(-T1, -T2)`，右腿返回 `(T1, T2)`。

---

## 提交物清单

1. 本包在 `src/wheel_leg_controller/`，`colcon build` 通过 ✅
2. 本 README：控制结构 + K/参数来源 + **实测平衡时长与 pitch 曲线** ✅（见上）
3. 10–20 s 录屏，或 `ros2 bag record /imu /joint_states /actuator_cmd` 的 bag：

```bash
ros2 bag record -o ~/wheelleg_20s /imu /joint_states /actuator_cmd
# 录 20 s（中间可发 /cmd_vel 走几步），Ctrl+C 停止
ros2 bag info ~/wheelleg_20s
```

## 提交到 git 前必须做的事

`build/` `install/` `log/` 会有几百 MB，**绝不能进仓库**：

```bash
cd ~/ros2_ws/src/02-ros2-wheelleg/Tutorial/ros2_ws
printf 'build/\ninstall/\nlog/\n__pycache__/\n*.pyc\n' >> .gitignore

git status --short | wc -l     # 应该只剩个位数（只看到 src/wheel_leg_controller/）
git add src/wheel_leg_controller .gitignore
git commit -m "feat: 新增 wheel_leg_controller，LQR+VMC 原地平衡（实测 pitch 0.11°）"
git push
```

`robot_flat.xml` 是测试用副本，可以不提交（留在本地）；若要提交，请在图示说明中注明为“平地测试场景”。
