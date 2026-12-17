1.依赖
ROS 2 Humble
nav2_bringup（Nav2 导航栈）
Python 3、rclpy、nav2_msgs、PyYAML（ROS 2 自带，无需额外 pip 安装）
目录结构
04-nav2/
├── patrol_node/
│   ├── patrol_node.py   # 巡逻节点源码
│   └── README.md        # 本运行说明
└── config/
    └── patrol_waypoints.yaml  # 巡逻点位与顺序配置

点位配置说明
config/patrol_waypoints.yaml 中：
waypoints 列表顺序就是巡逻顺序；
每个点位包含 name（终端打印用）、x、y（米）、yaw（弧度，可选，默认 0）；
修改点位、顺序、新增 D 点都只改配置文件，不需要改 patrol_node.py。
启动步骤
终端 A：启动仿真与 Nav2
conda deactivate
conda deactivate
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/opt/ros/humble/share/turtlebot3_gazebo/models
export GAZEBO_MODEL_DATABASE_URI=""
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False

启动后先在 RViz 点 2D Pose Estimate 给出初始位姿，等 bt_navigator 为 active [3]。
终端 B：运行巡逻节点
conda deactivate
conda deactivate
source /opt/ros/humble/setup.bash
cd ~/training_hw/04-nav2
python3 patrol_node/patrol_node.py config/patrol_waypoints.yaml

节点会按配置逐点导航，终端逐段打印：
→ 下发目标 A（x=-3.00, y=0.00）
✓ A 到达（SUCCEEDED）
→ 下发目标 B（x=0.00, y=2.50）
✓ B 到达（SUCCEEDED）
...
===== 巡逻汇总 =====          /////////实际情况：重启三次，每次都是巡逻到A点后，BCD点均失败……………////////
  A: SUCCEEDED
  B: SUCCEEDED
  C: SUCCEEDED
全部巡逻成功：3/3

三个验收场景录屏要点
场景一：正常巡逻（A→B→C）
配置保持默认的 A、B、C 三点。录屏中应能看到：
机器人按顺序依次到达三个点位；
终端每段打印 SUCCEEDED；
汇总显示 全部巡逻成功：3/3。
场景二：修改点位（不改源码）
编辑 config/patrol_waypoints.yaml：
调换 B、C 顺序，或新增 D 点；
保存后重新运行节点，机器人按新配置的顺序巡逻。
录屏里体现「只改了 YAML，没动 .py」。
场景三：失败处理（不可达点）
在配置中取消注释 D_unreachable（外墙外侧不可达区域）。预期：
该点导航失败，终端打印 ABORTED（或被拒绝/取消）；
节点不会把它误报为到达；
汇总中标记失败点位，不输出「全部巡逻成功」。
失败处理策略
目标被拒绝：Action 返回 REJECTED，记录失败，不视为到达。
规划/控制失败：Nav2 返回 ABORTED，记录该点失败；可按需要在节点里选择继续下一点或中止巡逻（当前实现为继续后续点位，汇总统一标注）。
手动取消：Ctrl+C 触发 cancel_async() 取消当前目标，状态记为 CANCELED。
不可达点：规划器无法给出有效路径时目标 aborted，节点识别失败，不误报成功。
超时/服务不可用：启动时等待 /navigate_to_pose 服务 10 秒，不可用则报错退出，不盲目下发目标。


