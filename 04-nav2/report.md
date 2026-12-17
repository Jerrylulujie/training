# Nav2 作业报告

- 姓名：张嘉芮
- 学号：26332175
- 完成的作业项：A,B,C,D

## A. 跑通导航与动态避障观察### 基础导航
![A-1 一次导航：地图、目标点、全局路径与机器人](images/a1_nav_goal.png)

启动仿真后需要先在 RViz 里点 **2D Pose Estimate** 给出初始位姿，导航节点才能正常激活。原因是：刚启动时 AMCL 还不知道机器人在地图的哪个位置，`map → odom` 这条变换不存在，global/local costmap 一直在等 TF，超时后节点会停在 `inactive`。手动给一个初始位姿后，AMCL 才能发布 `map` 坐标系，定位粒子收敛到出生点附近，整条规划—控制链路才被激活，之后再发 Nav2 Goal 才有全局路径。

### 动态放障
已知的静态地图只进入 global costmap；雷达实时观测到的障碍物会同时进入 global 和 local costmap。global costmap 覆盖全图、更新慢，负责选一条远见路线；local costmap 是机器人周围几米的滚动窗口、更新快，负责脚下的实时避障。放入圆柱后，local costmap 先在车身边缘更新出障碍代价，controller 据此临时调整速度和方向绕开；需要重规划时，global costmap 再更新全局路径。
## B. Costmap 膨胀半径对照实验
小膨胀（`inflation_radius: 0.35`）

![B-1 global 膨胀半径 0.35](images/b_small_035.png)

- 大膨胀（`inflation_radius: 0.85`）

![B-2 global 膨胀半径 0.85](images/b_large_085.png)

代价区域与路径区别：膨胀半径越小，障碍物等效"变胖"得越少，周围留出的自由区越大，全局路径可以贴近障碍走；膨胀半径越大，障碍物周围被高代价区填满越多，自由区被压缩，路径会被迫往外绕。

什么时候路径几乎不变、什么时候明显外绕：起终点都在开阔地带、离柱子和墙边都远的时候，两种半径下的全局路径几乎一样；当路线需要穿过柱阵缝隙或者贴着拐角走时，大膨胀半径会把缝隙两侧的自由区堵掉，路径才会明显往外绕。

 

### 接口与 Lifecycle 状态截图
终端：Action 列表、生命周期与插件参数](images/c_terminal.png)
### 简答
`/navigate_to_pose`：给 BT Navigator 的总目标；
- `/compute_path_to_pose`：请求规划器算全局路径；
- `/follow_path`：请求控制器沿路径跟踪；
- `/spin`、`/backup`、`/wait`：恢复行为；
- `/smooth_path`：路径平滑。
**BT Navigator 是靠 `/plan` 话题还是 Action 把路径传给 Controller？`/plan` 起什么作用？**

靠 Action，不靠 `/plan`。BT Navigator 先调用 `/compute_path_to_pose` Action，从 Planner Server 拿回 `nav_msgs/Path`，再把这条路径塞进 `/follow_path` Action 的 Goal 传给 Controller Server。`/plan` 是规划器旁路发布的调试话题，只用来在 RViz 上画全局路径，Controller 不从 `/plan` 取路径，Planner 和 Controller 之间也不直接通信。

**为什么 `ros2 node list` 能看到节点，还要确认 Lifecycle 是 active？**

`ros2 node list` 只表示进程在运行、节点已经注册到 ROS 图上；Lifecycle 节点还有 `unconfigured / inactive / active` 等状态。进程活着不等于参数加载完成、TF 和接口已经就绪，它可能还停在 `inactive`，不接目标。所以还要用 `ros2 lifecycle get` 确认是 `active [3]`，导航链路才算真正可用。

## D. 故障排查与 RM 实车仓库初探
### 故障排查思路
按从速度指令往上倒查的顺序排查：

1. **先看控制器有没有发速度**：目标 active 时分别 echo `/cmd_vel_nav` 和 `/cmd_vel`。两个都全零，说明控制器被代价地图堵住、没选出可行速度；`/cmd_vel_nav` 有值而 `/cmd_vel` 全零，问题在 velocity smoother；两个都有非零值但车不走，再往下查底盘和 TF。
2. **查 local costmap**：RViz 勾选 Local Costmap，看车周围是否被紫/红色高代价区围死，对照 local 膨胀半径判断窄缝是否被堵。
3. **查节点生命周期**：`ros2 lifecycle get /controller_server`、`ros2 lifecycle get /bt_navigator`，确认不是 `inactive [2]`。
4. **查 TF 链**：用 `ros2 run tf2_tools view_frames` 检查 `map → odom → base_link → base_scan` 是否完整、有没有断帧。
5. **RViz 观察项**：AMCL 粒子是否收敛在车周围、LaserScan 是否贴合墙体、Recoveries 计数是否上涨（上涨说明已经在原地转或后退自救）。

### Nav2 配置路径与插件对照

| 角色 | 实例名 | 插件类型 |
|---|---|---|
| Planner | `GridBased` | `nav2_theta_star_planner/ThetaStarPlanner` |
| Controller | `FollowPath` | `pb_omni_pid_pursuit_controller::OmniPidPursuitController` |

和本课默认配置的对比：

| | 本课 tb3 默认 | RM 哨兵包 |
|---|---|---|
| 规划器 | `NavfnPlanner`（Dijkstra 网格最短路） | `ThetaStarPlanner`（Theta*，输出任意角度路径） |
| 控制器 | `DWBLocalPlanner`（动态窗口采样） | 自研 `OmniPidPursuitController`（全向底盘 PID 纯追踪） |
| 代价地图 | 标准 obstacle/voxel + inflation | 自研 `IntensityVoxelLayer` + static + inflation，膨胀半径 0.7 |

选型原因：哨兵是全向底盘，不依赖差速转向，所以控制器换成全向纯追踪；路径也要支持任意朝向，Theta* 比 NavFn 更合适。DWB 采样法更适合普通差速小车。


## 选做：自动巡逻节点

### 失败处理策略

### 验收录屏

- 正常巡逻：
- 修改点位：
- 失败处理：
