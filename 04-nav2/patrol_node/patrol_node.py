#!/usr/bin/env python3
"""
自动巡逻节点（选做）

功能：
- 巡逻点位与顺序从 YAML 配置读取，不改源码即可改路线、加点位；
- 调用 Nav2 的 /navigate_to_pose Action 逐点导航；
- 逐点记录结果：SUCCEEDED / ABORTED / CANCELED / REJECTED，
  失败不误报到达，最终汇总成功/失败点位。

依赖：ROS 2 Humble、rclpy、nav2_msgs、PyYAML（ROS 2 自带）。
"""

import math
import signal
import sys
import yaml

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped

# action_msgs/msg/GoalStatus 状态码（本地定义，避免不同 rclpy 版本导入差异）
STATUS_UNKNOWN = 0
STATUS_ACCEPTED = 1
STATUS_EXECUTING = 2
STATUS_CANCELING = 3
STATUS_SUCCEEDED = 4
STATUS_CANCELED = 5
STATUS_FAILED = 6
STATUS_ABORTED = 7
STATUS_REJECTED = 8

STATUS_TEXT = {
    STATUS_UNKNOWN: "UNKNOWN",
    STATUS_ACCEPTED: "ACCEPTED",
    STATUS_EXECUTING: "EXECUTING",
    STATUS_SUCCEEDED: "SUCCEEDED",
    STATUS_CANCELED: "CANCELED",
    STATUS_FAILED: "FAILED",
    STATUS_ABORTED: "ABORTED",
    STATUS_REJECTED: "REJECTED",
}


def yaw_to_quaternion(yaw):
    """平面 yaw 角转为四元数（绕 z 轴）。"""
    half = yaw / 2.0
    return {
        "x": 0.0,
        "y": 0.0,
        "z": math.sin(half),
        "w": math.cos(half),
    }


class PatrolNode(Node):
    def __init__(self, config_path):
        super().__init__("patrol_node")
        self.config_path = config_path
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._goal_handle = None
        self.waypoints = self._load_config()
        self.results = []

    def _load_config(self):
        with open(self.config_path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        waypoints = data["patrol"]["waypoints"]
        if not waypoints:
            raise ValueError("配置里没有 waypoints（巡逻点位）")

        for i, wp in enumerate(waypoints):
            for key in ("name", "x", "y"):
                if key not in wp:
                    raise ValueError(f"第 {i + 1} 个点位缺少字段：{key}")
            wp.setdefault("yaw", 0.0)
        return waypoints

    def _build_goal(self, wp):
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(wp["x"])
        pose.pose.position.y = float(wp["y"])
        q = yaw_to_quaternion(float(wp["yaw"]))
        pose.pose.orientation.x = q["x"]
        pose.pose.orientation.y = q["y"]
        pose.pose.orientation.z = q["z"]
        pose.pose.orientation.w = q["w"]
        goal.pose = pose
        return goal

    def navigate_to(self, wp):
        goal = self._build_goal(wp)
        self.get_logger().info(
            f"→ 下发目标 {wp['name']}（x={wp['x']:.2f}, y={wp['y']:.2f}）"
        )

        send_future = self.client.send_goal_async(goal)
        self._executor.spin_until_future_complete(send_future)
        self._goal_handle = send_future.result()

        if not self._goal_handle.accepted:
            self.get_logger().warn(f"✗ {wp['name']} 目标被拒绝（REJECTED）")
            return "REJECTED"

        result_future = self._goal_handle.get_result_async()
        self._executor.spin_until_future_complete(result_future)
        status = self._goal_handle.status
        text = STATUS_TEXT.get(status, f"STATUS_{status}")

        if status == STATUS_SUCCEEDED:
            self.get_logger().info(f"✓ {wp['name']} 到达（SUCCEEDED）")
        else:
            self.get_logger().warn(f"✗ {wp['name']} 未到达：{text}")
        return text

    def cancel_current(self):
        """Ctrl+C 时取消当前正在执行的目标。"""
        if self._goal_handle is not None:
            self._goal_handle.cancel_async()

    def run(self):
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 /navigate_to_pose 服务不可用，退出。")
            return

        for wp in self.waypoints:
            status = self.navigate_to(wp)
            self.results.append((wp["name"], status))

        total = len(self.results)
        ok = sum(1 for _, s in self.results if s == "SUCCEEDED")
        failed = [name for name, s in self.results if s != "SUCCEEDED"]

        self.get_logger().info("===== 巡逻汇总 =====")
        for name, status in self.results:
            self.get_logger().info(f"  {name}: {status}")

        if not failed:
            self.get_logger().info(f"全部巡逻成功：{ok}/{total}")
        else:
            self.get_logger().warn(
                f"巡逻未全部成功：{ok}/{total} 成功；失败点位：{', '.join(failed)}"
            )


def main():
    if len(sys.argv) < 2:
        print("用法：python3 patrol_node.py <patrol_waypoints.yaml>")
        sys.exit(1)

    rclpy.init()
    node = PatrolNode(sys.argv[1])

    def _sigint(_sig, _frame):
        node.get_logger().warn("收到中断，正在取消当前目标……")
        node.cancel_current()
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _sigint)

    try:
        node.run()
    except KeyboardInterrupt:
        node.get_logger().warn("巡逻被手动取消")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
