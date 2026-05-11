#!/usr/bin/env python3
"""
coverage_planner_node.py — Industry-Grade Autonomous Vacuum Coverage Planner
with Simulated Docking Support
============================================================================
Robot behavior (full lifecycle):
  IDLE → CLEANING (row-by-row zigzag) → RETURNING_HOME → DOCKING → IDLE

Obstacle handling (like iRobot Roomba):
  Nav2 fail → wait 3s → retry (x3) → skip row → continue
"""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import NavigateToPose


class State:
    IDLE           = "IDLE"
    CLEANING       = "CLEANING"
    PAUSED         = "PAUSED"
    RETURNING_HOME = "RETURNING_HOME"
    DOCKING        = "DOCKING"
    DOCKED         = "DOCKED"
    UNDOCKING      = "UNDOCKING"
    EMERGENCY_STOP = "EMERGENCY_STOP"
    DONE           = "DONE"


MAX_RETRIES_PER_ROW = 3
OBSTACLE_WAIT_SEC   = 3.0
MIN_SPACING         = 0.25
MAX_SPACING         = 1.20
EDGE_MARGIN         = 0.35

DOCK_X   = 0.0
DOCK_Y   = 0.0
DOCK_YAW = 0.0


class CoveragePlannerNode(Node):

    def __init__(self):
        super().__init__("coverage_planner_node")
        cb = ReentrantCallbackGroup()

        self.create_subscription(
            String,
            "/selected_area",
            self.selected_area_callback,
            10,
            callback_group=cb
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self.amcl_pose_callback,
            10,
            callback_group=cb
        )

        self.create_subscription(
            Bool,
            "/cleaning_pause",
            self.pause_callback,
            10,
            callback_group=cb
        )

        self.create_subscription(
            Bool,
            "/emergency_stop",
            self.estop_callback,
            10,
            callback_group=cb
        )

        self.create_subscription(
            Bool,
            "/dock_command",
            self.dock_command_callback,
            10,
            callback_group=cb
        )

        self.path_pub = self.create_publisher(
            Path, "/cleaning_path", 10)

        self.status_pub = self.create_publisher(
            String, "/cleaning_status", 10)

        self.cmd_vel_pub = self.create_publisher(
            Twist, "/cmd_vel", 10)

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            "/navigate_to_pose",
            callback_group=cb
        )

        self.state             = State.IDLE
        self.current_x         = None
        self.current_y         = None
        self.current_yaw       = None

        self.start_x           = None
        self.start_y           = None
        self.start_yaw         = None

        self.rows              = []
        self.current_row_index = 0
        self.row_retry_count   = 0
        self.skipped_rows      = []

        self.estop_active      = False
        self.paused            = False
        self.cleaning_active   = False

        self.battery_pct       = 100

        self.dock_x            = DOCK_X
        self.dock_y            = DOCK_Y
        self.dock_yaw          = DOCK_YAW

        self.create_timer(
            1.0,
            self.publish_status,
            callback_group=cb
        )

        self.create_timer(
            5.0,
            self._simulate_battery,
            callback_group=cb
        )

        self._banner()

    def _banner(self):
        self.get_logger().info("=" * 58)
        self.get_logger().info(
            "  AutoVac Coverage Planner — Industry + Dock Mode")
        self.get_logger().info(
            f"  Dock position: x={DOCK_X} y={DOCK_Y} yaw={DOCK_YAW}")
        self.get_logger().info(
            "  /dock_command true  → dock robot")
        self.get_logger().info(
            "  /dock_command false → undock robot")
        self.get_logger().info("=" * 58)

    def _simulate_battery(self):

        if self.state == State.CLEANING:
            self.battery_pct = max(0, self.battery_pct - 2)

        elif self.state == State.DOCKED:
            self.battery_pct = min(100, self.battery_pct + 10)

        if self.battery_pct <= 10 and self.state == State.CLEANING:
            self.get_logger().warn(
                "Battery critical! Auto-docking for charge.")
            self._abort_and_dock()

    def _abort_and_dock(self):

        if not self.cleaning_active:
            return

        self.cleaning_active = False
        self.state = State.RETURNING_HOME

        self.stop_robot()
        self.return_to_start(then_dock=True)

    def amcl_pose_callback(self, msg):

        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        self.current_yaw = self._quat_to_yaw(
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w
        )

    def pause_callback(self, msg):

        if msg.data:

            if self.state == State.CLEANING:
                self.paused = True
                self.state = State.PAUSED

                self.stop_robot()

                self.get_logger().info("⏸  PAUSED")

        else:

            if self.state == State.PAUSED:
                self.paused = False
                self.state = State.CLEANING

                self.get_logger().info("▶  RESUMED")

                self.go_to_row_start()

    def estop_callback(self, msg):

        if msg.data:

            self.estop_active = True
            self.cleaning_active = False

            self.state = State.EMERGENCY_STOP

            self.stop_robot()

            self.get_logger().error("🛑  EMERGENCY STOP")

        else:

            if self.state == State.EMERGENCY_STOP:

                self.estop_active = False

                self._reset()

                self.get_logger().info(
                    "✅  Emergency stop cleared — IDLE")

    def dock_command_callback(self, msg):

        if msg.data:

            if self.state not in [
                State.IDLE,
                State.DONE,
                State.RETURNING_HOME
            ]:
                self.get_logger().warn(
                    f"Cannot dock from state [{self.state}]")
                return

            self.get_logger().info(
                "🔌 Dock command received — navigating to dock")

            self._go_to_dock()

        else:

            if self.state == State.DOCKED:

                self.get_logger().info(
                    "🔓 Undock command — robot ready")

                self.state = State.IDLE

                self.get_logger().info(
                    "System IDLE — ready for cleaning")

            else:

                self.get_logger().warn(
                    f"Undock ignored — not currently docked [{self.state}]")

    def selected_area_callback(self, msg):

        if self.state not in [State.IDLE, State.DONE]:
            self.get_logger().warn(
                f"Busy [{self.state}] — ignoring new area")
            return

        if self.current_x is None:

            self.get_logger().warn(
                "Waiting for AMCL pose (up to 15s)...")

            deadline = time.time() + 15.0

            while self.current_x is None and time.time() < deadline:
                time.sleep(0.5)

        if self.current_x is None:

            self.get_logger().error(
                "AMCL pose unavailable. Check Nav2 and set 2D Pose Estimate in RViz."
            )

            return

        self.start_x = float(self.current_x)
        self.start_y = float(self.current_y)
        self.start_yaw = float(self.current_yaw)

        self.get_logger().info(
            f"Home saved: x={self.start_x:.2f} y={self.start_y:.2f}"
        )

        try:

            area = json.loads(msg.data)

            x_min = float(area["x_min"])
            x_max = float(area["x_max"])

            y_min = float(area["y_min"])
            y_max = float(area["y_max"])

            spacing = float(area.get("spacing", 0.40))

        except Exception as e:

            self.get_logger().error(f"Invalid area JSON: {e}")
            return

        spacing = max(MIN_SPACING, min(spacing, MAX_SPACING))

        self.rows = self._generate_rows(
            x_min,
            x_max,
            y_min,
            y_max,
            spacing
        )

        if not self.rows:
            self.get_logger().error(
                "Area too small — no rows generated")
            return

        self.path_pub.publish(self._build_path(self.rows))

        self.current_row_index = 0
        self.row_retry_count = 0
        self.skipped_rows = []

        self.estop_active = False
        self.paused = False
        self.cleaning_active = True

        self.state = State.CLEANING

        self.get_logger().info(
            f"Cleaning {len(self.rows)} rows @ spacing={spacing:.2f}m"
        )

        self.go_to_row_start()

    def _generate_rows(self, x_min, x_max, y_min, y_max, spacing):

        x_min += EDGE_MARGIN
        x_max -= EDGE_MARGIN

        y_min += EDGE_MARGIN
        y_max -= EDGE_MARGIN

        if x_max <= x_min or y_max <= y_min:
            return []

        rows = []

        y = y_min
        d = 1

        while y <= y_max + 1e-6:

            if d == 1:
                rows.append(((x_min, y), (x_max, y)))
            else:
                rows.append(((x_max, y), (x_min, y)))

            y += spacing
            d *= -1

        self.get_logger().info(
            f"Generated {len(rows)} rows")

        return rows

    def go_to_row_start(self):

        if not self.cleaning_active:
            return

        if self.estop_active or self.state == State.PAUSED:
            return

        if self.current_row_index >= len(self.rows):

            self.get_logger().info(
                f"All rows done. Skipped={self.skipped_rows}. Returning home."
            )

            self.cleaning_active = False

            self.return_to_start(then_dock=True)

            return

        start, end = self.rows[self.current_row_index]

        self.get_logger().info(
            f"→ Row {self.current_row_index+1}/{len(self.rows)} "
            f"retry={self.row_retry_count}"
        )

        self._send_goal(
            self._make_pose(
                start[0],
                start[1],
                self._yaw_between(start, end)
            ),
            "ROW_START"
        )

    def go_to_row_end(self):

        if not self.cleaning_active:
            return

        if self.estop_active or self.state == State.PAUSED:
            return

        if self.current_row_index >= len(self.rows):
            self.get_logger().warn("No more rows left")
            return

        start, end = self.rows[self.current_row_index]

        self._send_goal(
            self._make_pose(
                end[0],
                end[1],
                self._yaw_between(start, end)
            ),
            "ROW_END"
        )

    def return_to_start(self, then_dock=False):

        if self.start_x is None:
            self._finish()
            return

        self.state = State.RETURNING_HOME
        self._then_dock = then_dock

        self.get_logger().info(
            f"Returning home x={self.start_x:.2f} y={self.start_y:.2f}"
        )

        self._send_goal(
            self._make_pose(
                self.start_x,
                self.start_y,
                self.start_yaw
            ),
            "RETURN_HOME"
        )

    def _go_to_dock(self):

        self.state = State.DOCKING

        self.get_logger().info(
            f"🔌 Navigating to dock: x={self.dock_x} y={self.dock_y}"
        )

        self._send_goal(
            self._make_pose(
                self.dock_x,
                self.dock_y,
                self.dock_yaw
            ),
            "DOCK"
        )

    def _send_goal(self, pose, mode):

        if not self.nav_client.wait_for_server(timeout_sec=8.0):

            self.get_logger().error(
                "/navigate_to_pose not available")

            self._on_failure(mode)

            return

        goal = NavigateToPose.Goal()

        goal.pose = pose
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        future = self.nav_client.send_goal_async(goal)

        future.add_done_callback(
            lambda f: self._on_response(f, mode)
        )

    def _on_response(self, future, mode):

        try:
            handle = future.result()

        except Exception as e:

            self.get_logger().error(
                f"Goal error [{mode}]: {e}")

            self._on_failure(mode)

            return

        if not handle or not handle.accepted:

            self.get_logger().error(
                f"Goal rejected [{mode}]")

            self._on_failure(mode)

            return

        self.get_logger().info(
            f"Goal accepted [{mode}]")

        handle.get_result_async().add_done_callback(
            lambda f: self._on_result(f, mode)
        )

    def _on_result(self, future, mode):

        if self.estop_active:
            return

        try:
            result = future.result()

        except Exception as e:

            self.get_logger().error(
                f"Result error [{mode}]: {e}")

            self._on_failure(mode)

            return

        if result is None or result.status != 4:

            self.get_logger().warn(
                f"Goal failed [{mode}] "
                f"status={result.status if result else 'None'}"
            )

            self._on_failure(mode)

            return

        if mode == "ROW_START":

            if not self.cleaning_active:
                return

            self.row_retry_count = 0

            self.go_to_row_end()

        elif mode == "ROW_END":

            if not self.cleaning_active:
                return

            self.get_logger().info(
                f"✓ Row {self.current_row_index+1} done"
            )

            self.current_row_index += 1

            self.row_retry_count = 0

            self.go_to_row_start()

        elif mode == "RETURN_HOME":

            self.get_logger().info("✓ Home reached")

            if getattr(self, '_then_dock', False):
                self._go_to_dock()
            else:
                self._finish()

        elif mode == "DOCK":

            self.state = State.DOCKED

            self.get_logger().info(
                "🔋 Docked! Simulated charging started."
            )

            self._reset()

    def _on_failure(self, mode):

        if self.estop_active:
            return

        if mode in ["RETURN_HOME", "DOCK"]:

            self.get_logger().error(
                f"{mode} failed — stopping safely"
            )

            self.cleaning_active = False

            self._finish()

            return

        if not self.cleaning_active:
            return

        self.row_retry_count += 1

        self.get_logger().warn(
            f"Row {self.current_row_index+1} fail "
            f"[{self.row_retry_count}/{MAX_RETRIES_PER_ROW}]"
        )

        if self.row_retry_count <= MAX_RETRIES_PER_ROW:

            self.get_logger().info(
                f"Waiting {OBSTACLE_WAIT_SEC}s — obstacle may clear..."
            )

            self.stop_robot()

            time.sleep(OBSTACLE_WAIT_SEC)

            if not self.estop_active and self.cleaning_active:
                self.go_to_row_start()

        else:

            self.get_logger().warn(
                f"Row {self.current_row_index+1} skipped "
                f"(permanent obstacle)"
            )

            self.skipped_rows.append(
                self.current_row_index + 1)

            self.current_row_index += 1

            self.row_retry_count = 0

            if self.current_row_index >= len(self.rows):

                self.cleaning_active = False

                self.return_to_start(then_dock=True)

            else:

                self.go_to_row_start()

    def _finish(self):

        self.cleaning_active = False

        self.stop_robot()

        summary = {
            "state": State.DONE,
            "total_rows": len(self.rows),
            "cleaned_rows": len(self.rows) - len(self.skipped_rows),
            "skipped_rows": self.skipped_rows,
            "battery_pct": self.battery_pct,
        }

        self.get_logger().info(
            f"Task complete: {summary}"
        )

        self._pub_status(summary)

        self._reset()

    def _reset(self):

        self.cleaning_active = False

        self.rows = []

        self.current_row_index = 0
        self.row_retry_count = 0

        self.skipped_rows = []

        self.start_x = None
        self.start_y = None
        self.start_yaw = None

        self._then_dock = False

        if self.state not in [
            State.DOCKED,
            State.EMERGENCY_STOP
        ]:
            self.state = State.IDLE

        self.get_logger().info(
            "System IDLE — ready for next job"
        )

    def stop_robot(self):

        stop = Twist()

        for _ in range(20):
            self.cmd_vel_pub.publish(stop)

    def publish_status(self):

        total = len(self.rows)

        cleaned = max(
            0,
            self.current_row_index - len(self.skipped_rows)
        )

        pct = int((cleaned / total) * 100) if total > 0 else 0

        status = {
            "state": self.state,
            "total_rows": total,
            "current_row": self.current_row_index,
            "cleaned_rows": cleaned,
            "skipped_rows": self.skipped_rows,
            "progress_pct": pct,
            "battery_pct": self.battery_pct,
            "robot_x": round(self.current_x, 3) if self.current_x else None,
            "robot_y": round(self.current_y, 3) if self.current_y else None,
            "row_retry_count": self.row_retry_count,
            "dock_x": self.dock_x,
            "dock_y": self.dock_y,
        }

        self._pub_status(status)

    def _pub_status(self, data):

        msg = String()

        msg.data = json.dumps(data)

        self.status_pub.publish(msg)

    def _build_path(self, rows):

        p = Path()

        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()

        for s, e in rows:

            yaw = self._yaw_between(s, e)

            p.poses.append(
                self._make_pose(s[0], s[1], yaw)
            )

            p.poses.append(
                self._make_pose(e[0], e[1], yaw)
            )

        return p

    def _make_pose(self, x, y, yaw):

        p = PoseStamped()

        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()

        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.position.z = 0.0

        qz, qw = self._yaw_to_quat(yaw)

        p.pose.orientation.z = qz
        p.pose.orientation.w = qw

        return p

    def _yaw_between(self, s, e):

        return math.atan2(
            e[1] - s[1],
            e[0] - s[0]
        )

    def _yaw_to_quat(self, yaw):

        return (
            math.sin(yaw / 2.0),
            math.cos(yaw / 2.0)
        )

    def _quat_to_yaw(self, qz, qw):

        return math.atan2(
            2.0 * qw * qz,
            1.0 - 2.0 * qz * qz
        )


def main(args=None):

    rclpy.init(args=args)

    node = CoveragePlannerNode()

    executor = rclpy.executors.MultiThreadedExecutor()

    executor.add_node(node)

    try:
        executor.spin()

    except KeyboardInterrupt:
        pass

    finally:

        if rclpy.ok():
            node.stop_robot()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()