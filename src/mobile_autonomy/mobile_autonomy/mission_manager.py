import argparse
import csv
import json
import math
import time
import yaml
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry

from tf2_ros import Buffer, TransformListener, TransformException


class MissionManager(Node):

    def __init__(self, writer):
        super().__init__(
            "mission_manager",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        self.client = ActionClient(
            self, NavigateToPose, "navigate_to_pose"
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.create_subscription(
            Odometry, "/odom", self.odom_callback,
            qos_profile_sensor_data
        )

        self.writer = writer
        self.current_wp = ""
        self.tracking = False
        self.last_odom = None
        self.path_length = 0.0
        self.odom_samples = 0
        self.recoveries = 0
        self.last_log = 0.0
        self.active_goal = None
        self.result_future = None

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        current = (p.x, p.y)

        if self.tracking:
            self.odom_samples += 1
            if self.last_odom is not None:
                self.path_length += math.dist(
                    current, self.last_odom
                )

        self.last_odom = current

    def sim_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def get_pose(self):
        deadline = time.monotonic() + 10.0

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            try:
                tf = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", Time()
                )

                p = tf.transform.translation
                q = tf.transform.rotation

                yaw = math.atan2(
                    2 * (q.w * q.z + q.x * q.y),
                    1 - 2 * (q.y**2 + q.z**2)
                )

                return p.x, p.y, yaw

            except TransformException:
                continue

        return None

    def wait_future(self, future, timeout):
        deadline = time.monotonic() + timeout

        while not future.done() and rclpy.ok():
            if time.monotonic() >= deadline:
                return False

            rclpy.spin_once(self, timeout_sec=0.1)

        return future.done()

    def feedback_callback(self, msg):
        fb = msg.feedback
        p = fb.current_pose.pose.position

        self.recoveries = max(
            self.recoveries, fb.number_of_recoveries
        )

        self.writer.writerow([
            self.current_wp,
            self.sim_time(),
            p.x,
            p.y,
            fb.current_pose.header.frame_id,
            fb.distance_remaining,
            fb.number_of_recoveries
        ])

        if time.monotonic() - self.last_log >= 3.0:
            self.get_logger().info(
                f"{self.current_wp}: "
                f"Remaining={fb.distance_remaining:.2f} m, "
                f"Recoveries={fb.number_of_recoveries}"
            )
            self.last_log = time.monotonic()

    def cancel_current_goal(self):
        if self.active_goal is None:
            return True

        if self.result_future.done():
            return True

        future = self.active_goal.cancel_goal_async()

        if not self.wait_future(future, 5.0):
            return False

        return self.wait_future(self.result_future, 10.0)

    def wait_for_clock(self):
        deadline = time.monotonic() + 10.0
        first_time = None

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = self.sim_time()

            if now > 0:
                if first_time is None:
                    first_time = now
                elif now > first_time:
                    return

        raise RuntimeError("Simulation clock not advancing")

    def navigate(self, wp, timeout):
        self.wait_for_clock()
        start = self.get_pose()

        if start is None:
            raise RuntimeError("Localization unavailable")

        if self.sim_time() <= 0:
            raise RuntimeError("Simulation clock unavailable")

        x = float(wp["x"])
        y = float(wp["y"])

        if math.hypot(x - start[0], y - start[1]) < 0.05:
            yaw = start[2]
        else:
            yaw = math.atan2(y - start[1], x - start[0])

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.current_wp = wp["name"]
        self.path_length = 0.0
        self.odom_samples = 0
        self.recoveries = 0
        self.tracking = True

        start_time = self.sim_time()
        start_wall = time.monotonic()

        self.get_logger().info(
            f"Navigating to {self.current_wp}: ({x:.3f}, {y:.3f})"
        )

        future = self.client.send_goal_async(
            goal, feedback_callback=self.feedback_callback
        )

        if not self.wait_future(future, 15.0):
            self.tracking = False
            raise RuntimeError("Goal acceptance timed out")

        handle = future.result()

        if not handle.accepted:
            self.tracking = False
            return {"waypoint": self.current_wp, "status": "REJECTED"}

        self.active_goal = handle
        self.result_future = handle.get_result_async()

        if self.wait_future(self.result_future, timeout):
            code = self.result_future.result().status

            status = (
                "SUCCEEDED"
                if code == GoalStatus.STATUS_SUCCEEDED
                else "FAILED"
            )
        else:
            status = "TIMEOUT" if self.cancel_current_goal() \
                     else "CANCEL_UNCONFIRMED"

        self.tracking = False

        duration = self.sim_time() - start_time
        wall_duration = time.monotonic() - start_wall

        end = self.get_pose()
        error = None
        heading_error = None

        if end is not None:
            error = math.hypot(end[0] - x, end[1] - y)
            heading_error = math.degrees(abs(math.atan2(
                math.sin(end[2] - yaw),
                math.cos(end[2] - yaw)
            )))

        result = {
            "waypoint": self.current_wp,
            "status": status,
            "goal_x_m": x,
            "goal_y_m": y,
            "duration_sim_s": round(duration, 3),
            "duration_wall_s": round(wall_duration, 3),
            "path_length_odom_m": (
                round(self.path_length, 4)
                if self.odom_samples > 0 else None
            ),
            "estimated_position_error_m": (
                round(error, 4) if error is not None else None
            ),
            "estimated_heading_error_deg": (
                round(heading_error, 3)
                if heading_error is not None else None
            ),
            "recoveries": self.recoveries
        }

        if self.result_future.done():
            self.active_goal = None

        print(json.dumps(result, indent=2))

        return result


def main():
    parser = argparse.ArgumentParser(description="Execute a sequential Nav2 mission in simulation.")
    parser.add_argument("--config", type=Path, default=None)
    parser.add_argument("--results-dir", type=Path, default=Path("results"))
    args = parser.parse_args()
    config_path = args.config or (
        Path(get_package_share_directory("mobile_autonomy")) / "config" / "mission.yaml"
    )
    config = yaml.safe_load(config_path.read_text())

    output = args.results_dir.expanduser() / datetime.now().strftime(
        "mission_%Y%m%d_%H%M%S_%f"
    )
    output.mkdir(parents=True)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    results = []
    mission_status = "INCOMPLETE"

    with (output / "trajectory.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "waypoint", "sim_time_s", "x_m", "y_m",
            "frame_id", "distance_remaining_m", "recoveries"
        ])

        node = MissionManager(writer)

        try:
            if not node.client.wait_for_server(timeout_sec=15.0):
                raise RuntimeError("Nav2 action server unavailable")

            for wp in config["waypoints"]:
                result = node.navigate(
                    wp, config["goal_timeout_s"]
                )
                results.append(result)

                if result["status"] != "SUCCEEDED":
                    mission_status = "FAILED"
                    break
            else:
                mission_status = "COMPLETED"

        except KeyboardInterrupt:
            mission_status = "INTERRUPTED"

        except Exception as exc:
            mission_status = "ERROR"
            node.get_logger().error(str(exc))

        finally:
            if not node.cancel_current_goal():
                node.get_logger().error(
                    "Cancellation not confirmed. Check Nav2 immediately."
                )
            node.destroy_node()
            rclpy.shutdown()

    summary = {
        "mission_status": mission_status,
        "total_waypoints": len(config["waypoints"]),
        "successful_waypoints": sum(
            r["status"] == "SUCCEEDED" for r in results
        ),
        "results": results
    }

    (output / "summary.json").write_text(
        json.dumps(summary, indent=2)
    )

    print("\n===== MISSION RESULTS =====")
    print(json.dumps(summary, indent=2))
    print(f"\nResults saved to: {output.resolve()}")


if __name__ == "__main__":
    main()
