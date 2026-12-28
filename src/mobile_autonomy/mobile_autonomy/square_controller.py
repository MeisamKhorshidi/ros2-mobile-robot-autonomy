import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


class SquareController(Node):

    def __init__(self):
        super().__init__('square_controller')

        self.declare_parameter('mode', 'open_loop')
        self.declare_parameter('side_length', 0.5)
        self.declare_parameter('linear_speed', 0.12)
        self.declare_parameter('angular_speed', 0.5)
        self.declare_parameter('results_dir', str(Path.cwd() / 'results'))

        self.mode = self.get_parameter('mode').value
        self.side = self.get_parameter('side_length').value
        self.v_max = self.get_parameter('linear_speed').value
        self.w_max = self.get_parameter('angular_speed').value

        if self.mode not in ('open_loop', 'feedback'):
            raise ValueError('Invalid controller mode')

        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('This controller is simulation-only.')

        if not (0.0 < self.side <= 2.0):
            raise ValueError('Invalid side length')

        if not (0.0 < self.v_max <= 0.2):
            raise ValueError('Invalid linear speed')

        if not (0.0 < self.w_max <= 1.0):
            raise ValueError('Invalid angular speed')

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.pose = None
        self.odom_stamp = None
        self.start_pose = None
        self.start_time = None
        self.phase_start = None

        self.waypoints = []
        self.leg = 0
        self.phase = 'drive'
        self.finished = False
        self.status = 'interrupted'
        self.records = []

        self.timer = self.create_timer(0.05, self.control)

        self.get_logger().info(
            f'Controller mode: {self.mode}'
        )

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y ** 2 + q.z ** 2)
        )

        self.pose = (p.x, p.y, yaw)

        self.odom_stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

    def publish_velocity(self, v, w):
        cmd = Twist()
        cmd.linear.x = clamp(v, 0.0, self.v_max)
        cmd.angular.z = clamp(w, -self.w_max, self.w_max)
        self.publisher.publish(cmd)

    def initialize_path(self, now):
        x, y, yaw = self.pose

        self.start_pose = self.pose
        self.start_time = now
        self.phase_start = now

        local_points = [
            (self.side, 0.0),
            (self.side, self.side),
            (0.0, self.side),
            (0.0, 0.0)
        ]

        for lx, ly in local_points:
            gx = x + math.cos(yaw) * lx - math.sin(yaw) * ly
            gy = y + math.sin(yaw) * lx + math.cos(yaw) * ly
            self.waypoints.append((gx, gy))

        self.get_logger().info('Starting square trajectory')

    def transition(self, phase, now):
        self.phase = phase
        self.phase_start = now

        self.get_logger().info(
            f'Leg {self.leg + 1}: {phase}'
        )

    def control(self):
        now = self.get_clock().now().nanoseconds * 1e-9

        if self.finished or self.pose is None or now <= 0.0:
            return

        age = now - self.odom_stamp

        if age > 0.5 or age < -0.1:
            self.publish_velocity(0.0, 0.0)

            if self.start_time is not None:
                self.status = 'stale_odometry'
                self.finished = True

            return

        if not all(math.isfinite(value) for value in self.pose):
            self.publish_velocity(0.0, 0.0)
            self.status = 'invalid_odometry'
            self.finished = True
            return

        if self.start_pose is None:
            self.initialize_path(now)

        elapsed = now - self.phase_start
        x, y, yaw = self.pose

        v = 0.0
        w = 0.0

        if self.phase == 'drive':

            if self.mode == 'open_loop':
                duration = self.side / self.v_max

                if elapsed >= duration:
                    self.transition('settle_drive', now)
                else:
                    v = self.v_max

            else:
                goal_x, goal_y = self.waypoints[self.leg]

                dx = goal_x - x
                dy = goal_y - y

                distance = math.hypot(dx, dy)
                heading_error = wrap_angle(
                    math.atan2(dy, dx) - yaw
                )

                if distance <= 0.01:
                    self.transition('settle_drive', now)

                else:
                    w = clamp(
                        2.0 * heading_error,
                        -self.w_max,
                        self.w_max
                    )

                    if abs(heading_error) < 0.5:
                        v = clamp(
                            0.8 * distance,
                            0.025,
                            self.v_max
                        )

        elif self.phase == 'settle_drive':

            if elapsed >= 0.35:
                self.transition('turn', now)

        elif self.phase == 'turn':

            if self.mode == 'open_loop':
                duration = (math.pi / 2.0) / self.w_max

                if elapsed >= duration:
                    self.transition('settle_turn', now)
                else:
                    w = self.w_max

            else:
                target_yaw = wrap_angle(
                    self.start_pose[2]
                    + (self.leg + 1) * math.pi / 2.0
                )

                error = wrap_angle(target_yaw - yaw)

                if abs(error) <= math.radians(1.0):
                    self.transition('settle_turn', now)

                else:
                    w = math.copysign(
                        clamp(
                            1.8 * abs(error),
                            0.05,
                            self.w_max
                        ),
                        error
                    )

        elif self.phase == 'settle_turn':

            if elapsed >= 0.35:

                if self.leg == 3:
                    self.status = 'completed'
                    self.finished = True
                else:
                    self.leg += 1
                    self.transition('drive', now)

        if elapsed > max(
            20.0,
            4.0 * self.side / self.v_max,
            4.0 * math.pi / (2.0 * self.w_max)
        ):
            self.status = 'phase_timeout'
            self.finished = True

        if self.finished:
            v = 0.0
            w = 0.0

        self.publish_velocity(v, w)

        self.records.append([
            now - self.start_time,
            x,
            y,
            yaw,
            self.leg + 1,
            self.phase,
            v,
            w
        ])

    def save_results(self):

        if not self.records or self.start_pose is None:
            return

        output = Path(self.get_parameter('results_dir').value).expanduser()

        output.mkdir(parents=True, exist_ok=True)

        run_id = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        prefix = output / f'{self.mode}_{run_id}'

        with prefix.with_suffix('.csv').open('w') as file:
            writer = csv.writer(file)
            writer.writerow([
                'time_s', 'x_m', 'y_m', 'yaw_rad',
                'leg', 'phase', 'linear_command_mps',
                'angular_command_radps'
            ])
            writer.writerows(self.records)

        x0, y0, yaw0 = self.start_pose
        x1, y1, yaw1 = self.pose

        closing_error = math.hypot(x1 - x0, y1 - y0)

        heading_error = math.degrees(
            abs(wrap_angle(yaw1 - yaw0))
        )

        path_length = sum(
            math.hypot(b[1] - a[1], b[2] - a[2])
            for a, b in zip(self.records, self.records[1:])
        )

        summary = {
            'mode': self.mode,
            'status': self.status,
            'side_length_m': self.side,
            'closing_error_m': closing_error,
            'heading_error_deg': heading_error,
            'path_length_m': path_length,
            'duration_s': self.records[-1][0]
        }

        with prefix.with_suffix('.json').open('w') as file:
            json.dump(summary, file, indent=2)

        print('\n===== SQUARE TRAJECTORY RESULTS =====')
        print(json.dumps(summary, indent=2))
        print(f'\nResults saved to: {output}')


def main(args=None):
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = None

    try:
        node = SquareController()
        waiting_since = time.monotonic()

        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)

            if (
                node.start_time is None
                and time.monotonic() - waiting_since > 15.0
            ):
                node.status = 'startup_timeout'
                break

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            if rclpy.ok():
                for _ in range(5):
                    node.publish_velocity(0.0, 0.0)
                    time.sleep(0.05)

            node.save_results()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
