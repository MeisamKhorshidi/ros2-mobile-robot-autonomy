import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path as NavPath, Odometry
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from tf2_ros import Buffer, TransformListener
from action_msgs.msg import GoalStatus


START = (-0.272697, -1.161438)
GOAL = (1.316033, -1.256255)

RADIUS = 0.10
HEIGHT = 0.35

YAW = math.atan2(
    GOAL[1] - START[1],
    GOAL[0] - START[0]
)


def yaw_from_quaternion(q):
    return math.atan2(
        2 * (q.w*q.z + q.x*q.y),
        1 - 2 * (q.y*q.y + q.z*q.z)
    )


def path_length(points):
    return sum(
        math.dist(a, b)
        for a, b in zip(points, points[1:])
    )


def path_clearance(points, obstacle):
    distances = []

    for a, b in zip(points, points[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        denom = dx*dx + dy*dy

        if denom == 0:
            distances.append(math.dist(a, obstacle))
            continue

        t = (
            (obstacle[0]-a[0])*dx
            + (obstacle[1]-a[1])*dy
        ) / denom

        t = max(0.0, min(1.0, t))
        nearest = (a[0]+t*dx, a[1]+t*dy)
        distances.append(math.dist(nearest, obstacle))

    return min(distances) if distances else None


class ObstacleExperiment(Node):

    def __init__(self, mode, results_dir):
        super().__init__(
            'obstacle_experiment',
            parameter_overrides=[
                Parameter('use_sim_time', value=True)
            ]
        )

        self.mode = mode
        self.results_dir = Path(results_dir).expanduser()
        self.active = False
        self.phase = 'before_spawn'

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.nav = ActionClient(
            self, NavigateToPose, '/navigate_to_pose'
        )

        self.spawn_client = self.create_client(
            SpawnEntity, '/spawn_entity'
        )

        self.delete_client = self.create_client(
            DeleteEntity, '/delete_entity'
        )

        self.create_subscription(
            NavPath, '/plan', self.plan_callback, 10
        )

        self.create_subscription(
            Odometry, '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.plans = []
        self.trajectory = []
        self.odom_log = []

        self.last_odom = None
        self.distance = 0.0
        self.recoveries = 0
        self.goal_handle = None

        self.obstacle_map = None
        self.obstacle_world = None
        self.spawn_time = None
        self.spawn_attempted = False
        self.spawned = False

        self.obstacle_name = (
            'experiment_obstacle_' + str(int(time.time()))
        )

        self.summary = {'mode': mode, 'start_target_m': START, 'goal_m': GOAL}
        self.started_sim = None
        self.started_wall = None

    def sim_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, future, timeout=15):
        deadline = time.monotonic() + timeout

        while not future.done():
            if time.monotonic() > deadline:
                raise RuntimeError('ROS request timed out')
            rclpy.spin_once(self, timeout_sec=0.05)

        return future.result()

    def readiness(self):
        deadline = time.monotonic() + 15
        first = None

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            now = self.sim_time()

            if now > 0 and first is None:
                first = now

            if (
                first is not None
                and now > first
                and self.last_odom is not None
                and self.tf_buffer.can_transform(
                    'map', 'base_footprint', Time()
                )
                and self.tf_buffer.can_transform(
                    'odom', 'map', Time()
                )
            ):
                return

        raise RuntimeError('Clock, odometry or TF unavailable')

    def get_pose(self):
        tf = self.tf_buffer.lookup_transform(
            'map', 'base_footprint', Time()
        )
        p = tf.transform.translation
        return (p.x, p.y)

    def map_to_world(self, point):
        tf = self.tf_buffer.lookup_transform(
            'odom', 'map', Time()
        )

        t = tf.transform.translation
        yaw = yaw_from_quaternion(tf.transform.rotation)

        x, y = point

        return (
            t.x + math.cos(yaw)*x - math.sin(yaw)*y,
            t.y + math.sin(yaw)*x + math.cos(yaw)*y
        )

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        xy = (p.x, p.y)

        if self.active:
            if self.last_odom is not None:
                self.distance += math.dist(
                    self.last_odom, xy
                )

            self.odom_log.append((
                self.sim_time(), xy[0], xy[1]
            ))

        self.last_odom = xy

    def plan_callback(self, msg):
        if not self.active or msg.header.frame_id != 'map':
            return

        points = [
            (p.pose.position.x, p.pose.position.y)
            for p in msg.poses
        ]

        if len(points) < 2:
            return

        # Ignore paths belonging to the preparation goal.
        if math.dist(points[-1], GOAL) > 0.30:
            return

        self.plans.append({
            'time': self.sim_time(),
            'phase': self.phase,
            'points': points
        })

    def feedback_callback(self, msg):
        if not self.active:
            return

        f = msg.feedback
        p = f.current_pose.pose.position

        self.recoveries = max(
            self.recoveries, f.number_of_recoveries
        )

        self.trajectory.append((
            self.sim_time(),
            p.x, p.y,
            f.distance_remaining,
            f.number_of_recoveries
        ))

    def send_goal(self, point):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        goal.pose.pose.position.x = point[0]
        goal.pose.pose.position.y = point[1]

        goal.pose.pose.orientation.z = math.sin(YAW/2)
        goal.pose.pose.orientation.w = math.cos(YAW/2)

        self.goal_handle = self.wait(
            self.nav.send_goal_async(
                goal,
                feedback_callback=self.feedback_callback
            )
        )

        if not self.goal_handle.accepted:
            self.goal_handle = None
            raise RuntimeError('Navigation goal rejected')

        return self.goal_handle.get_result_async()

    def spawn_obstacle(self):
        points = self.plans[0]['points']

        candidates = [
            p for p in points
            if math.dist(p, self.get_pose()) >= 0.65
            and math.dist(p, GOAL) >= 0.40
        ]

        if not candidates:
            raise RuntimeError(
                'No suitable obstacle location on initial path'
            )

        self.obstacle_map = min(
            candidates,
            key=lambda p: abs(
                math.dist(p, self.get_pose()) - 0.85
            )
        )

        self.obstacle_world = self.map_to_world(
            self.obstacle_map
        )

        sdf = f"""
        <sdf version="1.6">
          <model name="{self.obstacle_name}">
            <static>true</static>
            <link name="body">
              <pose>0 0 {HEIGHT/2} 0 0 0</pose>
              <collision name="collision">
                <geometry>
                  <cylinder>
                    <radius>{RADIUS}</radius>
                    <length>{HEIGHT}</length>
                  </cylinder>
                </geometry>
              </collision>
              <visual name="visual">
                <geometry>
                  <cylinder>
                    <radius>{RADIUS}</radius>
                    <length>{HEIGHT}</length>
                  </cylinder>
                </geometry>
                <material>
                  <ambient>0.9 0.1 0.1 1</ambient>
                  <diffuse>0.9 0.1 0.1 1</diffuse>
                </material>
              </visual>
            </link>
          </model>
        </sdf>
        """

        request = SpawnEntity.Request()
        request.name = self.obstacle_name
        request.xml = sdf
        request.reference_frame = 'world'

        request.initial_pose.position.x = (
            self.obstacle_world[0]
        )
        request.initial_pose.position.y = (
            self.obstacle_world[1]
        )
        request.initial_pose.orientation.w = 1.0

        self.phase = 'spawning'
        self.spawn_attempted = True

        response = self.wait(
            self.spawn_client.call_async(request), 10
        )

        if not response.success:
            raise RuntimeError(response.status_message)

        self.spawned = True
        self.spawn_time = self.sim_time()
        self.phase = 'after_spawn'

        self.get_logger().info(
            f'OBSTACLE INSERTED: map={self.obstacle_map}, '
            f'world={self.obstacle_world}'
        )

    def run(self):
        self.readiness()

        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Nav2 action server unavailable')

        if self.mode == 'obstacle':
            if not self.spawn_client.wait_for_service(
                timeout_sec=10.0
            ):
                raise RuntimeError('Spawn service unavailable')

            if not self.delete_client.wait_for_service(
                timeout_sec=10.0
            ):
                raise RuntimeError('Delete service unavailable')

        self.get_logger().info(
            'Preparing robot at starting position'
        )

        preparation = self.wait(
            self.send_goal(START), 90
        )
        self.goal_handle = None

        if preparation.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('Starting pose preparation failed')

        start = self.get_pose()

        if math.dist(start, START) > 0.30:
            raise RuntimeError('Robot too far from starting pose')

        self.summary['start_pose_estimated_m'] = start
        self.summary['goal_m'] = GOAL

        self.active = True
        start_sim = self.sim_time()
        start_wall = time.monotonic()
        self.started_sim = start_sim
        self.started_wall = start_wall

        self.get_logger().info(
            f'Starting {self.mode} experiment: {START} -> {GOAL}'
        )

        result_future = self.send_goal(GOAL)

        while not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)

            if (
                self.mode == 'obstacle'
                and self.plans
                and not self.spawn_attempted
                and not result_future.done()
            ):
                self.spawn_obstacle()

            if time.monotonic() - start_wall > 120:
                self.summary['status'] = 'TIMEOUT'
                raise RuntimeError('Experiment timed out')

        result = result_future.result()
        self.goal_handle = None
        self.active = False

        labels = {
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
            GoalStatus.STATUS_CANCELED: 'CANCELED'
        }

        self.summary.update({
            'status': labels.get(
                result.status, str(result.status)
            ),
            'duration_sim_s': round(
                self.sim_time()-start_sim, 3
            ),
            'duration_wall_s': round(
                time.monotonic()-start_wall, 3
            ),
            'path_length_odom_m': round(self.distance, 4),
            'estimated_goal_error_m': round(
                math.dist(self.get_pose(), GOAL), 4
            ),
            'recoveries': self.recoveries
        })

    def cleanup(self):
        self.active = False

        if self.started_sim is not None and 'duration_sim_s' not in self.summary:
            self.summary.update({
                'duration_sim_s': round(self.sim_time() - self.started_sim, 3),
                'duration_wall_s': round(time.monotonic() - self.started_wall, 3),
                'path_length_odom_m': round(self.distance, 4),
                'recoveries': self.recoveries,
            })

        if self.goal_handle is not None:
            try:
                self.wait(
                    self.goal_handle.cancel_goal_async(), 5
                )
                self.wait(
                    self.goal_handle.get_result_async(), 10
                )
            except Exception as exc:
                self.get_logger().warning(str(exc))

        if self.spawn_attempted:
            try:
                request = DeleteEntity.Request()
                request.name = self.obstacle_name
                response = self.wait(
                    self.delete_client.call_async(request), 5
                )
                self.summary['obstacle_removed'] = (
                    response.success
                )
            except Exception as exc:
                self.get_logger().warning(str(exc))

    def save(self):
        output = (
            self.results_dir / datetime.now().strftime(
                'obstacle_%Y%m%d_%H%M%S_%f'
            )
        )
        output.mkdir(parents=True)

        after = [
            p for p in self.plans
            if p['phase'] == 'after_spawn'
        ]

        self.summary.update({
            'obstacle_spawned': self.spawned,
            'obstacle_map_m': self.obstacle_map,
            'obstacle_world_m': self.obstacle_world,
            'spawn_sim_time_s': self.spawn_time,
            'plans_received': len(self.plans),
            'plans_after_spawn': len(after),
            'initial_plan_length_m': (
                path_length(self.plans[0]['points'])
                if self.plans else None
            )
        })

        if self.spawned and self.odom_log:
            samples = [
                math.dist((x, y), self.obstacle_world)
                for t, x, y in self.odom_log
                if t >= self.spawn_time
            ]

            self.summary['min_robot_center_distance_m'] = (
                min(samples) if samples else None
            )

            self.summary['initial_plan_obstacle_distance_m'] = (
                path_clearance(
                    self.plans[0]['points'],
                    self.obstacle_map
                )
            )

        with open(output / 'plans.csv', 'w') as f:
            writer = csv.writer(f)
            writer.writerow([
                'plan_id', 'sim_time_s', 'phase',
                'point_id', 'x_m', 'y_m'
            ])

            for i, plan in enumerate(self.plans):
                for j, (x, y) in enumerate(plan['points']):
                    writer.writerow([
                        i, plan['time'], plan['phase'],
                        j, x, y
                    ])

        with open(output / 'trajectory.csv', 'w') as f:
            writer = csv.writer(f)
            writer.writerow([
                'sim_time_s', 'x_m', 'y_m',
                'distance_remaining_m', 'recoveries'
            ])
            writer.writerows(self.trajectory)

        with open(output / 'odometry.csv', 'w') as f:
            writer = csv.writer(f)
            writer.writerow(['sim_time_s', 'x_m', 'y_m'])
            writer.writerows(self.odom_log)

        (output / 'summary.json').write_text(
            json.dumps(self.summary, indent=2)
        )

        print('\n===== EXPERIMENT RESULTS =====')
        print(json.dumps(self.summary, indent=2))
        print(f'\nResults saved to: {output}')


def main():
    global START, GOAL, YAW
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mode',
        required=True,
        choices=['baseline', 'obstacle']
    )
    parser.add_argument(
        '--start', nargs=2, type=float, default=START
    )
    parser.add_argument(
        '--goal', nargs=2, type=float, default=GOAL
    )
    parser.add_argument('--results-dir', type=Path, default=Path('results'))
    args = parser.parse_args()

    START = tuple(args.start)
    GOAL = tuple(args.goal)
    YAW = math.atan2(
        GOAL[1] - START[1],
        GOAL[0] - START[0]
    )

    rclpy.init(
        args=[],
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = ObstacleExperiment(args.mode, args.results_dir)

    try:
        node.run()
    except KeyboardInterrupt:
        node.summary['status'] = 'INTERRUPTED'
    except Exception as exc:
        node.summary.setdefault('status', 'ERROR')
        node.summary['error'] = str(exc)
    finally:
        node.cleanup()
        node.save()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
