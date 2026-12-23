import json
import math
import os
import sys
import time

from action_msgs.msg import GoalStatus
from digits_nav2.evaluation import (default_results_dir, default_route_file,
                                    evaluate, load_route, write_csv,
                                    yaw_from_quaternion)
from geometry_msgs.msg import (PointStamped, PoseStamped,
                               PoseWithCovarianceStamped, TwistStamped)
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
}
LIFECYCLE_MANAGERS = ['lifecycle_manager_localization',
                      'lifecycle_manager_navigation']


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class NavExperiment(Node):

    def __init__(self):
        super().__init__(
            'nav_experiment',
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.route_file = self.declare_parameter('route_file', '').value \
            or default_route_file()
        self.output_dir = self.declare_parameter('output_dir', '').value \
            or default_results_dir()
        self.run_name = self.declare_parameter('run_name', 'run').value
        self.params_name = self.declare_parameter('params', 'tuned').value
        self.route = load_route(self.route_file)
        limit = float(self.declare_parameter('task_time_limit', -1.0).value)
        if limit > 0:
            self.route['task_time_limit'] = limit
        self.startup_timeout = float(
            self.declare_parameter('startup_timeout', 240.0).value)
        self.settle_time = float(
            self.declare_parameter('settle_time', 2.0).value)
        self.post_time = float(self.declare_parameter('post_time', 1.0).value)

        self.gt = []
        self.amcl = []
        self.collisions = []
        self.cmd_vel = []
        self.feedback = []
        self.result_status = None
        self.error_code = None
        self.error_msg = ''
        self.t_result = None
        self.t_send = None
        self.t_ready = None

        self.create_subscription(
            PoseStamped, '/ground_truth/pose', self.on_gt, 50)
        self.create_subscription(
            PointStamped, '/ground_truth/collision', self.on_collision, 100)
        amcl_qos = QoSProfile(
            depth=5, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, amcl_qos)
        self.create_subscription(
            TwistStamped, '/cmd_vel', self.on_cmd_vel, 50)
        self.nav_client = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses')
        self.lifecycle_clients = [
            self.create_client(Trigger, f'/{name}/is_active')
            for name in LIFECYCLE_MANAGERS]

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_gt(self, msg):
        p = msg.pose.position
        self.gt.append((stamp_to_sec(msg.header.stamp), p.x, p.y,
                        yaw_from_quaternion(msg.pose.orientation)))

    def on_amcl(self, msg):
        p = msg.pose.pose.position
        self.amcl.append((stamp_to_sec(msg.header.stamp), p.x, p.y,
                          yaw_from_quaternion(msg.pose.pose.orientation)))

    def on_collision(self, msg):
        p = msg.point
        self.collisions.append(
            (stamp_to_sec(msg.header.stamp), p.x, p.y, p.z))

    def on_cmd_vel(self, msg):
        self.cmd_vel.append((self.now(), msg.twist.linear.x,
                             msg.twist.angular.z))

    def on_feedback(self, message):
        fb = message.feedback
        self.feedback.append((
            self.now(), fb.number_of_poses_remaining, fb.distance_remaining,
            stamp_to_sec(fb.navigation_time), fb.number_of_recoveries))

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def lifecycle_active(self):
        for client in self.lifecycle_clients:
            if not client.service_is_ready():
                return False
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic() + 2.0
            while rclpy.ok() and not future.done() \
                    and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            if not future.done() or not future.result().success:
                return False
        return True

    def wait_ready(self):
        deadline = time.monotonic() + self.startup_timeout
        last_report = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            self.spin_for(0.5)
            state = {
                'gt': bool(self.gt),
                'amcl': bool(self.amcl),
                'action': self.nav_client.server_is_ready(),
            }
            if all(state.values()):
                state['lifecycle'] = self.lifecycle_active()
            if all(state.values()):
                return True
            if time.monotonic() - last_report > 10.0:
                last_report = time.monotonic()
                self.get_logger().info(f'waiting for the system: {state}')
        return False

    def make_goal(self):
        goal = NavigateThroughPoses.Goal()
        frame = self.route['frame_id']
        for wp in self.route['waypoints']:
            pose = PoseStamped()
            pose.header.frame_id = frame
            pose.pose.position.x = wp['x']
            pose.pose.position.y = wp['y']
            pose.pose.orientation.z = math.sin(wp['yaw'] / 2.0)
            pose.pose.orientation.w = math.cos(wp['yaw'] / 2.0)
            goal.poses.append(pose)
        return goal

    def wait_future(self, future, wall_timeout):
        deadline = time.monotonic() + wall_timeout
        while rclpy.ok() and not future.done() \
                and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.done()

    def navigate(self):
        limit = self.route['task_time_limit']
        self.t_send = self.now()
        self.get_logger().info(
            f'sending NavigateThroughPoses with '
            f'{len(self.route["waypoints"])} poses at t={self.t_send:.2f}')
        send_future = self.nav_client.send_goal_async(
            self.make_goal(), feedback_callback=self.on_feedback)
        if not self.wait_future(send_future, 30.0) or \
                not send_future.result().accepted:
            self.result_status = 'REJECTED'
            self.get_logger().error('goal rejected')
            return
        goal_handle = send_future.result()
        result_future = goal_handle.get_result_async()
        wall_deadline = time.monotonic() + 3.0 * limit + 120.0
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.now() - self.t_send > limit or \
                    time.monotonic() > wall_deadline:
                self.get_logger().warn('task time limit exceeded, cancel')
                cancel_future = goal_handle.cancel_goal_async()
                self.wait_future(cancel_future, 10.0)
                self.wait_future(result_future, 10.0)
                self.result_status = 'TIMEOUT'
                return
        response = result_future.result()
        self.t_result = self.now()
        self.result_status = STATUS_NAMES.get(
            response.status, f'STATUS_{response.status}')
        self.error_code = int(getattr(response.result, 'error_code', 0))
        self.error_msg = str(getattr(response.result, 'error_msg', ''))
        self.get_logger().info(
            f'result {self.result_status} at t={self.t_result:.2f}, '
            f'task time {self.t_result - self.t_send:.2f} s, '
            f'error_code={self.error_code} {self.error_msg}')

    def run(self):
        if not self.wait_ready():
            self.result_status = 'STARTUP_FAILED'
            self.get_logger().error('system is not ready, giving up')
        else:
            self.t_ready = self.now()
            self.get_logger().info(f'system ready at t={self.t_ready:.2f}')
            target = self.t_ready + self.settle_time
            while rclpy.ok() and self.now() < target:
                rclpy.spin_once(self, timeout_sec=0.05)
            self.navigate()
            target = self.now() + self.post_time
            wall_deadline = time.monotonic() + 10.0 * self.post_time + 5.0
            while rclpy.ok() and self.now() < target \
                    and time.monotonic() < wall_deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
        return self.save()

    def save(self):
        run_dir = os.path.join(self.output_dir, self.run_name)
        os.makedirs(run_dir, exist_ok=True)
        write_csv(os.path.join(run_dir, 'gt.csv'),
                  ['t', 'x', 'y', 'yaw'], self.gt)
        write_csv(os.path.join(run_dir, 'amcl.csv'),
                  ['t', 'x', 'y', 'yaw'], self.amcl)
        write_csv(os.path.join(run_dir, 'collisions.csv'),
                  ['t', 'x', 'y', 'z'], self.collisions)
        write_csv(os.path.join(run_dir, 'cmd_vel.csv'),
                  ['t', 'vx', 'wz'], self.cmd_vel)
        write_csv(os.path.join(run_dir, 'feedback.csv'),
                  ['t', 'poses_remaining', 'distance_remaining',
                   'navigation_time', 'recoveries'], self.feedback)
        meta = {
            'run_name': self.run_name,
            'params': self.params_name,
            'route_file': self.route_file,
            'frame_id': self.route['frame_id'],
            'start': self.route['start'],
            'waypoints': self.route['waypoints'],
            'reach_radius': self.route['reach_radius'],
            'task_time_limit': self.route['task_time_limit'],
            't_ready': self.t_ready,
            't_send': self.t_send,
            't_result': self.t_result,
            'result_status': self.result_status,
            'error_code': self.error_code,
            'error_msg': self.error_msg,
        }
        evaluation = evaluate(meta, self.gt, self.collisions)
        meta['evaluation'] = evaluation
        with open(os.path.join(run_dir, 'run.json'), 'w') as f:
            json.dump(meta, f, indent=2)
        times = ', '.join('-' if t is None else f'{t:.1f}'
                          for t in evaluation['reach_times'])
        self.get_logger().info(
            f'{self.run_name}: {"SUCCESS" if evaluation["success"] else "FAIL"}'
            f' status={self.result_status} reach times [{times}] '
            f'collisions={evaluation["collision_samples"]} -> {run_dir}')
        return evaluation['success']


def main():
    rclpy.init()
    node = NavExperiment()
    success = False
    try:
        success = node.run()
    except KeyboardInterrupt:
        node.save()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()
