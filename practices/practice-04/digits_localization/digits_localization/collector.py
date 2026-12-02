import csv
import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from digits_localization.analysis import (
    angle_diff, find_convergence, plot_run)


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LocalizationCollector(Node):
    def __init__(self):
        super().__init__('localization_collector')
        self.declare_parameter('duration', 150.0)
        self.declare_parameter('position_threshold', 0.15)
        self.declare_parameter('yaw_threshold', 0.1)
        self.declare_parameter('confirm_time', 20.0)
        self.declare_parameter('sample_rate', 10.0)
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('experiment_name', 'experiment')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('description', '')
        self.declare_parameter('min_particles', 0)
        self.declare_parameter('max_particles', 0)
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('gt_frame', 'base_link_gt')

        p = self.get_parameter
        self.duration = p('duration').value
        self.pos_threshold = p('position_threshold').value
        self.yaw_threshold = p('yaw_threshold').value
        self.confirm_time = p('confirm_time').value
        self.output_dir = os.path.expanduser(p('output_dir').value)
        self.name = p('experiment_name').value
        self.map_yaml = p('map_yaml').value
        self.description = p('description').value
        self.global_frame = p('global_frame').value
        self.base_frame = p('base_frame').value
        self.gt_frame = p('gt_frame').value

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self.on_amcl_pose, qos)

        self.t0 = None
        self.samples = []
        self.finished = False
        self.last_stamp = None
        self.create_timer(1.0 / p('sample_rate').value, self.on_timer)
        self.create_timer(5.0, self.report_progress)
        self.get_logger().info(
            f'[{self.name}] waiting for the first AMCL estimate, '
            f'experiment lasts {self.duration:.0f} s of simulation time')

    def on_amcl_pose(self, msg):
        if self.t0 is None:
            self.t0 = Time.from_msg(msg.header.stamp)
            self.get_logger().info(
                f'[{self.name}] AMCL initialized, t0 = '
                f'{self.t0.nanoseconds * 1e-9:.2f} s (simulation time)')

    def lookup_pair(self):
        est = self.tf_buffer.lookup_transform(
            self.global_frame, self.base_frame, Time())
        stamp = Time.from_msg(est.header.stamp)
        gt = self.tf_buffer.lookup_transform(
            self.global_frame, self.gt_frame, stamp)
        return stamp, est, gt

    def on_timer(self):
        if self.finished or self.t0 is None:
            return
        try:
            stamp, est, gt = self.lookup_pair()
        except TransformException:
            return
        if stamp < self.t0 or stamp == self.last_stamp:
            return
        self.last_stamp = stamp

        t = (stamp - self.t0).nanoseconds * 1e-9
        ex = est.transform.translation.x
        ey = est.transform.translation.y
        eyaw = yaw_from_quaternion(est.transform.rotation)
        gx = gt.transform.translation.x
        gy = gt.transform.translation.y
        gyaw = yaw_from_quaternion(gt.transform.rotation)
        e_pos = math.hypot(ex - gx, ey - gy)
        e_yaw = angle_diff(eyaw, gyaw)
        self.samples.append((t, ex, ey, eyaw, gx, gy, gyaw, e_pos, e_yaw))

        if t >= self.duration:
            self.finish()

    def report_progress(self):
        if self.finished or not self.samples:
            return
        s = self.samples[-1]
        self.get_logger().info(
            f'[{self.name}] t = {s[0]:6.1f} / {self.duration:.0f} s, '
            f'position error = {s[7]:.3f} m, yaw error = {s[8]:.3f} rad')

    def finish(self):
        self.finished = True
        errors = [(s[0], s[7], s[8]) for s in self.samples]
        t_conv, t_confirm = find_convergence(
            errors, self.pos_threshold, self.yaw_threshold,
            self.confirm_time)
        os.makedirs(self.output_dir, exist_ok=True)
        base = os.path.join(self.output_dir, self.name)

        with open(base + '.csv', 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['t', 'amcl_x', 'amcl_y', 'amcl_yaw',
                             'gt_x', 'gt_y', 'gt_yaw',
                             'position_error', 'yaw_error'])
            writer.writerows(self.samples)

        after = [e for e in errors if t_conv is not None and e[0] >= t_conv]
        summary = {
            'experiment': self.name,
            'description': self.description,
            'duration': self.duration,
            'position_threshold': self.pos_threshold,
            'yaw_threshold': self.yaw_threshold,
            'confirm_time': self.confirm_time,
            't0_sim_time': self.t0.nanoseconds * 1e-9,
            'samples': len(self.samples),
            'converged': t_conv is not None,
            'convergence_time': t_conv,
            'confirmed_at': t_confirm,
            'final_position_error': errors[-1][1],
            'final_yaw_error': errors[-1][2],
            'mean_position_error_after_convergence':
                sum(e[1] for e in after) / len(after) if after else None,
            'mean_yaw_error_after_convergence':
                sum(e[2] for e in after) / len(after) if after else None,
        }
        summary['min_particles'] = self.get_parameter('min_particles').value
        summary['max_particles'] = self.get_parameter('max_particles').value
        with open(base + '.json', 'w') as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)

        plot_run(base + '.png', self.samples, self.name, self.description,
                 self.pos_threshold, self.yaw_threshold, self.confirm_time,
                 t_conv, t_confirm, self.map_yaml)

        if t_conv is None:
            self.get_logger().warn(
                f'[{self.name}] convergence was NOT reached within '
                f'{self.duration:.0f} s (thresholds {self.pos_threshold} m, '
                f'{self.yaw_threshold} rad, confirm {self.confirm_time} s)')
        else:
            self.get_logger().info(
                f'[{self.name}] CONVERGENCE TIME = {t_conv:.2f} s '
                f'(confirmed at {t_confirm:.2f} s)')
        self.get_logger().info(f'[{self.name}] results saved to {base}.*')


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationCollector()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
