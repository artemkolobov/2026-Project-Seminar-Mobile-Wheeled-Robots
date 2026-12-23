#!/usr/bin/env python3
import math
import time

from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

STEPS = [
    ('forward', 0.95),
    ('turn_to', math.pi),
    ('forward', 0.6),
    ('backward', 0.3),
    ('turn_to', math.pi / 2),
    ('forward', 3.0),
]
CONTACT_HOLD = 1.0
STEP_TIMEOUT = 30.0
LINEAR = 0.15
ANGULAR = 0.6


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CollisionTest(Node):

    def __init__(self):
        super().__init__(
            'collision_test',
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose = None
        self.collisions = []
        self.create_subscription(PoseStamped, '/ground_truth/pose',
                                 self.on_pose, 10)
        self.create_subscription(PointStamped, '/ground_truth/collision',
                                 self.on_collision, 100)
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)

    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y,
                     yaw_of(msg.pose.orientation))

    def on_collision(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.collisions.append((t, msg.point.x, msg.point.y, msg.point.z))

    def send(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.publisher.publish(msg)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def run_step(self, kind, amount):
        start = self.pose
        before = len(self.collisions)
        deadline = time.monotonic() + STEP_TIMEOUT
        contact_since = None
        while time.monotonic() < deadline:
            self.spin_for(0.1)
            x, y, yaw = self.pose
            if len(self.collisions) > before and kind != 'backward':
                contact_since = contact_since or time.monotonic()
                if time.monotonic() - contact_since > CONTACT_HOLD:
                    break
            if kind == 'turn_to':
                error = math.atan2(math.sin(amount - yaw),
                                   math.cos(amount - yaw))
                if abs(error) < 0.03:
                    break
                self.send(0.0, math.copysign(min(ANGULAR, 2 * abs(error)),
                                             error))
            else:
                if math.hypot(x - start[0], y - start[1]) >= amount:
                    break
                self.send(LINEAR if kind == 'forward' else -LINEAR, 0.0)
        self.send(0.0, 0.0)
        self.spin_for(1.0)
        x, y, yaw = self.pose
        new = self.collisions[before:]
        print(f'{kind} {amount:.2f}: pose ({x:.2f}, {y:.2f}, {yaw:.2f}), '
              f'collision messages {len(new)}', flush=True)
        if new:
            print(f'  first contact at ({new[0][1]:.3f}, {new[0][2]:.3f}, '
                  f'{new[0][3]:.3f})', flush=True)

    def run(self):
        while rclpy.ok() and self.pose is None:
            self.spin_for(0.2)
        self.spin_for(2.0)
        print(f'start pose {self.pose}, collisions before test '
              f'{len(self.collisions)}', flush=True)
        for kind, amount in STEPS:
            self.run_step(kind, amount)
        print(f'total collision messages {len(self.collisions)}', flush=True)


def main():
    rclpy.init()
    node = CollisionTest()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
