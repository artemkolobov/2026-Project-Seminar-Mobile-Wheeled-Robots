import math

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class LapMonitor(Node):

    def __init__(self):
        super().__init__('lap_monitor')
        self.laps = int(self.declare_parameter('laps', 4).value)
        self.tail_time = float(self.declare_parameter('tail_time', 8.0).value)
        self.max_time = float(self.declare_parameter('max_time', 600.0).value)
        self.gt_frame = self.declare_parameter(
            'gt_frame', 'base_link_gt').value
        self.start = None
        self.last_yaw = None
        self.turned = 0.0
        self.completed = 0
        self.finish_time = None
        self.done = False
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)

    def on_tf(self, msg):
        for tr in msg.transforms:
            if tr.child_frame_id == self.gt_frame:
                self.update(tr)

    def update(self, tr):
        t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        p = tr.transform.translation
        yaw = yaw_from_quaternion(tr.transform.rotation)
        if self.start is None:
            self.start = (t, p.x, p.y, yaw)
            self.last_yaw = yaw
            self.get_logger().info(
                f'start pose x={p.x:.3f} y={p.y:.3f} yaw={yaw:.3f} t={t:.2f}')
            return
        d = math.atan2(math.sin(yaw - self.last_yaw),
                       math.cos(yaw - self.last_yaw))
        self.last_yaw = yaw
        self.turned += d
        laps_now = int(abs(self.turned) // (2.0 * math.pi))
        if laps_now > self.completed:
            self.completed = laps_now
            dist = math.hypot(p.x - self.start[1], p.y - self.start[2])
            self.get_logger().info(
                f'LAP {self.completed}/{self.laps} t={t:.2f} s, '
                f'distance to start {dist:.3f} m')
            if self.completed >= self.laps and self.finish_time is None:
                self.finish_time = t + self.tail_time
        timeout = t - self.start[0] > self.max_time
        if (self.finish_time is not None and t >= self.finish_time) \
                or timeout:
            if timeout:
                self.get_logger().warn('max_time reached, stopping')
            self.get_logger().info(
                f'EXPERIMENT FINISHED: {self.completed} laps, t={t:.2f} s')
            self.done = True


def main():
    rclpy.init()
    node = LapMonitor()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
