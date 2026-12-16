import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanReverser(Node):

    def __init__(self):
        super().__init__('scan_reverser')
        self.pub = self.create_publisher(
            LaserScan, 'scan_out', qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, 'scan_in', self.on_scan, qos_profile_sensor_data)
        self.logged = False

    def on_scan(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.time_increment, out.scan_time = msg.time_increment, msg.scan_time
        ranges, intensities = list(msg.ranges), list(msg.intensities)
        angle_min, increment = msg.angle_min, msg.angle_increment
        if increment < 0.0:
            angle_min = msg.angle_min + increment * (len(ranges) - 1)
            increment = -increment
            ranges.reverse()
            intensities.reverse()
        if len(ranges) > 1 and \
                increment * (len(ranges) - 1) >= 2.0 * math.pi - 1e-4:
            ranges = ranges[1:]
            intensities = intensities[1:]
            angle_min += increment
        out.angle_min = angle_min
        out.angle_increment = increment
        out.angle_max = angle_min + increment * (len(ranges) - 1)
        out.ranges, out.intensities = ranges, intensities
        if not self.logged:
            self.logged = True
            self.get_logger().info(
                f'input: angle_min={msg.angle_min:.4f} '
                f'angle_max={msg.angle_max:.4f} '
                f'inc={msg.angle_increment:.5f} n={len(msg.ranges)}; output: '
                f'angle_min={out.angle_min:.4f} angle_max={out.angle_max:.4f}'
                f' inc={out.angle_increment:.5f} n={len(out.ranges)}')
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanReverser()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
