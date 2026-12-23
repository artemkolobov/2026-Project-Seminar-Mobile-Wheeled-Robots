from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_matrix


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        self.robot = self.supervisor.getFromDef('TURTLEBOT')
        if self.robot is None:
            raise RuntimeError('The scene must contain DEF TURTLEBOT')
        self.contact_height = float(properties.get('contactHeight', 0.01))
        self.frame_id = properties.get('frameId', 'map')
        time_step = int(self.supervisor.getBasicTimeStep())
        self.robot.enableContactPointsTracking(time_step, True)

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('ground_truth')
        self.clock_publisher = self.node.create_publisher(Clock, '/clock', 10)
        self.pose_publisher = self.node.create_publisher(
            PoseStamped, '/ground_truth/pose', 10)
        self.collision_publisher = self.node.create_publisher(
            PointStamped, '/ground_truth/collision', 100)
        self.broadcaster = TransformBroadcaster(self.node)
        self.part_names = {}
        self.in_collision = False
        self.collision_count = 0

    def part_name(self, node_id):
        if node_id not in self.part_names:
            name = str(node_id)
            node = self.supervisor.getFromId(node_id)
            if node is not None:
                name = node.getTypeName()
                field = node.getField('name')
                if field is not None:
                    name = field.getSFString()
            self.part_names[node_id] = name
        return self.part_names[node_id]

    def publish_pose(self, stamp):
        pose = np.array(self.robot.getPose()).reshape(4, 4)
        quaternion = quaternion_from_matrix(pose)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.frame_id
        transform.child_frame_id = 'base_link_gt'
        translation = transform.transform.translation
        translation.x = float(pose[0, 3])
        translation.y = float(pose[1, 3])
        translation.z = float(pose[2, 3])
        rotation = transform.transform.rotation
        rotation.x = float(quaternion[0])
        rotation.y = float(quaternion[1])
        rotation.z = float(quaternion[2])
        rotation.w = float(quaternion[3])
        self.broadcaster.sendTransform(transform)

        message = PoseStamped()
        message.header = transform.header
        message.pose.position.x = translation.x
        message.pose.position.y = translation.y
        message.pose.position.z = translation.z
        message.pose.orientation = rotation
        self.pose_publisher.publish(message)

    def check_collisions(self, stamp):
        contacts = [c for c in self.robot.getContactPoints(True)
                    if c.point[2] > self.contact_height]
        if not contacts:
            self.in_collision = False
            return
        contact = max(contacts, key=lambda c: c.point[2])
        message = PointStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.point.x = float(contact.point[0])
        message.point.y = float(contact.point[1])
        message.point.z = float(contact.point[2])
        self.collision_publisher.publish(message)
        if not self.in_collision:
            self.collision_count += 1
            self.node.get_logger().warn(
                f'COLLISION #{self.collision_count}: '
                f'{self.part_name(contact.node_id)} at '
                f'({message.point.x:.3f}, {message.point.y:.3f}, '
                f'{message.point.z:.3f})')
        self.in_collision = True

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock_publisher.publish(Clock(clock=stamp))
        self.publish_pose(stamp)
        self.check_collisions(stamp)
