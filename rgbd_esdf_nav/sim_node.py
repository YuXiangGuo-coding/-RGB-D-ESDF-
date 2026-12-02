"""Headless synthetic RGB-D source and differential-drive simulator."""
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import UInt64
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .simulation import Renderer, advance, room


class SyntheticRgbd(Node):
    def __init__(self):
        super().__init__('synthetic_rgbd')
        self.pose = (0., 0., 0.)
        self.renderer = Renderer()
        self.boxes = room(self.declare_parameter('obstacle', True).value)
        self.last_cmd = 0.
        self.last_update = time.monotonic()
        self.v = self.w = 0.
        self.contacts = 0
        self.in_contact = False
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        map_odom = self.transform('map', 'odom')
        camera = self.transform('base_link', 'camera_optical_frame')
        camera.transform.translation.z = self.renderer.camera_height
        q = camera.transform.rotation
        q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
        self.static_tf.sendTransform([map_odom, camera])
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.contact = self.create_publisher(UInt64, '/sim/contact_events', 10)
        self.depth = self.create_publisher(Image, '/rgbd/depth/image', qos_profile_sensor_data)
        self.color = self.create_publisher(Image, '/rgbd/color/image', qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, '/rgbd/camera_info', qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.command, 10)
        self.create_timer(.05, self.motion)
        self.create_timer(.1, self.camera)

    def transform(self, parent, child):
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.rotation.w = 1.
        return msg

    def command(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.v = max(-.5, min(.5, msg.linear.x))
            self.w = max(-1.5, min(1.5, msg.angular.z))
            self.last_cmd = time.monotonic()

    def motion(self):
        now = time.monotonic()
        dt = min(.1, now - self.last_update)
        self.last_update = now
        v, w = (self.v, self.w) if now - self.last_cmd < .5 else (0., 0.)
        self.pose, touching = advance(self.pose, v, w, dt, .22, self.boxes)
        if touching and not self.in_contact:
            self.contacts += 1
        self.in_contact = touching
        x, y, _ = self.pose
        tf = self.publish_pose(self.get_clock().now().to_msg())
        msg = Odometry()
        msg.header, msg.child_frame_id = tf.header, tf.child_frame_id
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation = tf.transform.rotation
        msg.twist.twist.linear.x = 0. if touching else v
        msg.twist.twist.angular.z = w
        self.odom.publish(msg)
        self.contact.publish(UInt64(data=self.contacts))

    def publish_pose(self, stamp):
        x, y, yaw = self.pose
        tf = self.transform('odom', 'base_link')
        tf.header.stamp = stamp
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tf)
        return tf

    def camera(self):
        r = self.renderer
        stamp = self.get_clock().now().to_msg()
        self.publish_pose(stamp)
        depth, color = r.render(self.pose, self.boxes)
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, 'camera_optical_frame'
        info.width, info.height = r.width, r.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.] * 5
        info.k = [r.fx, 0., r.cx, 0., r.fy, r.cy, 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [r.fx, 0., r.cx, 0., 0., r.fy, r.cy, 0., 0., 0., 1., 0.]
        self.info.publish(info)
        for publisher, array, encoding, stride in (
            (self.depth, depth, '32FC1', 4), (self.color, color, 'rgb8', 3)
        ):
            image = Image()
            image.header = info.header
            image.width, image.height = r.width, r.height
            image.encoding, image.step = encoding, r.width * stride
            image.data = array.tobytes()
            publisher.publish(image)


def main():
    rclpy.init()
    node = SyntheticRgbd()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
