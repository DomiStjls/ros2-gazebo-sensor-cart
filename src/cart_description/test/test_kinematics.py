"""Regression: положение sensor_link относительно world в двух позах."""

import json
import math
import os
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
import xacro


class CartKinematicsTest(unittest.TestCase):
    def test_sensor_endpoint_in_two_poses(self):
        rclpy.init()
        node = rclpy.create_node('cart_kinematics_test')
        publisher = node.create_publisher(JointState, '/joint_states', 10)
        buffer = Buffer()
        self.listener = TransformListener(buffer, node)
        message = JointState()
        package_share = get_package_share_directory('cart_description')
        model_path = os.path.join(package_share, 'urdf', 'cart.urdf.xacro')
        robot_xml = xacro.process_file(model_path).toxml()
        process = subprocess.Popen(
            [
                'ros2',
                'run',
                'robot_state_publisher',
                'robot_state_publisher',
                '--ros-args',
                '-p',
                f'robot_description:={json.dumps(robot_xml, ensure_ascii=False)}',
            ]
        )

        message.name = [
            'base_slide_joint',
            'base_lwheel_joint',
            'base_rwheel_joint',
            'arm_joint',
        ]
        try:
            message.position = [0.0, 0.0, 0.0, 0.0]
            end = time.monotonic() + 12.0

            while time.monotonic() < end:
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=0.05)
                if buffer.can_transform('world', 'sensor_link', Time()):
                    break
            transform = buffer.lookup_transform(
                'world', 'sensor_link', Time()
            ).transform.translation

            self.assertAlmostEqual(transform.x, 0.4, delta=0.001)
            self.assertAlmostEqual(transform.y, 0.0, delta=0.001)
            self.assertAlmostEqual(transform.z, 0.175, delta=0.001)

            message.position = [0.503, 0.0, 0.0, -math.pi / 2]
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=0.05)

            transform = buffer.lookup_transform(
                'world', 'sensor_link', Time()
            ).transform.translation

            self.assertAlmostEqual(transform.x, 0.503, delta=0.001)
            self.assertAlmostEqual(transform.y, 0.0, delta=0.001)
            self.assertAlmostEqual(transform.z, 0.575, delta=0.001)

        finally:
            process.terminate()
            process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
