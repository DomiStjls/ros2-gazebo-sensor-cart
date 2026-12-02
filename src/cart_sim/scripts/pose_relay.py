#!/usr/bin/env python3
"""Пересылка поз для эксперимента с потерей данных."""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


class PoseRelay(Node):
    def __init__(self):
        super().__init__('mission_pose_relay')
        self.blocked = False
        self.publisher = self.create_publisher(
            TFMessage, '/cart/fault/mission_poses', qos_profile_sensor_data)
        self.create_subscription(
            TFMessage, '/cart/ground_truth/poses', self.on_pose, qos_profile_sensor_data)
        self.create_service(SetBool, '/cart/fault/drop_poses', self.set_blocked)

    def on_pose(self, msg):

        if not self.blocked:
            self.publisher.publish(msg)

    def set_blocked(self, request, response):


        self.blocked = request.data
        response.success = True
        response.message = f"пересылка: {not self.blocked}"
        return response


def main():
    rclpy.init()
    node = PoseRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
