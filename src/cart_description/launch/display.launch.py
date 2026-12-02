import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    package_share = get_package_share_directory('cart_description')
    model_path = os.path.join(package_share, 'urdf', 'cart.urdf.xacro')
    rviz_path = os.path.join(package_share, 'rviz', 'cart.rviz')
    robot_xml = xacro.process_file(model_path).toxml()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(robot_xml, value_type=str)}],
    )
    joint_state_publisher = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen',
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_path],
    )

    return LaunchDescription([robot_state_publisher, joint_state_publisher, rviz])
