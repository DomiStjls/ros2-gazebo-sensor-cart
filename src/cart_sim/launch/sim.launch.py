"""Запуск мира, модели, моста измерений и контроллеров."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def build_simulation(context):
    """Подготовить запуск сцены, модели, моста и контроллеров."""
    sim_share = get_package_share_directory("cart_sim")
    desc_share = get_package_share_directory("cart_description")
    model_path = os.path.join(sim_share, "worlds", "cart.sdf")
    cart_path = os.path.join(desc_share, "urdf", "cart.urdf.xacro")
    controllers_path = os.path.join(sim_share, "config", "controllers.yaml")
    robot_xml = xacro.process_file(
        cart_path,
        mappings={"simulation": "true", "controllers_file": controllers_path},
    ).toxml()

    gui = LaunchConfiguration("gui").perform(context) == "true"

    process = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", "-v", "3", model_path], output="screen"
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(robot_xml, value_type=str),
                "use_sim_time": True,
            }
        ],
    )

    ros_gz_sim_create = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world",
            "cart_lab",
            "-name",
            "sensor_cart",
            "-topic",
            "robot_description",
        ],
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="cart_ground_truth_bridge",
        parameters=[{"config_file": os.path.join(sim_share, "config", "bridge.yaml")}],
        output="screen",
    )
    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster", "base_controller", "arm_controller",
            "-c", "/controller_manager", "--controller-manager-timeout", "30",
        ],
        output="screen",
    )

    def after_spawn(event, context):
        if event.returncode:
            return [
                EmitEvent(
                    event=Shutdown(reason=f"robot spawn failed: {event.returncode}")
                )
            ]
        return [controllers]

    def after_controllers(event, context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(
                reason=f"controller spawner failed: {event.returncode}"))]
        return []

    actions = [
        RegisterEventHandler(OnProcessExit(
            target_action=ros_gz_sim_create, on_exit=after_spawn)),
        RegisterEventHandler(OnProcessExit(
            target_action=controllers, on_exit=after_controllers)),
        RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason="Gazebo server exited"))])),
        process, robot_state_publisher, bridge, ros_gz_sim_create,
    ]
    if gui:
        actions.append(ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="false"),
            OpaqueFunction(function=build_simulation),
        ]
    )
