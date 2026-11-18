"""Gazebo（Fortress）を起動して椅子をスポーンし、ROS とブリッジする。

  ros2 launch chair_gazebo gazebo.launch.py            # GUI あり
  ros2 launch chair_gazebo gazebo.launch.py gui:=false # サーバのみ（ヘッドレス）
"""
import os

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _setup(context):
    gazebo_share = get_package_share_directory("chair_gazebo")
    world = context.launch_configurations["world"]
    if not os.path.isabs(world):
        world = os.path.join(gazebo_share, "worlds", world)
    gui = context.launch_configurations["gui"].lower() == "true"
    robot_description = xacro.process_file(os.path.join(
        get_package_share_directory("chair_description"), "urdf", "chair.urdf.xacro")).toxml()

    # 人のメッシュを動かすプラグイン（arena_human.sdf）を Gazebo が見つけられるように
    plugin_dirs = [os.path.join(get_package_prefix("chair_gazebo"), "lib"),
                   os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "")]
    return [
        SetEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", os.pathsep.join(d for d in plugin_dirs if d)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": f"-r {'' if gui else '-s '}{world}"}.items(),
        ),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "escaping_chair", "-z", "0.01"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": os.path.join(gazebo_share, "config", "bridge.yaml"),
                          "use_sim_time": True}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="arena.sdf"),
        DeclareLaunchArgument("gui", default_value="true"),
        OpaqueFunction(function=_setup),
    ])
