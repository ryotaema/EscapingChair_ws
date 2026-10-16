"""ハード・カメラなしで behavior を動かす構成。

  ros2 launch chair_bringup fake.launch.py                      # 認識はキーボードで（別端末で fake_perception）
  ros2 launch chair_bringup fake.launch.py scenario:=sit_failed # シナリオ再生（自動で AUTO 開始）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    scenario = context.launch_configurations["scenario"]
    params = os.path.join(get_package_share_directory("chair_bringup"), "config", "behavior.yaml")
    nodes = [
        Node(package="chair_behavior", executable="behavior_node", name="behavior",
             parameters=[params, {"autostart": bool(scenario)}], output="screen"),
        Node(package="chair_fake", executable="mock_hardware", output="screen"),
    ]
    if scenario:
        path = scenario if scenario.endswith(".yaml") else os.path.join(
            get_package_share_directory("chair_fake"), "scenarios", scenario + ".yaml")
        nodes.append(Node(package="chair_fake", executable="fake_perception",
                          parameters=[{"scenario": path}], output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="",
                              description="chair_fake/scenarios の名前か YAML のパス。空ならキーボード操作"),
        OpaqueFunction(function=_setup),
    ])
