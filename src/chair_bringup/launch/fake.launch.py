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
    sim_time = {"use_sim_time": context.launch_configurations["use_sim_time"].lower() == "true"}
    autostart = context.launch_configurations["autostart"].lower()
    autostart = bool(scenario) if autostart == "auto" else autostart == "true"
    params = os.path.join(get_package_share_directory("chair_bringup"), "config", "behavior.yaml")
    nodes = [
        Node(package="chair_behavior", executable="behavior_node", name="behavior",
             parameters=[params, sim_time, {"autostart": autostart}], output="screen"),
        Node(package="chair_fake", executable="mock_hardware", output="screen",
             parameters=[sim_time, {"auto_reload_s": float(context.launch_configurations["auto_reload_s"])}]),
    ]
    if scenario:
        path = scenario if scenario.endswith(".yaml") else os.path.join(
            get_package_share_directory("chair_fake"), "scenarios", scenario + ".yaml")
        nodes.append(Node(package="chair_fake", executable="fake_perception",
                          parameters=[sim_time, {"scenario": path}], output="screen"))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="",
                              description="chair_fake/scenarios の名前か YAML のパス。空ならキーボード操作"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("auto_reload_s", default_value="0.0",
                              description="射出後、この秒数で自動再装填（0 で無効）"),
        DeclareLaunchArgument("autostart", default_value="auto",
                              description="true/false。auto ならシナリオ指定時のみ自動で AUTO 開始"),
        OpaqueFunction(function=_setup),
    ])
