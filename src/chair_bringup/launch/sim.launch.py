"""Gazebo 上の椅子を behavior で動かす構成。

  ros2 launch chair_bringup sim.launch.py                        # 人は sim_person（自動で色々な状況を作る）
  ros2 launch chair_bringup sim.launch.py person:=keyboard       # 認識はキーボード（別端末で fake_perception）
  ros2 launch chair_bringup sim.launch.py scenario:=sit_failed   # 認識はシナリオ再生
  ros2 launch chair_bringup sim.launch.py gui:=false seed:=1     # ヘッドレス・乱数固定
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _include(pkg, name, args):
    path = os.path.join(get_package_share_directory(pkg), "launch", name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def _setup(context):
    cfg = context.launch_configurations
    use_sim_person = not cfg["scenario"] and cfg["person"] == "sim"
    actions = [
        _include("chair_gazebo", "gazebo.launch.py", {"gui": cfg["gui"], "world": cfg["world"]}),
        _include("chair_bringup", "fake.launch.py", {
            "scenario": cfg["scenario"], "use_sim_time": "true",
            "autostart": "true" if use_sim_person else "auto",
            "auto_reload_s": cfg["auto_reload_s"] if use_sim_person else "0.0"}),
    ]
    if use_sim_person:
        actions.append(Node(package="chair_fake", executable="sim_person", output="screen",
                            parameters=[{"use_sim_time": True, "seed": int(cfg["seed"])}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("person", default_value="sim", description="sim / keyboard"),
        DeclareLaunchArgument("scenario", default_value=""),
        DeclareLaunchArgument("seed", default_value="-1", description="sim_person の乱数シード（-1 で毎回変える）"),
        DeclareLaunchArgument("auto_reload_s", default_value="8.0",
                              description="sim_person 使用時、射出後に自動で再装填するまでの秒数（0 で無効）"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="arena.sdf"),
        OpaqueFunction(function=_setup),
    ])
