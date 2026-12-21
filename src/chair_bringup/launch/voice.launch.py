"""しゃべるところだけを試す（ロボットなし．WSL でも動く）．Ollama と VOICEVOX を先に起動しておく．

  ros2 launch chair_bringup voice.launch.py                  # voice_node と Webカメラ（camera_node）
  ros2 launch chair_bringup voice.launch.py camera:=false    # 画像はほかから（実機の front_camera など）
合図は手で出す（kind: 4 逃げ切った，2 尻もち，3 座られた，1 フェイント，0 時々）．
  ros2 topic pub --once /voice/taunt chair_interfaces/msg/TauntEvent "{kind: 4}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    cfg = context.launch_configurations
    share = get_package_share_directory("chair_bringup")
    actions = [Node(package="chair_voice", executable="voice_node", name="voice",
                    parameters=[cfg["voice_config"] or os.path.join(share, "config", "voice.yaml"),
                                {"once_per_escape": False}], output="screen")]
    if cfg["camera"].lower() == "true":
        actions.append(Node(package="chair_perception", executable="camera_node", name="camera",
                            parameters=[{"source": cfg["source"], "rotate": int(cfg["rotate"])}], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", description="true なら camera_node で Webカメラの画像を出す"),
        DeclareLaunchArgument("source", default_value="0", description="camera_node のカメラ（番号か /dev/video*）"),
        DeclareLaunchArgument("rotate", default_value="0", description="画像を時計回りに回す角度"),
        DeclareLaunchArgument("voice_config", default_value="", description="voice_node の設定（空なら同梱の voice.yaml）"),
        OpaqueFunction(function=_setup),
    ])
