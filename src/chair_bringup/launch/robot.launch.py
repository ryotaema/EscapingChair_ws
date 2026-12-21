"""実機：behavior ＋ hw_bridge（Pico）＋ 認識．

  ros2 launch chair_bringup robot.launch.py                              # 前カメラで認識（歪み補正あり）
  ros2 launch chair_bringup robot.launch.py perception:=fake             # 認識はキーボード（別端末で fake_perception）
  ros2 launch chair_bringup robot.launch.py perception:=fake scenario:=sit_failed autostart:=true
                                                                         # 決めた筋書きで一連の動作を試す（車輪を浮かせて）
  ros2 launch chair_bringup robot.launch.py port:=/dev/pts/5 perception:=fake scenario:=sit_failed autostart:=true
                                                                         # 偽の Pico（firmware/chair_fw/host/fake_pico.py）で
  ros2 launch chair_bringup robot.launch.py joy:=true                     # コントローラで手動操作（config/joy.yaml）
  ros2 launch chair_bringup robot.launch.py voice:=true                   # しゃべる（config/voice.yaml．Ollama と VOICEVOX を先に起動）
起動直後は MANUAL（動かない）．AUTO にするには ros2 service call /behavior/auto std_srvs/srv/Trigger
カメラの引数（source，width，calibration など）は perception.launch.py にそのまま渡す．
既定は前カメラ（source:=front）と同梱のキャリブレーション，縦長（rotate:=-90）．補正しないときは calibration:=none．
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PERCEPTION_ARGS = ["source", "hfov", "width", "height", "rotate", "calibration", "model", "device", "view",
                   "record", "bag_dir", "camera_controls"]


def _parse_overrides(text):
    import yaml
    out = {}
    for item in filter(None, (s.strip() for s in text.split(";"))):
        key, _, value = item.partition(":")
        out[key.strip()] = yaml.safe_load(value.strip())
    return out


def _hw_value(path, key, default):
    import yaml
    with open(path) as f:
        doc = yaml.safe_load(f) or {}
    for node in doc.values():
        return (node or {}).get("ros__parameters", {}).get(key, default)
    return default


def _setup(context):
    cfg = context.launch_configurations
    share = get_package_share_directory("chair_bringup")
    hw_yaml = cfg["hardware"] or os.path.join(share, "config", "hardware.yaml")
    hw_params = [hw_yaml]
    if cfg["port"]:
        hw_params.append({"port": cfg["port"]})
    # 座布団の枚数は hw_bridge（押し上げる高さ）と behavior（残りがなければ逃げない）の両方に同じ値を渡す
    cushions = int(cfg["cushions"]) if cfg["cushions"] else _hw_value(hw_yaml, "cushions_per_load", 1)
    hw_params.append({"cushions_per_load": cushions})
    # GUI で押し上げてから起動したとき，その状態を引き継ぐ（"残りの枚数,シリンダの位置 ms,押し上げ済み 0/1"）
    start = [int(v) for v in cfg["cushion_state"].split(",")] if cfg["cushion_state"] else []
    if len(start) == 3:
        hw_params.append({"start_cushions": start[0], "start_cyl_pos_ms": start[1], "start_armed": bool(start[2])})
    left = start[0] if len(start) == 3 else -1
    actions = [
        Node(package="chair_behavior", executable="behavior_node", name="behavior",
             parameters=[os.path.join(share, "config", "behavior.yaml"),
                         {"autostart": cfg["autostart"].lower() == "true", "cushions_per_load": cushions,
                          "cushions_at_start": left},
                         _parse_overrides(cfg["behavior"])],
             output="screen"),
        Node(package="chair_hw", executable="hw_bridge", name="hw_bridge", parameters=hw_params, output="screen"),
    ]
    if cfg["joy"].lower() == "true":
        joy_params = cfg["joy_config"] or os.path.join(share, "config", "joy.yaml")
        actions += [
            Node(package="joy", executable="game_controller_node", name="game_controller_node", parameters=[joy_params],
                 output="screen"),
            Node(package="chair_hw", executable="joy_teleop", name="joy_teleop", parameters=[joy_params], output="screen"),
        ]
    if cfg["voice"].lower() == "true":
        actions.append(Node(package="chair_voice", executable="voice_node", name="voice",
                            parameters=[cfg["voice_config"] or os.path.join(share, "config", "voice.yaml"),
                                        {"announce_startup": True}],
                            output="screen"))
    mode = cfg["perception"]
    if mode == "camera":
        args = {k: cfg[k] for k in PERCEPTION_ARGS if cfg.get(k)}
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "perception.launch.py")),
            launch_arguments=args.items()))
    elif mode == "fake" and cfg["scenario"]:
        scenario = cfg["scenario"]
        path = scenario if scenario.endswith(".yaml") else os.path.join(
            get_package_share_directory("chair_fake"), "scenarios", scenario + ".yaml")
        actions.append(Node(package="chair_fake", executable="fake_perception",
                            parameters=[{"scenario": path}], output="screen"))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument("perception", default_value="camera",
                              description="camera: カメラで認識 / fake: 疑似（scenario か，別端末の fake_perception） / none"),
        DeclareLaunchArgument("scenario", default_value="", description="perception:=fake のときの筋書き"),
        DeclareLaunchArgument("port", default_value="", description="Pico のポート（空なら hardware.yaml の値か自動）"),
        DeclareLaunchArgument("hardware", default_value="", description="hw_bridge のパラメータ（空なら同梱の hardware.yaml）"),
        DeclareLaunchArgument("cushions", default_value="", description="座布団を入れるときの枚数（空なら hardware.yaml の cushions_per_load）"),
        DeclareLaunchArgument("cushion_state", default_value="",
                              description="GUI から引き継ぐ座布団の状態 \"残り,シリンダの位置 ms,押し上げ済み 0/1\"（空なら分からない）"),
        DeclareLaunchArgument("autostart", default_value="false", description="true なら起動してすぐ AUTO"),
        DeclareLaunchArgument("joy", default_value="false", description="true ならコントローラで手動操作（game_controller_node ＋ joy_teleop）"),
        DeclareLaunchArgument("joy_config", default_value="", description="コントローラの割り当て（空なら同梱の joy.yaml）"),
        DeclareLaunchArgument("voice", default_value="false", description="true ならしゃべる（voice_node．Ollama と VOICEVOX が要る）"),
        DeclareLaunchArgument("voice_config", default_value="", description="voice_node の設定（空なら同梱の voice.yaml）"),
        DeclareLaunchArgument("behavior", default_value="", description="behavior のパラメータの上書き．\"名前:値;名前:値\""),
    ]
    calib = os.path.join(get_package_share_directory("chair_bringup"), "config", "innomaker_u20cam_640x480.yaml")
    defaults = {"source": "front", "calibration": calib, "hfov": "68.0", "width": "640", "height": "480", "rotate": "-90", "view": "false", "bag_dir": "bags"}  # 前カメラはジグで縦長に付ける（反時計回りに 90° 回すと頭が上）
    for k in PERCEPTION_ARGS:
        args.append(DeclareLaunchArgument(k, default_value=defaults.get(k, ""), description="perception.launch.py に渡す"))
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])
