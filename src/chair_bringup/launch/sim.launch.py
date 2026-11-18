"""Gazebo 上の椅子を behavior で動かす構成。

  ros2 launch chair_bringup sim.launch.py                        # 人は sim_person（自動で色々な状況を作る）
  ros2 launch chair_bringup sim.launch.py perception:=synthetic  # 認識を疑似関節＋chair_perception の判定に替える
  ros2 launch chair_bringup sim.launch.py perception:=synthetic detector:=rtmo_s camera_z:=1.1 camera_pitch:=30 camera_hfov:=68
  ros2 launch chair_bringup sim.launch.py perception:=camera view:=true
                                                                 # 人のメッシュ（arena_human.sdf）を sim のカメラで撮り，本物の姿勢推定にかける
                                                                 # カメラ位置と姿勢推定モデルの弱点を入れて試す
  ros2 launch chair_bringup sim.launch.py ... eval_out:=r.json eval_duration:=600  # 評価して終了（tools/sim_eval.py が使う）
  ros2 launch chair_bringup sim.launch.py person:=keyboard       # 認識はキーボード（別端末で fake_perception）
  ros2 launch chair_bringup sim.launch.py scenario:=sit_failed   # 認識はシナリオ再生
  ros2 launch chair_bringup sim.launch.py gui:=false seed:=1     # ヘッドレス・乱数固定
  ros2 launch chair_bringup sim.launch.py behavior:="return_home:false"  # behavior.yaml を上書き

Fast DDS の共有メモリを 16 MB にする設定（config/fastdds_shm.xml）を渡す（dds_profile:=none で既定）．
理由は docs/dds_image_transport.md．
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, UnsetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _include(pkg, name, args):
    path = os.path.join(get_package_share_directory(pkg), "launch", name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def _dds_profile(value):
    """Fast DDS の設定ファイルを，この launch で起動するプロセスに渡す（docs/dds_image_transport.md）．
    bundled: chair_bringup/config/fastdds_shm.xml（共有メモリ 16 MB．画像が 30 fps で届くように）
             ただし自分で FASTRTPS_DEFAULT_PROFILES_FILE を指定していればそれを使う
    none:    Fast DDS の既定（比べるとき用）
    それ以外: XML のパス"""
    if value == "none":
        return [UnsetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE")]
    if value == "bundled":
        if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE"):
            return []
        value = os.path.join(get_package_share_directory("chair_bringup"), "config", "fastdds_shm.xml")
    return [SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", os.path.expanduser(value))]


def _setup(context):
    cfg = context.launch_configurations
    use_sim_person = not cfg["scenario"] and cfg["person"] == "sim"
    camera = cfg["perception"] == "camera"
    if camera and cfg["world"] == "arena.sdf":
        cfg["world"] = "arena_human.sdf"  # 人が円柱のままでは姿勢推定にかからない
    actions = _dds_profile(cfg["dds_profile"]) + [
        _include("chair_gazebo", "gazebo.launch.py", {"gui": cfg["gui"], "world": cfg["world"]}),
        _include("chair_bringup", "fake.launch.py", {
            "scenario": cfg["scenario"], "use_sim_time": "true",
            "autostart": "true" if use_sim_person else "auto",
            "auto_reload_s": cfg["auto_reload_s"] if use_sim_person else "0.0", "behavior": cfg["behavior"]}),
    ]
    if use_sim_person:
        synthetic = cfg["perception"] == "synthetic"
        # 認識を通すときは，sim_person の真値の PersonState を比較用に別のトピックへ逃がす
        remap = [("perception/person_state", "sim/person_state_truth")] if synthetic or camera else []
        actions.append(Node(package="chair_fake", executable="sim_person", output="screen", remappings=remap,
                            parameters=[{"use_sim_time": True, "seed": int(cfg["seed"])}]))
        if synthetic:
            params = os.path.join(get_package_share_directory("chair_perception"), "config", "perception.yaml")
            overrides = {"use_sim_time": True, "seed": int(cfg["seed"]), "detector_profile": cfg["detector"],
                         "publish_debug_image": cfg["view"].lower() == "true"}
            for arg, name in (("camera_x", "camera_x"), ("camera_z", "camera_z"), ("camera_pitch", "camera_pitch_deg"),
                              ("camera_hfov", "camera_hfov_deg")):
                if cfg[arg]:
                    overrides[name] = float(cfg[arg])
            for arg, name in (("camera_width", "image_width"), ("camera_height", "image_height")):
                if cfg[arg]:
                    overrides[name] = int(cfg[arg])
            actions.append(Node(package="chair_perception", executable="synthetic_perception", name="perception",
                                output="screen", parameters=[params, overrides]))
            if cfg["view"].lower() == "true":
                actions.append(Node(package="rqt_image_view", executable="rqt_image_view",
                                    arguments=["/perception/debug_image"], parameters=[{"use_sim_time": True}]))
        if camera:
            # カメラの位置と画角は URDF のもの（camera_x などの引数は効かない）
            actions.append(_include("chair_bringup", "perception.launch.py", {
                "source": "sim", "view": cfg["view"], "dds_profile": cfg["dds_profile"]}))
    if cfg["eval_out"]:
        monitor = Node(package="chair_fake", executable="sim_monitor", output="screen",
                       parameters=[{"use_sim_time": True, "out": cfg["eval_out"], "label": cfg["eval_label"],
                                    "duration_s": float(cfg["eval_duration"])}])
        actions += [monitor, RegisterEventHandler(OnProcessExit(target_action=monitor,
                                                                on_exit=[EmitEvent(event=Shutdown())]))]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("person", default_value="sim", description="sim / keyboard"),
        DeclareLaunchArgument("perception", default_value="truth",
                              description="truth: sim_person の真値 / synthetic: 疑似関節を chair_perception で判定 / "
                                          "camera: 人のメッシュを sim のカメラで撮って本物の姿勢推定にかける（重い）"),
        DeclareLaunchArgument("view", default_value="false", description="synthetic・camera のとき骨格を表示"),
        DeclareLaunchArgument("detector", default_value="ideal",
                              description="synthetic の誤差のまね方: ideal / rtmo_s / rtmo_m / rtmo_l / topdown_m"),
        DeclareLaunchArgument("camera_x", default_value="", description="synthetic のカメラ位置（空なら perception.yaml）"),
        DeclareLaunchArgument("camera_z", default_value=""),
        DeclareLaunchArgument("camera_pitch", default_value="", description="下向きの角度 [deg]"),
        DeclareLaunchArgument("camera_hfov", default_value="", description="水平画角 [deg]"),
        DeclareLaunchArgument("camera_width", default_value="",
                              description="synthetic の画像の幅 [px]（空なら 640）．縦長に付けるなら幅 < 高さにする"),
        DeclareLaunchArgument("camera_height", default_value="", description="synthetic の画像の高さ [px]（空なら 480）"),
        DeclareLaunchArgument("eval_out", default_value="", description="指定すると sim_monitor で評価し，JSON を書いて終了"),
        DeclareLaunchArgument("eval_duration", default_value="600.0", description="評価する長さ（sim 時間 [s]）"),
        DeclareLaunchArgument("eval_label", default_value=""),
        DeclareLaunchArgument("scenario", default_value=""),
        DeclareLaunchArgument("behavior", default_value="",
                              description="behavior のパラメータの上書き．\"名前:値;名前:値\"（例 return_home:false）"),
        DeclareLaunchArgument("seed", default_value="-1", description="sim_person の乱数シード（-1 で毎回変える）"),
        DeclareLaunchArgument("auto_reload_s", default_value="8.0",
                              description="sim_person 使用時、射出後に自動で再装填するまでの秒数（0 で無効）"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="arena.sdf"),
        DeclareLaunchArgument("dds_profile", default_value="bundled",
                              description="bundled: 同梱の fastdds_shm.xml（共有メモリ 16 MB） / none: Fast DDS の既定 / XML のパス"),
        OpaqueFunction(function=_setup),
    ])
