"""カメラ → 認識（姿勢推定 → PersonState）。

  ros2 launch chair_bringup perception.launch.py                         # Webカメラ /dev/video0
  ros2 launch chair_bringup perception.launch.py source:=clip.mp4        # 動画ファイル
  ros2 launch chair_bringup perception.launch.py source:=sim             # sim のカメラ（Gazebo は別に起動）
  ros2 launch chair_bringup perception.launch.py record:=sit_try1        # rosbag に記録（bags/sit_try1）
  ros2 launch chair_bringup perception.launch.py view:=true              # 重ね描きを表示
  ros2 launch chair_bringup perception.launch.py calibration:=src/chair_bringup/config/innomaker_u20cam_640x480.yaml  # 歪み補正（前カメラ Innomaker U20CAM-1080p-S1．ワークスペースの直下から）
  ros2 launch chair_bringup perception.launch.py camera_controls:="auto_exposure=1,exposure_time_absolute=100,gain=30"
                                                                         # 露光を手動 10 ms に（項目は v4l2_controls で見る）
  ros2 launch chair_bringup perception.launch.py width:=1920 height:=1080 rotate:=90
                                                                         # カメラを 90° 回して縦長に付けたとき（画像を時計回りに回す）

画像（約 0.9 MB）を 30 fps で渡すため，Fast DDS の共有メモリを 16 MB にする設定（config/fastdds_shm.xml）を
起動するプロセスに渡す．dds_profile:=none で既定に戻せる．理由は docs/dds_image_transport.md．

記録したデータは perception_replay で判定をやり直せる:
  ros2 run chair_perception perception_replay bags/sit_try1 --params src/chair_perception/config/perception.yaml
"""
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable,
                            UnsetEnvironmentVariable)
from launch_ros.actions import Node

# 自動運転のときも同じ（hw/status・cmd_vel・rosout で，射出の手順・走行の指令・ログも残る）
RECORD_TOPICS = ["/perception/detections", "/perception/person_state", "/front_camera/camera_info",
                 "/front_camera/image_raw/compressed", "/behavior/state", "/hw/status", "/cmd_vel",
                 "/safety/status", "/rosout"]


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


def _perception_prefix(context):
    # WSL の既知の起動通知だけを除く。CUDA 初期化失敗や CPU への切替は表示する。
    if ("microsoft" not in os.uname().release.lower() or os.getenv("CHAIR_ORT_VERBOSE") == "1"
            or context.launch_configurations.get("launch-prefix")):
        return None
    script = r'''exec "$@" 2> >(trap '' INT; exec sed -u '
        /\[W:onnxruntime:/ {
            /DiscoverDevicesForPlatform.*Failed to open file: "\/sys\/class\/drm\/card0\/device\/vendor"/d
            /transformer_memcpy\.cc:.*Memcpy nodes are added to the graph torch_jit for CUDAExecutionProvider/d
            /VerifyEachNodeIsAssignedToAnEp.*Some nodes were not assigned to the preferred execution providers/d
            /VerifyEachNodeIsAssignedToAnEp.*Rerunning with verbose output.*will show node assignments/d
        }
    ' >&2)'''
    return shlex.join(["bash", "-c", script, "perception"])


def _setup(context):
    cfg = context.launch_configurations
    sim = cfg["source"] == "sim"
    sim_time = {"use_sim_time": sim}
    params = os.path.join(get_package_share_directory("chair_perception"), "config", "perception.yaml")
    overrides = {k: cfg[k] for k in ("model", "device") if cfg[k]}
    actions = _dds_profile(cfg["dds_profile"])
    actions += [Node(package="chair_perception", executable="perception_node", name="perception",
                    prefix=_perception_prefix(context), parameters=[params, sim_time, overrides], output="screen")]
    if not sim:
        actions.append(Node(package="chair_perception", executable="camera_node", name="camera",
                            parameters=[{"source": cfg["source"], "camera_hfov_deg": float(cfg["hfov"]),
                                         "width": int(cfg["width"]), "height": int(cfg["height"]),
                                         "rotate": int(cfg["rotate"]),
                                         "calibration_file": cfg["calibration"],
                                         "camera_controls": cfg["camera_controls"]}],
                            output="screen"))
    if cfg["view"].lower() == "true":
        actions.append(Node(package="rqt_image_view", executable="rqt_image_view",
                            arguments=["/perception/debug_image"], parameters=[sim_time]))
    if cfg["record"]:
        topics = RECORD_TOPICS + (["/front_camera/image_raw"] if sim else [])
        out = os.path.join(cfg["bag_dir"], cfg["record"])
        actions.append(ExecuteProcess(cmd=["ros2", "bag", "record", "-o", out] + topics
                                      + (["--use-sim-time"] if sim else []), output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="0",
                              description="front（前カメラを名前で探す） / Webカメラ番号 / デバイス / 動画ファイル / 画像フォルダ / sim"),
        DeclareLaunchArgument("hfov", default_value="68.0",
                              description="カメラの水平画角 [deg]（回す前．calibration が無いときの CameraInfo 用．前カメラの 640x480 は 68°）"),
        DeclareLaunchArgument("width", default_value="640", description="Webカメラから取る画像の幅（回す前）"),
        DeclareLaunchArgument("height", default_value="480", description="Webカメラから取る画像の高さ（回す前）"),
        DeclareLaunchArgument("rotate", default_value="0",
                              description="画像を時計回りに回す角度（0 / 90 / 180 / -90）．カメラを縦長に付けたとき用．"
                                          "人の頭が上に来る向きを選ぶ"),
        DeclareLaunchArgument("calibration", default_value="",
                              description="tools/calibrate_camera.py が出す YAML（空なら hfov から作り、歪みなし）"),
        DeclareLaunchArgument("model", default_value="", description="空なら perception.yaml の値"),
        DeclareLaunchArgument("device", default_value=""),
        DeclareLaunchArgument("view", default_value="false"),
        DeclareLaunchArgument("record", default_value="", description="記録名（空なら記録しない）"),
        DeclareLaunchArgument("bag_dir", default_value="bags"),
        DeclareLaunchArgument("camera_controls", default_value="",
                              description="Webカメラの露光など（例 auto_exposure=1,exposure_time_absolute=100,gain=30）．空なら変えない"),
        DeclareLaunchArgument("dds_profile", default_value="bundled",
                              description="bundled: 同梱の fastdds_shm.xml（共有メモリ 16 MB） / none: Fast DDS の既定 / XML のパス"),
        OpaqueFunction(function=_setup),
    ])
