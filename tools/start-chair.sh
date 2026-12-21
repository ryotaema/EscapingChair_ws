#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
# ROS は全部この PC の中で動くので，LAN に出さない（ミラーモードの WSL は LAN に直接つながり，
# .bashrc の ROS_DOMAIN_ID もここでは読まれないので，椅子のノート PC などの ROS と混ざるおそれがある）
export ROS_LOCALHOST_ONLY=1
export CHAIR_WINDOWS_AUDIO=${CHAIR_WINDOWS_AUDIO:-0}   # 音は WSL の paplay（1 なら Windows 側の powershell.exe）
if [[ $1 == test-joy ]]; then
    bash tools/chair-f310.sh
    source /opt/ros/humble/setup.bash
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=97
    echo "Move a stick to see input. Ctrl+C to exit."
    /opt/ros/humble/lib/joy/game_controller_node --ros-args -r /joy:=/chair_pad_test &
    pid=$!
    trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
    ros2 topic echo /chair_pad_test sensor_msgs/msg/Joy
    exit 0
fi
if [[ -d .venv/chair-perception ]]; then
    export PYTHONPATH="$PWD/.venv/chair-perception:$PYTHONPATH"
fi
# GPU 版を優先する．CPU 版と共有する numpy・rtmlib は従来の環境から読む．
gpu_dir="$HOME/.local/share/escaping-chair/gpu-1.23.2"
if [[ ${CHAIR_GPU:-1} != 0 && -e /usr/lib/wsl/lib/libcuda.so.1 &&
      -f "$gpu_dir/onnxruntime/capi/libonnxruntime_providers_cuda.so" ]]; then
    export PYTHONPATH="$gpu_dir:$PYTHONPATH"
fi
if [[ $1 != verify ]]; then
    source /opt/ros/humble/setup.bash
    source install/local_setup.bash
fi
if [[ $1 == test-voice ]]; then
    exec python3 tools/voice-preflight.py --test-voice
fi
if [[ $1 == preflight ]]; then
    ros2 pkg prefix chair_bringup
    python3 -c 'import cv2, onnxruntime, chair_interfaces.msg; from rtmlib import RTMO'
    if [[ $2 == true ]]; then
        ros2 pkg prefix joy
        command -v xboxdrv setfacl wsl.exe
    fi
    if [[ $3 == true ]]; then
        python3 tools/voice-preflight.py
    fi
    echo 'WSL preflight OK'
    exit 0
fi

shopt -s nullglob
for attempt in {1..20}; do
    cameras=(/dev/v4l/by-id/*Innomaker-U20CAM*-video-index0)
    if [[ -r /dev/chair_mcu && -w /dev/chair_mcu && ${#cameras[@]} == 1 && -r ${cameras[0]} && -w ${cameras[0]} ]]; then
        break
    fi
    sleep 0.5
done
fail() { echo "$1" >&2; exit 1; }
[[ -r /dev/chair_mcu && -w /dev/chair_mcu ]] || fail 'Check /dev/chair_mcu and dialout permissions'
[[ ${#cameras[@]} == 1 && -r ${cameras[0]} && -w ${cameras[0]} ]] || fail 'Check /dev/v4l/by-id, uvcvideo and video permissions'
if [[ $2 == true ]]; then
    bash tools/chair-f310.sh
fi
echo "Device paths OK: /dev/chair_mcu ${cameras[0]}"
[[ $1 == launch ]] || exit 0
exec ros2 launch chair_bringup robot.launch.py port:=/dev/chair_mcu autostart:=false joy:="$2" voice:="${3:-false}"
