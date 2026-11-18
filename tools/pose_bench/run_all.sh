#!/bin/bash
# 姿勢推定モデルを順に計測する。
#   GPU: 人物の写った COCO val2017 全画像（2,346 枚）で精度と処理時間
#   CPU: 処理時間を見るため 200 枚
# usage: COCO_DIR=~/datasets/coco PY=path/to/venv/bin/python ./run_all.sh
cd "$(dirname "$0")"
PY=${PY:-python3}
# onnxruntime-gpu が pip の CUDA / cuDNN（torch と一緒に入るもの）を見つけられるようにする
NV=$($PY -c "import nvidia,os;print(os.path.dirname(nvidia.__path__[0]))" 2>/dev/null)/nvidia
export LD_LIBRARY_PATH=$(ls -d $NV/*/lib 2>/dev/null | tr '\n' ':')$LD_LIBRARY_PATH
export PYTHONWARNINGS=ignore

for v in lite full heavy; do
  [ -f pose_landmarker_$v.task ] || curl -sSLo pose_landmarker_$v.task \
    https://storage.googleapis.com/mediapipe-models/pose_landmarker/pose_landmarker_$v/float16/latest/pose_landmarker_$v.task
done

for m in yolo11n-pose yolo11s-pose yolo11m-pose yolo26n-pose yolo26s-pose \
         rtmo_s rtmo_m rtmo_l yolox_tiny+rtmpose_t yolox_tiny+rtmpose_s yolox_m+rtmpose_m; do
  $PY bench.py $m --device cuda 2>&1 | grep -E "imgs|Error"
done
for m in mediapipe_lite mediapipe_full mediapipe_heavy; do
  $PY bench.py $m --device cpu 2>&1 | grep -E "imgs|Error[^:]*:" | head -2
done
for m in yolo11n-pose yolo26n-pose rtmo_s yolox_tiny+rtmpose_t yolox_tiny+rtmpose_s; do
  $PY bench.py $m --device cpu --n 200 --out results_cpu 2>&1 | grep -E "imgs|Error"
done
$PY evaluate.py results/*.json results_cpu/*.json
