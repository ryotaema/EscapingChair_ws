# pose_bench：姿勢推定モデルの比較

COCO val2017 の人物画像を使って、姿勢推定モデルの精度と処理時間を測るツールです。
選んだモデルとその理由は `docs/perception.md` の冒頭にあります．

## 準備

```bash
# COCO val2017（画像は約 1 GB、アノテーションは約 240 MB）
mkdir -p ~/datasets/coco && cd ~/datasets/coco
curl -LO http://images.cocodataset.org/zips/val2017.zip && unzip -q val2017.zip
curl -LO http://images.cocodataset.org/annotations/annotations_trainval2017.zip
unzip -q annotations_trainval2017.zip annotations/person_keypoints_val2017.json

# 計測用の venv（ROS や torch はシステム側のものを使う）
python3 -m venv --system-site-packages ~/venvs/pose_bench
~/venvs/pose_bench/bin/pip install "numpy<2" rtmlib mediapipe pycocotools
# rtmlib は依存として onnxruntime（CPU 版）を入れるので、GPU 版に入れ替える
~/venvs/pose_bench/bin/pip uninstall -y onnxruntime onnxruntime-gpu
~/venvs/pose_bench/bin/pip install onnxruntime-gpu
```

YOLO 系の計測には ultralytics（AGPL-3.0、比較のためだけに使う）と torch が必要です。

## 実行

```bash
COCO_DIR=~/datasets/coco PY=~/venvs/pose_bench/bin/python ./run_all.sh
```

- 1 つのモデルだけ測る場合：`python bench.py rtmo_s --device cuda --n 200`
- 集計：`python evaluate.py results/*.json`
- 近距離（腰から下だけ）の検出率：`python crop_test.py rtmo_s rtmo_l yolox_m+rtmpose_m --top-margin 0.2`

モデルの重み（rtmlib のものは `~/.cache/rtmlib`）は初回の実行時にダウンロードされます。
