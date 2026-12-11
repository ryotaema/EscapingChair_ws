#!/usr/bin/env python3
"""chair_gui.py の「カメラ」タブの裏方．perception.launch.py（カメラと認識だけ．走らない）を起動し，
対象の人の距離・腰の高さと，座る兆候の 3 つの条件のどれが満たされているかを GUI に送る．

GUI が install/setup.bash を読んだ bash から起動する（手で起動するものではない）．
  標準入力: 1 行 1 命令．ping / reset（最長の連続をやり直す） / stop
  標準出力: 1 行 1 つの JSON．{"k": "log" | "det" | "cfg" | "img", ...}（img は重ね描きの JPEG を base64 で）
止め方は auto_run.py と同じ（stop，標準入力が閉じた，ping が来ない，このプロセスが死んだ）．
"""
import argparse
import collections
import dataclasses
import math
import os
import signal
import threading
import time

import auto_run as ar
from auto_run import emit, in_q, log, quit_reason

PING_TIMEOUT_S = 2.0
IMG_BOX = (480, 420)  # GUI に送る映像の大きさの上限（幅，高さ．縦長でも横長でも収まるように縮める）
IMG_HZ = 10.0        # GUI に送る映像の頻度の上限


def _params():
    """perception.yaml（install にあるもの）と behavior.yaml から，判定に使う値を読む"""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from chair_perception.core.params import PerceptionParams

    p = PerceptionParams()
    path = os.path.join(get_package_share_directory('chair_perception'), 'config', 'perception.yaml')
    with open(path) as f:
        ros = (yaml.safe_load(f) or {}).get('perception', {}).get('ros__parameters', {})
    names = {f.name for f in dataclasses.fields(p)}
    p = dataclasses.replace(p, **{k: v for k, v in ros.items() if k in names})
    frames = 5
    try:
        path = os.path.join(get_package_share_directory('chair_bringup'), 'config', 'behavior.yaml')
        with open(path) as f:
            frames = int(yaml.safe_load(f)['behavior']['ros__parameters'].get('sit_sign_on_frames', frames))
    except (OSError, KeyError, TypeError, ValueError):
        pass
    return p, frames, ros


class Judge:
    """座る兆候の条件を，認識（classify.py）と同じ式で並べて見せる．
    立ったときの腰の高さは PersonDetection に無いので，tracker.py と同じ求め方（直近 10 秒の 90 パーセンタイル）で出す"""

    def __init__(self, p, frames):
        from chair_perception.core.tracker import HISTORY_S
        self.p, self.frames, self.hist_s = p, frames, HISTORY_S
        self.hips = {}      # track_id → deque[(t, hip)]
        self.front_t = {}   # track_id → 最後に正面を向いて見えた時刻
        self.back_t = {}    # track_id → 最後に後ろを向いて見えた時刻
        self.run = 0        # SIT_SIGN の連続フレーム数（behavior のデバウンスと同じ数え方）
        self.best = 0

    def reset(self):
        self.best = 0

    def standing_hip(self, tid, t, hip):
        q = self.hips.setdefault(tid, collections.deque())
        q.append((t, hip))
        while q and t - q[0][0] > self.hist_s:
            q.popleft()
        vals = sorted(h for _, h in q if math.isfinite(h))
        p = self.p
        if len(vals) < 5:
            return p.standing_hip_default_m
        k = (len(vals) - 1) * 0.9
        lo = int(k)
        v = vals[lo] + (vals[min(lo + 1, len(vals) - 1)] - vals[lo]) * (k - lo)
        return min(max(v, p.standing_hip_min_m), p.standing_hip_max_m)

    def frame(self, msg, t):
        p = self.p
        people = list(msg.people)
        d = {'k': 'det', 'n': len(people), 'need': self.frames, 'inf_ms': msg.inference_ms, 'lat_ms': msg.latency_ms}
        target = people[msg.target_index] if 0 <= msg.target_index < len(people) else None
        if target is None:
            self.run = 0
            d['target'] = None
            d['run'], d['best'] = self.run, self.best
            return d
        x = target
        ref = self.standing_hip(x.track_id, t, x.hip_height_m)
        hip, dist, vel = x.hip_height_m, x.distance_m, x.hip_velocity_mps
        thr = p.keypoint_score_thr
        sc = [float(v) for v in x.scores]  # numpy の配列で来る（numpy の数は JSON にできない）
        from chair_perception.core.classify import FACING_BACK, FACING_FRONT, FACING_NAMES, FACING_SIDE, facing
        kp = list(x.keypoints)
        f = facing([(kp[2 * i], kp[2 * i + 1]) for i in range(17)], sc, p)
        if f == FACING_FRONT:
            self.front_t[x.track_id] = t
        elif f == FACING_BACK:
            self.back_t[x.track_id] = t
        since_front = t - self.front_t.get(x.track_id, -math.inf)
        # classify.judge と同じ：後ろ向き（後ろを向いてすぐなら横でも）で，近いか下がってくる
        back = f == FACING_BACK or (f == FACING_SIDE and t - self.back_t.get(x.track_id, -math.inf) <= p.sit_sign_back_hold_s)
        fin = math.isfinite
        d['target'] = {
            'id': x.track_id, 'dist': dist if fin(dist) else None, 'src': x.distance_source,
            'hip': hip if fin(hip) else None, 'ref': ref, 'vel': vel if fin(vel) else None,
            'approach': x.approach_mps if fin(x.approach_mps) else None,
            'posture': int(x.posture), 'intent': int(x.intent),
            'hips_seen': sum(s >= thr for s in sc[11:13]), 'ankles_seen': sum(s >= thr for s in sc[15:17]),
            'near': fin(dist) and dist <= p.sit_sign_max_distance_m,
            # classify.judge と同じ：正面を向いているなら腰が下がっても座る兆候にしない（sit_sign_descend_skip_front）
            'down': fin(vel) and vel < -p.sit_sign_hip_speed_mps and not (p.sit_sign_descend_skip_front and f == FACING_FRONT),
            'drop': fin(hip) and ref - hip > p.sit_sign_min_drop_m,
            'drop_m': ref - hip if fin(hip) else None,
            'facing': FACING_NAMES[f],
            'turned': (f == FACING_BACK and since_front <= p.sit_sign_back_after_front_s) or (back and (
                (p.sit_sign_back_approach_mps > 0 and fin(x.approach_mps) and x.approach_mps < -p.sit_sign_back_approach_mps)
                or (fin(dist) and dist <= p.sit_sign_back_near_m))),
            'since_front': since_front if fin(since_front) else None,
        }
        self.run = self.run + 1 if x.intent == 2 else 0
        self.best = max(self.best, self.run)
        d['run'], d['best'] = self.run, self.best
        return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--view', action='store_true')
    ap.add_argument('--rotate', default='-90', help='カメラの画像を時計回りに回す角度（ジグで縦長なら -90）')
    ap.add_argument('--record', default='', help='記録名（空なら記録しない）')
    ap.add_argument('--bag-dir', default='bags')
    a = ap.parse_args()

    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda n, f: quit_reason.append(f'シグナル {n}'))
    for fn in (ar._writer, ar._reader):
        threading.Thread(target=fn, daemon=True).start()

    import rclpy
    import base64

    qt = os.environ.get('QT_QPA_PLATFORM_PLUGIN_PATH')
    import cv2  # pip の opencv はこれを自分の Qt に書き換える．起動する rqt_image_view が動かなくなるので戻す
    if qt is None:
        os.environ.pop('QT_QPA_PLATFORM_PLUGIN_PATH', None)
    else:
        os.environ['QT_QPA_PLATFORM_PLUGIN_PATH'] = qt
    from chair_interfaces.msg import PersonDetections
    from chair_perception.ros_convert import image_to_bgr
    from sensor_msgs.msg import Image
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('chair_gui_cam')
    p, frames, ros = _params()
    judge = Judge(p, frames)
    emit(k='cfg', on_back=p.sit_sign_on_back, back_s=p.sit_sign_back_after_front_s, back_mps=p.sit_sign_back_approach_mps, back_near=p.sit_sign_back_near_m, near=p.sit_sign_max_distance_m, speed=p.sit_sign_hip_speed_mps, drop=p.sit_sign_min_drop_m,
         need=frames, camera_z=ros.get('camera_z'), camera_pitch_deg=ros.get('camera_pitch_deg'),
         camera_x=ros.get('camera_x'))
    st = {'ping': time.monotonic(), 'launch': None, 'img_t': 0.0}

    def on_det(m):
        emit(**judge.frame(m, time.monotonic()))

    def on_img(m):
        now = time.monotonic()
        if now - st['img_t'] < 1.0 / IMG_HZ:
            return
        st['img_t'] = now
        img = image_to_bgr(m)
        h, w = img.shape[:2]
        k = min(IMG_BOX[0] / w, IMG_BOX[1] / h)
        img = cv2.resize(img, (round(w * k), round(h * k)), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            emit(k='img', jpg=base64.b64encode(jpg.tobytes()).decode())

    try:
        end = time.monotonic() + ar.DISCOVERY_S
        while time.monotonic() < end and not quit_reason:
            rclpy.spin_once(node, timeout_sec=0.02)
        if node.count_publishers('perception/detections'):
            quit_reason.append('ほかの認識（自動運転など）がもう動いている．先に止めてください')
        if not quit_reason:
            node.create_subscription(PersonDetections, 'perception/detections', on_det, 10)
            node.create_subscription(Image, 'perception/debug_image', on_img, 2)  # 購読があると perception が重ね描きを出す
            cmd = ['ros2', 'launch', 'chair_bringup', 'perception.launch.py', 'source:=front',
                   f'calibration:={_calib()}', f'view:={"true" if a.view else "false"}',
                   f'rotate:={a.rotate}']
            if a.record:
                cmd += [f'record:={a.record}', f'bag_dir:={a.bag_dir}']
                log(f'記録: {os.path.join(a.bag_dir, a.record)}')
            st['launch'] = ar.spawn(cmd)
        while not quit_reason:
            rclpy.spin_once(node, timeout_sec=0.02)
            while not in_q.empty():
                c = in_q.get()
                st['ping'] = time.monotonic()
                if c is None:
                    quit_reason.append('GUI が終わった')
                elif c == 'stop':
                    quit_reason.append('停止の操作')
                elif c == 'reset':
                    judge.reset()
            if time.monotonic() - st['ping'] > PING_TIMEOUT_S:
                quit_reason.append('GUI から応答がない')
            if st['launch'] and st['launch'].poll() is not None:
                quit_reason.append('perception.launch.py が終わった')
    finally:
        log(f'終了: {quit_reason[0] if quit_reason else "エラー"}')
        if st['launch']:
            ar.stop_group(st['launch'])
        time.sleep(0.2)


def _calib():
    """robot.launch.py と同じ前カメラのキャリブレーション"""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('chair_bringup'), 'config', 'innomaker_u20cam_640x480.yaml')


if __name__ == '__main__':
    main()
