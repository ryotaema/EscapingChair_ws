#!/usr/bin/env python3
"""PC（WSL）が一瞬止まるのを測る．自動運転と同時に，別の端末で動かしておく．

  python3 tools/stall-watch.py          # このプログラム自身が止まった長さ（ROS なしで動く）
  python3 tools/stall-watch.py --ros    # ＋ カメラ・安全信号・認識のトピックが途切れた長さ

0.05 秒ごとに時計を見て，次に見るまでが threshold（既定 0.25 秒）より長ければ「止まった」として 1 行出す．
  単調時計（monotonic）と，ふつうの時計（壁時計）の両方で測る．WSL 全体が止まると，単調時計は進まず，
  あとで壁時計だけが飛ぶことがあるので，両方を出す．
--ros のときは，トピックの届く間隔が threshold を超えたら出す（自動運転で使うのと同じ ROS の設定で起動する．
  Start-Chair.cmd で起動したときは ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0 を付ける）．
Ctrl+C で終わると，回数・長さの最大・止まりの間隔（何秒ごとか）をまとめて出す．記録は ~/chair_stall_logs/ に CSV で残る．
"""
import argparse
import csv
import datetime
import os
import statistics
import threading
import time

TOPICS = [('/front_camera/image_raw/compressed', 'sensor_msgs/msg/CompressedImage', True),
          ('/safety/status', 'chair_interfaces/msg/SafetyStatus', False),
          ('/perception/person_state', 'chair_interfaces/msg/PersonState', False)]


class Log:
    def __init__(self, threshold):
        self.threshold = threshold
        self.events = []  # (壁時計, 種類, 長さ)
        self.lock = threading.Lock()
        d = os.path.expanduser('~/chair_stall_logs')
        os.makedirs(d, exist_ok=True)
        self.path = os.path.join(d, datetime.datetime.now().strftime('stall_%Y%m%d_%H%M%S.csv'))
        self.f = open(self.path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['時刻', '種類', '長さ_秒'])

    def add(self, kind, gap):
        now = datetime.datetime.now()
        with self.lock:
            self.events.append((time.time(), kind, gap))
            self.w.writerow([now.strftime('%H:%M:%S.%f')[:-3], kind, f'{gap:.3f}'])
            self.f.flush()
        print(f'{now:%H:%M:%S}  {kind:<38} {gap:5.2f} 秒止まった', flush=True)

    def summary(self):
        print(f'\n記録: {self.path}')
        kinds = sorted({k for _, k, _ in self.events})
        if not kinds:
            print(f'{self.threshold} 秒を超える止まりはなかった')
        for k in kinds:
            ev = [(t, g) for t, kk, g in self.events if kk == k]
            iv = [b[0] - a[0] for a, b in zip(ev, ev[1:])]
            print(f'{k}: {len(ev)} 回，最大 {max(g for _, g in ev):.2f} 秒'
                  + (f'，止まりの間隔の中央 {statistics.median(iv):.1f} 秒' if iv else ''))


def watch_clock(log, stop):
    m0, w0 = time.monotonic(), time.time()
    while not stop.is_set():
        time.sleep(0.05)
        m, w = time.monotonic(), time.time()
        if m - m0 > log.threshold:
            log.add('このプログラム（単調時計）', m - m0)
        elif w - w0 > log.threshold and (w - w0) - (m - m0) > 0.2:
            log.add('壁時計だけ飛んだ（WSL の時計合わせ）', w - w0)
        m0, w0 = m, w


def watch_ros(log, stop):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C はこのプログラムが受ける
    node = rclpy.create_node('stall_watch')
    last = {}
    seen = {}

    def cb(name):
        def f(_msg):
            now = time.monotonic()
            if name in last and now - last[name] > log.threshold:
                log.add(name, now - last[name])
            last[name] = now
            seen[name] = seen.get(name, 0) + 1
        return f
    for name, typ, sensor in TOPICS:
        node.create_subscription(get_message(typ), name, cb(name), qos_profile_sensor_data if sensor else 10)
    t0 = time.monotonic()
    warned = False
    while not stop.is_set() and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if not warned and time.monotonic() - t0 > 8 and not seen:
            warned = True
            print('トピックが 1 つも届かない．自動運転が動いているか，ROS の設定（ROS_LOCALHOST_ONLY，ROS_DOMAIN_ID）が'
                  '起動したときと同じかを確かめる', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ros', action='store_true', help='トピックの途切れも測る')
    ap.add_argument('--threshold', type=float, default=0.25, help='これより長く止まったら出す [秒]')
    a = ap.parse_args()
    log = Log(a.threshold)
    stop = threading.Event()
    threads = [threading.Thread(target=watch_clock, args=(log, stop), daemon=True)]
    if a.ros:
        threads.append(threading.Thread(target=watch_ros, args=(log, stop), daemon=True))
    for t in threads:
        t.start()
    print(f'測っています（{a.threshold} 秒より長い止まりを出す．Ctrl+C で終わってまとめを出す）', flush=True)
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        stop.set()
        time.sleep(0.2)
        log.summary()


if __name__ == '__main__':
    main()
