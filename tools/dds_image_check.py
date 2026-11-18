#!/usr/bin/env python3
"""ROS 2 で大きな画像を 30 fps で渡せるかを確かめる（docs/dds_image_transport.md）．

試験用の画像（既定 640x480 bgr8，約 0.9 MB）を別のプロセスから 30 Hz で送り，届いた fps・遅れ・まとまって
届いた割合を測る．Fast DDS の既定と，同梱の設定（共有メモリ 16 MB）で順に測って並べる．
カメラも認識も要らない．新しい PC（ロボットに載せるノートなど）で最初に 1 回走らせる．

  source install/setup.bash
  python3 tools/dds_image_check.py                      # 既定と同梱の設定を 60 秒ずつ
  python3 tools/dds_image_check.py --seconds 300        # 長めに（悪い時間は数分おきに来ることがある）
  python3 tools/dds_image_check.py --size 1280x720      # 解像度を変えたとき
  python3 tools/dds_image_check.py --profiles bundled   # 同梱の設定だけ

結果の見方: 「遅れ」の中央値が数 ms，p99 が 33 ms（1 枚分）より十分小さく，「まとまり」が 0% ならよい．
"""
import argparse
import array
import os
import subprocess
import sys
import time

TOPIC = "/dds_image_check/image"


def bundled_profile() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("chair_bringup"), "config", "fastdds_shm.xml")
    except Exception:
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src", "chair_bringup", "config",
                            "fastdds_shm.xml")


def publisher(seconds: float, w: int, h: int, hz: float) -> None:
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    rclpy.init()
    n = Node("dds_image_check_pub")
    # camera_node と同じ QoS（reliable，最新 2 枚）
    pub = n.create_publisher(Image, TOPIC, QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
    img = (np.random.default_rng(0).random((h, w, 3)) * 255).astype(np.uint8)
    msg = Image(height=h, width=w, encoding="bgr8", step=w * 3)
    msg.data = array.array("B", img.tobytes())
    t0, k = time.time(), 0
    while time.time() - t0 < seconds:
        k += 1
        time.sleep(max(0.0, t0 + k / hz - time.time()))
        msg.header.stamp = n.get_clock().now().to_msg()
        pub.publish(msg)
    rclpy.shutdown()


def measure(name: str, env_profile: str | None, args) -> dict:
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    env = dict(os.environ)
    env.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
    if env_profile:
        env["FASTRTPS_DEFAULT_PROFILES_FILE"] = env_profile
    w, h = args.w, args.h
    warm = 3.0
    proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--_publisher", "--seconds",
                             str(args.seconds + warm + 2), "--size", f"{w}x{h}", "--hz", str(args.hz)], env=env)
    if not rclpy.ok():
        rclpy.init()
    n = Node("dds_image_check_sub")
    arr, stp = [], []
    # 認識ノードと同じく深さ 1．まとめて届くと先の 1 枚は上書きされて消える（その数も数える）
    n.create_subscription(Image, TOPIC, lambda m: (arr.append(time.time()),
                                                   stp.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)),
                          QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    t = time.time()
    while time.time() - t < warm:
        rclpy.spin_once(n, timeout_sec=0.002)
    arr.clear()
    stp.clear()
    t = time.time()
    while time.time() - t < args.seconds:
        rclpy.spin_once(n, timeout_sec=0.002)
    n.destroy_node()
    proc.wait()
    if len(arr) < 2:
        return {"name": name, "recv": len(arr)}
    a = np.diff(arr) * 1000
    lat = (np.array(arr) - np.array(stp)) * 1000
    sent = np.diff(stp) * 1000
    return {"name": name, "recv": len(arr), "hz": (len(arr) - 1) / (arr[-1] - arr[0]),
            "lost": int(np.sum(np.round(sent / (1000 / args.hz)) - 1).clip(0)),
            "bunched": float(np.mean(a < 10) * 100), "lat50": float(np.median(lat)),
            "lat99": float(np.percentile(lat, 99)), "latmax": float(lat.max())}


def env_report() -> None:
    print("環境")
    print(f"  RMW_IMPLEMENTATION = {os.environ.get('RMW_IMPLEMENTATION') or '(未設定 → Humble は rmw_fastrtps_cpp)'}")
    print(f"  FASTRTPS_DEFAULT_PROFILES_FILE = {os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') or '(未設定)'}")
    try:
        st = os.statvfs("/dev/shm")
        print(f"  /dev/shm の空き = {st.f_bavail * st.f_frsize / 1e6:.0f} MB（16 MB の設定 1 プロセスにつき 16 MB 使う）")
    except OSError:
        print("  /dev/shm がない（共有メモリが使えない）")
    try:
        print(f"  net.core.rmem_max = {open('/proc/sys/net/core/rmem_max').read().strip()} バイト（UDP を使うときだけ関係する）")
    except OSError:
        pass
    print(f"  同梱の設定 = {bundled_profile()}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=60.0, help="1 つの設定で測る秒数")
    ap.add_argument("--size", default="640x480", help="画像の大きさ（camera_node の width x height）")
    ap.add_argument("--hz", type=float, default=30.0)
    ap.add_argument("--profiles", default="none,bundled",
                    help="測る設定（カンマ区切り）: none=Fast DDS の既定，bundled=同梱，それ以外は XML のパス")
    ap.add_argument("--_publisher", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()
    args.w, args.h = (int(x) for x in args.size.split("x"))
    if args._publisher:
        publisher(args.seconds, args.w, args.h, args.hz)
        return

    env_report()
    mb = args.w * args.h * 3 / 1e6
    print(f"\n{args.w}x{args.h} bgr8（{mb:.2f} MB）を {args.hz:.0f} Hz で {args.seconds:.0f} 秒ずつ送る．受け取りは深さ 1（認識ノードと同じ）\n")
    rows = []
    for p in args.profiles.split(","):
        path = None if p == "none" else (bundled_profile() if p == "bundled" else p)
        name = {"none": "既定", "bundled": "同梱(16MB)"}.get(p, os.path.basename(p))
        print(f"  {name} を測っている…", flush=True)
        rows.append(measure(name, path, args))
    print(f"\n{'設定':12s} {'受信 fps':>8s} {'取りこぼし':>10s} {'まとまり':>8s} {'遅れ 中央':>9s} {'p99':>7s} {'最大':>7s}")
    for r in rows:
        if "hz" not in r:
            print(f"{r['name']:12s} 届かなかった（{r['recv']} 枚）")
            continue
        print(f"{r['name']:12s} {r['hz']:8.1f} {r['lost']:10d} {r['bunched']:7.0f}% "
              f"{r['lat50']:7.1f}ms {r['lat99']:5.1f}ms {r['latmax']:5.0f}ms")
    print("\nよい目安: 受信 fps が送った fps と同じ，取りこぼし 0，まとまり 0%，遅れの p99 が 1 枚の間隔"
          f"（{1000 / args.hz:.0f} ms）より十分小さい．")


if __name__ == "__main__":
    main()
