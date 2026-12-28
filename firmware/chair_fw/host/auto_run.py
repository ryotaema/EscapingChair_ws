#!/usr/bin/env python3
"""chair_gui.py の「自動運転」タブの裏方．"""
import argparse
import ctypes
import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time

PING_TIMEOUT_S = 2.0
DISCOVERY_S = 2.0   # すでに動いている behavior / hw_bridge を探す時間
SERVICES = {'auto': 'behavior/auto', 'manual': 'behavior/manual', 'reset': 'behavior/reset',
            'reload': 'behavior/reload', 'ejector_reload': 'ejector/reload',
            'ejector_arm': 'ejector/arm', 'alarm_reset': 'hw/alarm_reset', 'fire': 'ejector/fire',
            'ejected': 'behavior/ejected'}

out_q = queue.Queue(maxsize=1000)
in_q = queue.Queue()
quit_reason = []


def emit(**d):
    try:
        out_q.put_nowait(d)
    except queue.Full:  # GUI が読んでいない．
        pass


def log(text):
    emit(k='log', text=text)


def _plain(v):
    """numpy の数など，json がそのままでは書けないもの"""
    if hasattr(v, 'item'):
        return v.item()
    raise TypeError(f'{type(v).__name__} は JSON にできない')


def _writer():
    while True:
        d = out_q.get()
        try:
            line = json.dumps(d, ensure_ascii=False, default=_plain)
        except (TypeError, ValueError) as e:  # 1 つ送れなくても止まらない
            line = json.dumps({'k': 'log', 'text': f'送れない値を捨てた: {e}'}, ensure_ascii=False)
        try:
            sys.stdout.write(line + '\n')
            sys.stdout.flush()
        except OSError:
            return


def _reader():
    for line in sys.stdin:
        in_q.put(line.strip())
    in_q.put(None)


def _preexec():
    """親（このプロセス）が死んだら SIGINT を受ける．"""
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    ctypes.CDLL(None).prctl(1, signal.SIGINT)  # PR_SET_PDEATHSIG


def launch_env():
    """GUI から起動する ROS に音声出力と GPU の設定を渡す．"""
    env = os.environ.copy()
    # 音は WSL の paplay で鳴らす．
    env.setdefault('CHAIR_WINDOWS_AUDIO', '0')
    deps = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..',
                                        '.venv', 'chair-perception'))
    gpu = os.path.expanduser('~/.local/share/escaping-chair/gpu-1.23.2')
    paths = [deps] if os.path.isdir(deps) else []
    if (env.get('CHAIR_GPU') != '0' and os.path.exists('/usr/lib/wsl/lib/libcuda.so.1')
            and os.path.isfile(os.path.join(gpu, 'onnxruntime/capi/libonnxruntime_providers_cuda.so'))):
        paths.insert(0, gpu)
    paths.extend(p for p in env.get('PYTHONPATH', '').split(os.pathsep)
                 if p and p.rstrip(os.sep) not in (deps, gpu))
    env['PYTHONPATH'] = os.pathsep.join(paths)
    return env


def spawn(cmd):
    env = launch_env() if cmd[:2] == ['ros2', 'launch'] else os.environ.copy()
    p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, errors='replace', start_new_session=True, preexec_fn=_preexec, env=env)

    def pump():
        for line in p.stdout:
            log(line.rstrip())
    threading.Thread(target=pump, daemon=True).start()
    return p


def _group_alive(p):
    p.poll()
    try:
        os.killpg(p.pid, 0)
        return True
    except ProcessLookupError:
        return False


def stop_group(p):
    """グループ全体を SIGINT → SIGTERM → SIGKILL の順に止める"""
    for sig, wait in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 1.0)):
        if not _group_alive(p):
            return
        try:
            os.killpg(p.pid, sig)
        except ProcessLookupError:
            return
        end = time.monotonic() + wait
        while _group_alive(p) and time.monotonic() < end:
            time.sleep(0.05)


def joy_speeds(path):
    """joy.yaml の joy_teleop の速さと符号"""
    from chair_hw.joy_map import JoyConfig
    c = JoyConfig()
    try:
        import yaml
        with open(path) as f:
            prm = yaml.safe_load(f)['joy_teleop']['ros__parameters']
        for k in ('sign_linear', 'sign_angular', 'max_linear_mps', 'max_angular_rps', 'turbo_linear_mps', 'turbo_angular_rps'):
            if k in prm:
                setattr(c, k, float(prm[k]))
    except (OSError, KeyError, TypeError, ValueError) as e:
        log(f'{path} が読めないので既定の速さで走る: {e}')
    return c


def drive_twist(c, lin, ang, turbo):
    """スティックの値→ (v [m/s], w [rad/s])"""
    clip = lambda x: max(-1.0, min(1.0, x))
    v = c.sign_linear * (c.turbo_linear_mps if turbo else c.max_linear_mps) * clip(lin)
    w = c.sign_angular * (c.turbo_angular_rps if turbo else c.max_angular_rps) * clip(ang)
    return v, w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--mode', default='camera', help='camera か，chair_fake の筋書きの名前')
    ap.add_argument('--view', action='store_true')
    ap.add_argument('--record', default='', help='記録の名前（空なら記録しない）．--bag-dir に bag を作る')
    ap.add_argument('--bag-dir', default='bags')
    ap.add_argument('--cushion-state', default='', help='GUI から引き継ぐ座布団の状態 "残り,シリンダの位置 ms,押し上げ済み 0/1"')
    ap.add_argument('--rotate', default='-90', help='カメラの画像を時計回りに回す角度（ジグで縦長なら -90）')
    ap.add_argument('--voice', action='store_true', help='しゃべる（voice_node．Ollama と VOICEVOX が要る）')
    a = ap.parse_args()

    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda n, f: quit_reason.append(f'シグナル {n}'))
    for fn in (_writer, _reader):
        threading.Thread(target=fn, daemon=True).start()

    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from chair_interfaces.msg import RobotState, TauntEvent
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Int8, String
    from std_srvs.srv import Trigger

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('chair_gui_auto')
    st = {'auto': False, 'ping': time.monotonic(), 'launch': None, 'scenario': None}
    scenario = None
    if a.mode != 'camera':
        scenario = os.path.join(get_package_share_directory('chair_fake'), 'scenarios', a.mode + '.yaml')

    def on_state(m):
        auto = 'AUTO' in m.path.split('/')
        if scenario and auto != st['auto']:  # 筋書きは AUTO に入ったときに頭から流す
            if st['scenario']:
                old = st['scenario']
                st['scenario'] = None
                threading.Thread(target=stop_group, args=(old,), daemon=True).start()
            if auto:
                st['scenario'] = spawn([os.path.join(get_package_prefix('chair_fake'), 'lib', 'chair_fake', 'fake_perception'),
                                        '--ros-args', '-p', f'scenario:={scenario}'])
        # 最後の射出直後は逃走のセリフがある．観察・クールダウン後に一度だけ案内．
        if m.cushions:
            st['empty_announced'] = False
        elif (a.voice and auto and m.ejected and m.state in ('WATCH', 'SEARCH', 'RETURN', 'WARY')
              and not st.get('empty_announced')):
            st['empty_announced'] = True
            say(22)
        st['auto'] = auto
        emit(k='state', state=m.state, path=m.path, last=m.last_transition, t=m.time_in_state, ejected=m.ejected, cushions=m.cushions)

    def on_hw(m):
        emit(k='hw', s=json.loads(m.data))

    def call(cmd):
        feedback = {'ejector_reload': 12, 'reload': 13, 'ejector_arm': 14}.get(cmd)
        cli = clients[cmd]
        if not cli.service_is_ready():  # 後で届いて急に動くことがないように，待たない
            log(f'{SERVICES[cmd]} がまだ無いので送らなかった')
            if feedback and a.voice:
                say(16)
            return

        def done(f):
            r = f.result()
            log(f'{SERVICES[cmd]}: {"OK" if r.success else "失敗"} {r.message}')
            if feedback and a.voice:
                say(feedback if r.success else 16)
            if cmd == 'fire' and r.success:
                call('ejected')  # behavior に射出済みと伝える
        cli.call_async(Trigger.Request()).add_done_callback(done)

    clients = {k: node.create_client(Trigger, v) for k, v in SERVICES.items()}
    taunt_pub = node.create_publisher(TauntEvent, 'voice/taunt', 10)
    manual_pub = node.create_publisher(Twist, 'manual/cmd_vel', 10)
    cyl_pub = node.create_publisher(Int8, 'manual/cyl', 10)
    speeds = joy_speeds(os.path.join(get_package_share_directory('chair_bringup'), 'config', 'joy.yaml'))

    def drive(args):
        try:
            lin, ang, turbo = float(args[0]), float(args[1]), args[2] == '1'
        except (IndexError, ValueError):
            return
        tw = Twist()
        tw.linear.x, tw.angular.z = drive_twist(speeds, lin, ang, turbo)
        manual_pub.publish(tw)

    def say(arg):
        if not a.voice:
            log('しゃべる設定で起動していないので，しゃべらない（「しゃべる」に印を付けて起動し直す）')
            return
        m = TauntEvent(kind=int(arg), state='GUI')
        m.header.stamp = node.get_clock().now().to_msg()
        taunt_pub.publish(m)
        log(f'しゃべる合図（kind {arg}）を出した')

    def poll():
        """命令と見張り．"""
        rclpy.spin_once(node, timeout_sec=0.02)
        while not in_q.empty():
            cmd = in_q.get()
            st['ping'] = time.monotonic()
            if cmd is None:
                quit_reason.append('GUI が終わった')
            elif cmd == 'stop':
                quit_reason.append('停止の操作')
            elif cmd in SERVICES:
                call(cmd)
            elif cmd.startswith('say ') and cmd[4:].isdigit():
                say(cmd[4:])
            elif cmd.startswith('drive '):
                drive(cmd.split()[1:])
            elif cmd in ('cyl 1', 'cyl -1', 'cyl 0'):
                cyl_pub.publish(Int8(data=int(cmd[4:])))
        if time.monotonic() - st['ping'] > PING_TIMEOUT_S:
            quit_reason.append('GUI から応答がない')
        if st['launch'] and st['launch'].poll() is not None:
            quit_reason.append('robot.launch.py が終わった')

    try:
        st['ping'] = time.monotonic()
        end = time.monotonic() + DISCOVERY_S
        while time.monotonic() < end and not quit_reason:
            poll()
        if not quit_reason and (node.count_publishers('behavior/state') or node.count_publishers('hw/status')):
            quit_reason.append('ほかの behavior か hw_bridge がもう動いている．先に止めてください')
        if not quit_reason:
            node.create_subscription(RobotState, 'behavior/state', on_state, 10)
            node.create_subscription(String, 'hw/status', on_hw, 10)
            st['launch'] = spawn(['ros2', 'launch', 'chair_bringup', 'robot.launch.py', f'port:={a.port}',
                                  'autostart:=false', f'perception:={"none" if scenario else "camera"}',
                                  f'view:={"true" if a.view else "false"}', f'rotate:={a.rotate}',
                                  f'voice:={"true" if a.voice else "false"}']
                                 + ([f'cushion_state:={a.cushion_state}'] if a.cushion_state else [])
                                 + ([f'record:={a.record}', f'bag_dir:={a.bag_dir}'] if a.record and not scenario else []))
        while not quit_reason:
            poll()
    finally:
        log(f'終了: {quit_reason[0] if quit_reason else "エラー"}')
        for p in (st['launch'], st['scenario']):
            if p:
                stop_group(p)
        time.sleep(0.2)  # 残りのログを出す


if __name__ == '__main__':
    main()
