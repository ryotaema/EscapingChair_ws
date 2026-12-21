#!/usr/bin/env python3
"""chair_gui.py の「音声」タブの裏方．voice_node（と，選べばカメラと認識）を起動し，GUI のボタンでしゃべらせる．

GUI が install/setup.bash を読んだ bash から起動する（手で起動するものではない）．
  標準入力: 1 行 1 命令．ping / say N（voice/taunt に kind N を出す） / check（Ollama と VOICEVOX を確かめ直す） / stop
  標準出力: 1 行 1 つの JSON．{"k": "log" | "server" | "said", ...}
止め方は auto_run.py と同じ（stop，標準入力が閉じた，ping が来ない，このプロセスが死んだ）．
椅子は走らない（Pico につながっていなくてよい）．
"""
import argparse
import json
import os
import signal
import threading
import time
import urllib.request

import auto_run as ar
from auto_run import emit, in_q, log, quit_reason

PING_TIMEOUT_S = 2.0


def _get(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read().decode(errors='replace')


def check_servers(ollama_url, voicevox_url, model):
    """Ollama・モデル・VOICEVOX が使えるかを確かめて GUI に送る（数秒かかることがあるので別のスレッドで）"""
    d = {'k': 'server', 'ollama': '', 'model': False, 'voicevox': ''}
    try:
        d['ollama'] = json.loads(_get(ollama_url + '/api/version')).get('version', '?')
        names = [m.get('name', '') for m in json.loads(_get(ollama_url + '/api/tags')).get('models', [])]
        d['model'] = model in names or f'{model}:latest' in names
        for m in json.loads(_get(ollama_url + '/api/ps')).get('models', []):
            if m.get('name', '').split(':')[0] == model.split(':')[0] and m.get('size'):
                share = m.get('size_vram', 0) / m['size']
                log(f'{model} は読み込み済み．GPU に {share:.0%}' + ('（一部が CPU で遅い．GPU のメモリを空ける）' if share < 0.99 else ''))
    except Exception as e:  # noqa: BLE001
        log(f'Ollama につながらない（{ollama_url}）: {e}')
    try:
        d['voicevox'] = _get(voicevox_url + '/version').strip().strip('"')
    except Exception as e:  # noqa: BLE001
        log(f'VOICEVOX につながらない（{voicevox_url}）: {e}')
    if d['ollama'] and not d['model']:
        log(f'Ollama に {model} が無い（ollama pull {model}）')
    emit(**d)


def _voice_params():
    """voice.yaml（install にあるもの）から，つなぎ先とモデルを読む"""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('chair_bringup'), 'config', 'voice.yaml')
    with open(path) as f:
        p = (yaml.safe_load(f) or {}).get('voice', {}).get('ros__parameters', {})
    return (p.get('ollama_url', 'http://localhost:11434').rstrip('/'), p.get('voicevox_url', 'http://localhost:50021').rstrip('/'),
            p.get('model', 'qwen2.5vl:3b'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', action='store_true', help='カメラと認識も起動する（画像を見て煽る．人の枠で切り抜く）')
    ap.add_argument('--rotate', default='-90', help='カメラの画像を時計回りに回す角度（ジグで縦長なら -90）')
    a = ap.parse_args()

    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, lambda n, f: quit_reason.append(f'シグナル {n}'))
    for fn in (ar._writer, ar._reader):
        threading.Thread(target=fn, daemon=True).start()

    import rclpy
    from chair_interfaces.msg import TauntEvent
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('chair_gui_voice')
    urls = _voice_params()
    threading.Thread(target=check_servers, args=urls, daemon=True).start()
    taunt_pub = node.create_publisher(TauntEvent, 'voice/taunt', 10)
    st = {'ping': time.monotonic(), 'launches': []}

    def say(kind):
        m = TauntEvent(kind=kind, state='GUI')
        m.header.stamp = node.get_clock().now().to_msg()
        taunt_pub.publish(m)
        log(f'しゃべる合図（kind {kind}）を出した')

    try:
        end = time.monotonic() + ar.DISCOVERY_S
        while time.monotonic() < end and not quit_reason:
            rclpy.spin_once(node, timeout_sec=0.02)
        if node.count_publishers('voice/said'):
            quit_reason.append('ほかの voice_node（自動運転など）がもう動いている．先に止めてください')
        if a.camera and node.count_publishers('perception/detections'):
            quit_reason.append('ほかの認識（自動運転・カメラの確認など）がもう動いている．先に止めてください')
        if not quit_reason:
            node.create_subscription(String, 'voice/said', lambda m: emit(k='said', text=m.data), 10)
            st['launches'].append(ar.spawn(['ros2', 'launch', 'chair_bringup', 'voice.launch.py', 'camera:=false']))
            if a.camera:
                from cam_check import _calib
                st['launches'].append(ar.spawn(['ros2', 'launch', 'chair_bringup', 'perception.launch.py', 'source:=front',
                                                f'calibration:={_calib()}', f'rotate:={a.rotate}']))
        while not quit_reason:
            rclpy.spin_once(node, timeout_sec=0.02)
            while not in_q.empty():
                c = in_q.get()
                st['ping'] = time.monotonic()
                if c is None:
                    quit_reason.append('GUI が終わった')
                elif c == 'stop':
                    quit_reason.append('停止の操作')
                elif c == 'check':
                    threading.Thread(target=check_servers, args=urls, daemon=True).start()
                elif c.startswith('say ') and c[4:].isdigit():
                    say(int(c[4:]))
            if time.monotonic() - st['ping'] > PING_TIMEOUT_S:
                quit_reason.append('GUI から応答がない')
            if any(p.poll() is not None for p in st['launches']):
                quit_reason.append('voice.launch.py か perception.launch.py が終わった')
    finally:
        log(f'終了: {quit_reason[0] if quit_reason else "エラー"}')
        for p in st['launches']:
            ar.stop_group(p)
        time.sleep(0.2)


if __name__ == '__main__':
    main()
