#!/usr/bin/env python3
"""しゃべる（voice:=true）で起動する前の確認．start-chair.sh の preflight から呼ぶ．

voice.yaml（ビルドした install にあるもの）のつなぎ先で，Ollama・モデル・VOICEVOX に届くかと，音を鳴らすコマンドがあるかを見る．
WSL では，Windows 側の Ollama と VOICEVOX に localhost で届くには，ミラーモード（docs/wsl_setup.md の 2）が要る．
1 つでもだめなら 0 以外で終わる．
"""
import json
import os
import shutil
import subprocess
import sys
import urllib.request


def get(url):
    with urllib.request.urlopen(url, timeout=3) as r:
        return r.read().decode(errors='replace')


def main():
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('chair_bringup'), 'config', 'voice.yaml')
    with open(path) as f:
        p = (yaml.safe_load(f) or {}).get('voice', {}).get('ros__parameters', {})
    ollama = p.get('ollama_url', 'http://localhost:11434').rstrip('/')
    voicevox = p.get('voicevox_url', 'http://localhost:50021').rstrip('/')
    model = p.get('model', 'qwen2.5vl:3b')
    from chair_voice.clients import Player, Voicevox, find_player
    cmd = find_player(p.get('player', ''))
    print(f'音声出力 {cmd[0]}')
    if '--test-voice' in sys.argv:
        player = Player(cmd)
        try:
            player.start(Voicevox(voicevox).synth('音声の確認です。'))
            error = player.wait()
            if error:
                sys.exit(error)
        finally:
            player.stop()
        return
    ng = []
    try:
        ver = json.loads(get(ollama + '/api/version')).get('version', '?')
        names = [m.get('name', '') for m in json.loads(get(ollama + '/api/tags')).get('models', [])]
        print(f'Ollama {ver}（{ollama}）')
        for m in json.loads(get(ollama + '/api/ps')).get('models', []):
            if m.get('name', '').split(':')[0] == model.split(':')[0] and m.get('size'):
                share = m.get('size_vram', 0) / m['size']
                print(f'{model} は読み込み済み．GPU に {share:.0%}')
                if share < 0.99:
                    print('注意：一部が CPU で動いていて遅い（6 秒に間に合わない）．GPU のメモリを空ける（VOICEVOX を CPU にする，ほかのアプリを閉じる）')
        if p.get('use_vlm', True) and model not in names and f'{model}:latest' not in names:
            ng.append(f'Ollama に {model} が無い．Windows の PowerShell で ollama pull {model}')
    except Exception as e:  # noqa: BLE001
        ng.append(f'Ollama に届かない（{ollama}）: {e}．Ollama が動いているか，WSL がミラーモードか（wslinfo --networking-mode）')
    try:
        print(f'VOICEVOX {get(voicevox + "/version").strip().strip(chr(34))}（{voicevox}）')
    except Exception as e:  # noqa: BLE001
        ng.append(f'VOICEVOX に届かない（{voicevox}）: {e}．VOICEVOX のアプリを開いているか，WSL がミラーモードか')
    if not shutil.which(cmd[0]):
        ng.append(f'再生コマンドが見つからない {cmd[0]}')
    if shutil.which('wslinfo'):
        mode = subprocess.run(['wslinfo', '--networking-mode'], capture_output=True, text=True).stdout.strip()
        if mode and mode != 'mirrored' and 'localhost' in ollama + voicevox:
            print(f'注意：WSL のネットワークが {mode}（mirrored でないと Windows の localhost に届かないことがある）')
    for m in ng:
        print(m, file=sys.stderr)
    if ng:
        sys.exit(1)
    print('voice preflight OK')


if __name__ == '__main__':
    main()
