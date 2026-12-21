"""chair_gui.py 用：voice.yaml の決まったセリフ（lines）を読み書きし，試しに鳴らす．ROS は使わない．

書くときは lines: の中の「種類: [...]」の行だけを書き換える（コメント・ほかの設定・並びはそのまま）．
試しに鳴らす音声は voice_node と同じ作り方（chair_voice/clients.py の Voicevox．話者・声の加工も同じ）．
"""
import json
import os
import re
import subprocess
import sys
import tempfile
import threading

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'src'))
VOICE_YAML = os.path.join(SRC, 'chair_bringup', 'config', 'voice.yaml')

# 種類（voice.yaml の lines のキー）と GUI での名前．並びは GUI に出す順
KIND_LABELS = [
    ('greet', 'あいさつ（RB＋上）'),
    ('bye', 'お別れ（RB＋下）'),
    ('thanks', 'お礼（RB＋右）'),
    ('intro', '自己紹介（RB＋左）'),
    ('button_fixed', 'ボタン用（十字キー左）'),
    ('button', 'ボタン用（十字キー右．画像から作れないとき）'),
    ('ready', '準備ができた（AUTO に入ったとき）'),
    ('periodic', '時々（待っている間）'),
    ('feint', 'フェイントを見破った'),
    ('robot_lost', '座られた'),
    ('escaped', '逃げ切った（画像から作れないとき）'),
    ('failed_sit', '尻もち（画像から作れないとき）'),
]

_LINES_HEAD = re.compile(r'^(\s+)lines:\s*(#.*)?$')


def _params(path=None):
    with open(path or VOICE_YAML) as f:
        return (yaml.safe_load(f) or {}).get('voice', {}).get('ros__parameters', {})


def read_lines(path=None) -> dict:
    """種類 → セリフの list（空の文字列は除く）"""
    lines = _params(path).get('lines', {}) or {}
    return {k: [str(s) for s in (v or []) if str(s).strip()] for k, v in lines.items()}


def voicevox_url(path=None) -> str:
    return str(_params(path).get('voicevox_url', 'http://localhost:50021'))


def _split_value(text):
    """「[...]  # コメント」→ (値, 値の list, コメント)．読めなければ (None, None, '')．
    YAML はコメントを付けたままでも同じ値に読めるので，全体と同じ値に読める一番短いところまでを値とする
    （値の中の「 #」はコメントとみなさない）"""
    try:
        full = yaml.safe_load(text)
    except yaml.YAMLError:
        return None, None, ''
    if not isinstance(full, list):
        return None, None, ''
    for m in list(re.finditer(r'\s#', text)):
        try:
            if yaml.safe_load(text[:m.start()]) == full:
                return text[:m.start()].strip(), full, text[m.start():].strip()
        except yaml.YAMLError:
            pass
    return text.strip(), full, ''


def format_value(items) -> str:
    # 空にすると ROS のパラメータが空の配列になって読めないので，[""] にする（voice_node は空の文字列を言わない）
    return json.dumps(list(items) or [''], ensure_ascii=False)


def write_lines(new: dict, path=None) -> None:
    """lines: の中の種類ごとの行を new の値で書き換える．無い種類は lines: の最後に足す"""
    path = path or VOICE_YAML
    with open(path) as f:
        rows = f.read().split('\n')
    head = next((i for i, r in enumerate(rows) if _LINES_HEAD.match(r)), None)
    if head is None:
        raise ValueError(f'{path} に lines: が無い')
    base = len(_LINES_HEAD.match(rows[head]).group(1))
    indent = None
    end = head + 1
    left = dict(new)
    while end < len(rows):
        r = rows[end]
        stripped = r.strip()
        if stripped and not stripped.startswith('#') and len(r) - len(r.lstrip()) <= base:
            break  # lines: の外に出た
        m = re.match(r'^(\s+)(\w+):\s*(.*)$', r)
        if m and len(m.group(1)) > base:
            indent = indent or m.group(1)
            key = m.group(2)
            if key in left:
                # 値が複数行に分かれていても，YAML として読めるところまでを 1 つの値とする
                last, text = end, m.group(3)
                value, old, comment = _split_value(text)
                while value is None and last + 1 < len(rows):
                    last += 1
                    text += '\n' + rows[last]
                    value, old, comment = _split_value(text)
                if value is None:
                    raise ValueError(f'{key} の値が読めない（{end + 1} 行目）')
                items = left.pop(key)
                if [str(x) for x in old if str(x).strip()] == list(items):
                    end = last + 1
                    continue  # 変わっていなければ元の書き方のまま
                line = f'{m.group(1)}{key}: {format_value(items)}'
                if comment:
                    line += '   ' + comment
                rows[end:last + 1] = [line]
        end += 1
    # 最後の空行・コメントより前に足す
    insert = end
    while insert - 1 > head and not rows[insert - 1].strip():
        insert -= 1
    indent = indent or ' ' * (base + 2)
    for key, items in left.items():
        rows.insert(insert, f'{indent}{key}: {format_value(items)}')
        insert += 1
    with open(path, 'w') as f:
        f.write('\n'.join(rows))


_vv = None


def _voicevox(url):
    """voice_node と同じ Voicevox（話者・声の加工）．chair_voice を ROS なしで読み込む"""
    global _vv
    if _vv is None or _vv.url != url.rstrip('/'):
        pkg = os.path.join(SRC, 'chair_voice')
        if pkg not in sys.path:
            sys.path.insert(0, pkg)
        from chair_voice.clients import Voicevox
        _vv = Voicevox(url)
    return _vv


def preview(text, done, url=None):
    """text を VOICEVOX で音声にして鳴らす（裏で動く）．終わったら done(エラーの文字列．なければ '') を呼ぶ"""
    def run():
        try:
            wav = _voicevox(url or voicevox_url()).synth(text)
            from chair_voice.clients import find_player
            with tempfile.NamedTemporaryFile(suffix='.wav', delete=False) as f:
                f.write(wav)
            try:
                subprocess.run(find_player() + [f.name], timeout=30, check=True,
                               stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            finally:
                os.unlink(f.name)
            done('')
        except Exception as e:  # noqa: BLE001
            done(str(e) or type(e).__name__)
    threading.Thread(target=run, daemon=True).start()


def prepare(texts, done, url=None):
    """決まったセリフの音声を作ってとっておく（裏で動く）．voice_node の起動がすぐ済み，その間に認識が遅くならない．
    終わったら done(新しく作った数, エラーの文字列．なければ '') を呼ぶ"""
    def run():
        n = 0
        try:
            vv = _voicevox(url or voicevox_url())
            for t in dict.fromkeys(t for t in texts if t.strip()):
                if not vv.load(t):
                    vv.save(t)
                    n += 1
            done(n, '')
        except Exception as e:  # noqa: BLE001
            done(n, str(e) or type(e).__name__)
    threading.Thread(target=run, daemon=True).start()
