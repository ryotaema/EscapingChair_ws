"""Ollama（画像 → セリフ），VOICEVOX（セリフ → 音声），音を鳴らす．ROS に依存しない．"""
import base64
import hashlib
import os
import shutil
import subprocess
import tempfile
import threading
import time

import cv2
import numpy as np
import requests
from . import character_voice

# 声の設定（character_voice.py）が変わったら，とっておいた音声を使わないための印
with open(character_voice.__file__, 'rb') as _f:
    _VOICE_ID = hashlib.sha1(_f.read()).hexdigest()


def decode_jpeg(jpeg: bytes):
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError('画像を読めない')
    return img


def prepare_image(img, box=None, size: int = 512) -> str:
    """画像 →（人の枠で切り抜き）→ 長い辺を size 以下に縮める → base64 の JPEG"""
    if box is not None:
        x0, y0, x1, y1 = box
        img = img[y0:y1, x0:x1]
    h, w = img.shape[:2]
    scale = min(1.0, size / max(h, w))
    if scale < 1.0:
        img = cv2.resize(img, (int(w * scale), int(h * scale)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError('画像を JPEG にできない')
    return base64.b64encode(buf.tobytes()).decode('ascii')


class Ollama:
    def __init__(self, url, model, system_prompt, keep_alive='30m', num_ctx=4096, num_predict=48,
                 temperature=0.7, timeout_s=15.0):
        self.url = url.rstrip('/')
        self.model = model
        self.system_prompt = system_prompt
        self.keep_alive = keep_alive
        self.options = {'num_ctx': num_ctx, 'num_predict': num_predict, 'temperature': temperature}
        self.timeout_s = timeout_s

    def warm_up(self, *, image_size=512, feature_prompt=''):
        """カメラを使わず、本番と同じ長辺の縦長画像で画像処理と回答生成を準備する。"""
        # 画像を送る前にモデルだけ読み込む。
        load = requests.post(f'{self.url}/api/generate', json={
            'model': self.model, 'stream': False, 'keep_alive': self.keep_alive,
            'options': self.options}, timeout=180)
        load.raise_for_status()
        if not load.json().get('done'):
            raise RuntimeError('Ollama の読み込み未完了')
        self.require_gpu()
        img = prepare_image(np.full((image_size, max(1, image_size * 3 // 4), 3), 128, np.uint8), None, image_size)
        r = requests.post(f'{self.url}/api/generate', json={
            'model': self.model, 'system': '' if feature_prompt else self.system_prompt,
            'prompt': feature_prompt or '.', 'images': [img], 'stream': False,
            'keep_alive': self.keep_alive, 'options': dict(self.options, num_predict=2, temperature=0.0)}, timeout=180)
        r.raise_for_status()
        result = r.json()
        if not result.get('done') or result.get('error'):
            raise RuntimeError(result.get('error') or 'Ollama の準備が完了しませんでした')

    def gpu_status(self, timeout=0.5):
        """指定したモデルとコンテキスト長で全量が GPU に載る場合だけ許可する。"""
        response = requests.get(f'{self.url}/api/ps', timeout=timeout)
        response.raise_for_status()
        name = self.model if ':' in self.model.split('/')[-1] else self.model + ':latest'
        models = response.json()['models']
        for model in models:
            if model['name'] != name:
                continue
            size, vram = model.get('size'), model.get('size_vram')
            if (model.get('context_length') != self.options['num_ctx']
                    or not isinstance(size, int) or size <= 0
                    or not isinstance(vram, int) or not 0 <= vram <= size):
                return 'unknown'
            return 'ready' if vram == size else ('partial' if len(models) == 1 else 'unknown')
        return 'missing' if not models else 'unknown'

    def require_gpu(self, timeout=0.5):
        if self.gpu_status(timeout) == 'ready':
            return
        raise RuntimeError(f'{self.model} の指定設定で GPU 100% を確認できないため画像推論を省略')

    def unload(self):
        requests.post(f'{self.url}/api/generate', json={'model': self.model, 'keep_alive': 0}, timeout=30)

    def generate(self, prompt: str, image_b64: str, system=None, timeout_s=None, **options) -> str:
        """system: None なら system_prompt．timeout_s: この 1 回だけの制限時間．options: num_predict や temperature を変えるとき"""
        budget = min(self.timeout_s, timeout_s or self.timeout_s)
        deadline = time.monotonic() + budget
        self.require_gpu(timeout=min(0.5, budget))
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('GPU 確認中に発話期限を超過')
        r = requests.post(f'{self.url}/api/generate', json={
            'model': self.model, 'system': self.system_prompt if system is None else system, 'prompt': prompt,
            'images': [image_b64], 'stream': False, 'keep_alive': self.keep_alive,
            'options': dict(self.options, **options),
        }, timeout=remaining)
        r.raise_for_status()
        return r.json().get('response', '')

class Voicevox:
    def __init__(self, url, speaker=3, speed=1.1, pitch=0.05,
                 intonation=1.5, timeout_s=15.0, cache_dir='~/.cache/chair_voice'):
        self.url = url.rstrip('/')
        self.speaker = character_voice.SPEAKER
        self.scales = {
            'speedScale': character_voice.SPEED,
            'pitchScale': character_voice.PITCH,
            'intonationScale': character_voice.INTONATION
        }
        self.timeout_s = timeout_s
        self.cache = {}
        self.cache_dir = os.path.expanduser(cache_dir)
        self.lock = threading.Lock()

    def _file(self, text):
        key = hashlib.sha1(f'{_VOICE_ID}\n{self.speaker}\n{text}'.encode()).hexdigest()
        return os.path.join(self.cache_dir, key + '.wav')

    def load(self, text: str) -> bool:
        """前に作ってとってある音声があれば読む（VOICEVOX を使わない）"""
        with self.lock:
            if text in self.cache:
                return True
        try:
            with open(self._file(text), 'rb') as f:
                wav = f.read()
        except OSError:
            return False
        if not wav.startswith(b'RIFF'):
            return False
        with self.lock:
            self.cache[text] = wav
        return True

    def save(self, text: str):
        """作った音声をファイルにとっておく（次に起動したとき作り直さない）"""
        wav = self.synth(text)
        path = self._file(text)
        tmp = f'{path}.{os.getpid()}.tmp'
        try:
            os.makedirs(self.cache_dir, exist_ok=True)
            with open(tmp, 'wb') as f:
                f.write(wav)
            os.replace(tmp, path)
        except OSError:
            pass  # とっておけなくても，しゃべるのには困らない

    def synth(self, text: str) -> bytes:
        """セリフ → WAV → キャラクターボイス加工"""

        with self.lock:
            if text in self.cache:
                return self.cache[text]

        q = requests.post(
            f'{self.url}/audio_query',
            params={'text': text, 'speaker': self.speaker},
            timeout=self.timeout_s
        )
        q.raise_for_status()

        query = q.json()

        # 独自の音声設定を適用
        query = character_voice.adjust_query(query)

        r = requests.post(
            f'{self.url}/synthesis',
            params={'speaker': self.speaker},
            json=query,
            timeout=self.timeout_s
        )
        r.raise_for_status()

        # 合成した音声を加工
        wav = character_voice.process_voice(r.content)

        with self.lock:
            if len(self.cache) > 200:
                self.cache.clear()
            self.cache[text] = wav

        return wav

# WSLg の paplay が音声の途中で正常終了する場合があるため，
# Windows ランチャーでは WAV を標準入力から Windows に渡す．
_WINDOWS_PLAYER = [
    'powershell.exe', '-NoProfile', '-NonInteractive', '-Command',
    "$ErrorActionPreference='Stop'; $m=New-Object IO.MemoryStream; "
    "[Console]::OpenStandardInput().CopyTo($m); $m.Position=0; "
    "$p=New-Object System.Media.SoundPlayer; $p.Stream=$m; $p.PlaySync()",
]


def find_player(cmd: str = '') -> list:
    """WAV を鳴らすコマンド．指定がなければ paplay（PulseAudio・PipeWire・WSLg），なければ aplay"""
    if cmd:
        return cmd.split()
    if os.getenv('CHAIR_WINDOWS_AUDIO') == '1' and shutil.which('powershell.exe'):
        return _WINDOWS_PLAYER.copy()
    for c in (['paplay'], ['aplay', '-q']):
        if shutil.which(c[0]):
            return c
    raise RuntimeError('音を鳴らすコマンドがない（pulseaudio-utils か alsa-utils を入れる）')


class Player:
    """WAV を鳴らす．start で鳴らし始め，wait で終わるまで待ち，stop で止める"""

    def __init__(self, cmd: list):
        self.cmd = cmd
        self.proc = None
        self.path = None

    def start(self, wav: bytes):
        self.wait()
        if self.cmd == _WINDOWS_PLAYER:
            with tempfile.TemporaryFile() as audio:
                audio.write(wav)
                audio.seek(0)
                self.proc = subprocess.Popen(self.cmd, stdin=audio, stdout=subprocess.DEVNULL,
                                             stderr=subprocess.PIPE)
            return
        fd, self.path = tempfile.mkstemp(suffix='.wav', prefix='chair_voice_')
        with os.fdopen(fd, 'wb') as f:
            f.write(wav)
        self.proc = subprocess.Popen(self.cmd + [self.path], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)

    def wait(self) -> str:
        """終わるまで待つ．失敗したらエラーの文を返す"""
        err = ''
        if self.proc is not None:
            _, stderr = self.proc.communicate()
            if self.proc.returncode not in (0, -15):
                err = (stderr or b'').decode(errors='replace').strip() or f'終了コード {self.proc.returncode}'
            self.proc = None
        if self.path:
            try:
                os.remove(self.path)
            except OSError:
                pass
            self.path = None
        return err

    def interrupt(self):
        """鳴っている音を止める（別のスレッドから呼んでよい．後始末は鳴らしているスレッドの wait がする）"""
        proc = self.proc
        if proc is not None and proc.poll() is None:
            proc.terminate()

    def stop(self):
        self.interrupt()
        self.wait()
