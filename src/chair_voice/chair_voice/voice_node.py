"""椅子がしゃべるノード．behavior の煽りの合図（voice/taunt）を受けて，セリフを作って鳴らす．

  入力   voice/taunt（TauntEvent）              いつ何を言うか（behavior が出す）
         front_camera/image_raw/compressed      カメラの画像（perception と同じカメラを，トピックでもらう）
         perception/detections                  人の枠（あれば，対象の人だけ切り抜いてモデルに見せる）
         behavior/state                         逃げ始めたときに画像をとっておく
  出力   音（paplay か aplay），voice/said（String．言ったセリフ）

種類ごとに言うことは voice.yaml で決める（core.py の説明）．逃げ切ったとき（escaped）は
実機の既定では骨格と画像から CPU で服の色を読み，作り置きの一言を鳴らす．
escape_color_template が空のときは先に一言鳴らしながら Ollama に問い合わせる．
画像は，逃げ始めたとき（behavior/state が ESCAPE になったとき）に，それまでの数秒から特徴がよく見える 1 枚を選んで
とっておき，逃げ終わってから見せる（逃げる処理と重ならないように．逃げ終わった後は人が遠いか，写っていない）．
think_timeout_s までに特徴が取れなければ，決まったセリフにする．
しゃべっている間に来た合図は捨てる．ただし「座られた」（robot_lost）は，言いかけをやめてそちらを言う．
"""
import base64
import json
import os
import threading
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from chair_interfaces.msg import PersonDetections, RobotState, TauntEvent
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .capture import Capture
from .shirt import COLORS, shirt_color
from .clients import Ollama, Player, Voicevox, decode_jpeg, find_player, prepare_image
from .core import (KIND_READY, KIND_ROBOT_LOST, KINDS, Plan, Planner, Snapshot, SnapshotKeeper, VoiceConfig,
                   choose_feature, clean_line,
                   crop_box, head_from_english, held_from_english, is_broken, look_score, normalize_top, parse_words)

SNAPSHOT_KINDS = ('escaped', 'failed_sit')    # 逃げ始めたときの画像を使う種類（ボタンは今の画像）
ESCAPE_NEAR = ('WATCH', 'WARY', 'ESCAPE')     # この間は音声の作り置きを休む（CPU を認識に使い，逃げるのを遅らせない）


class VoiceNode(Node):
    ollama_kinds = frozenset({'button', 'escaped', 'failed_sit'})   # voice.yaml の ollama_kinds がないとき
    early = None           # 逃げ始めに聞き始めた Ollama（_start_early）
    early_think_s = 0.0

    def __init__(self):
        super().__init__('voice')
        p = self.declare_parameter
        text = lambda name: self.declare_parameter(name, Parameter.Type.STRING).value or ''  # noqa: E731
        texts = lambda name: list(self.declare_parameter(name, Parameter.Type.STRING_ARRAY).value or [])  # noqa: E731
        cfg = VoiceConfig(max_chars=p('max_chars', 40).value)
        for k in KINDS.values():
            cfg.first_line[k] = text(f'first_line.{k}')
            cfg.vlm_prompt[k] = text(f'vlm_prompt.{k}')
            cfg.lines[k] = texts(f'lines.{k}')
            cfg.templates[k] = texts(f'templates.{k}')
            cfg.held_templates[k] = texts(f'held_templates.{k}')
            cfg.both_templates[k] = texts(f'both_templates.{k}')
        self.planner = Planner(cfg)
        self.vlm_mode = p('vlm_mode', 'feature').value
        if self.vlm_mode not in ('feature', 'line'):
            raise ValueError(f'vlm_mode は feature か line: {self.vlm_mode}')
        self.feature_prompt = text('feature_prompt')
        self.held_prompt = text('held_prompt')
        self.held_words = parse_words(texts('held_words'))
        self.head_prompt = text('head_prompt')
        self.head_words = parse_words(texts('head_words'))
        self.distinct_words = texts('distinct_words')
        self.both_ratio = p('both_ratio', 0.2).value
        self.last_choice = {}    # 人の番号（track_id）→ 前に呼んだもの（top / held / both）
        self.target_id = None
        self.use_vlm = p('use_vlm', True).value
        self.image_size = p('image_size', 336).value
        self.crop_margin = p('crop_margin', 0.25).value
        self.image_max_age_s = p('image_max_age_s', 1.0).value
        self.event_max_age_s = p('event_max_age_s', 3.0).value
        self.think_timeout_s = p('think_timeout_s', 6.0).value
        self.snapshot_max_age_s = p('snapshot_max_age_s', 15.0).value
        self.broken = 0          # モデルの出力が続けて壊れた回数
        self.reloading = False
        self.save_dir = os.path.expanduser(p('save_dir', '').value)
        system_prompt = text('system_prompt')
        if not system_prompt:
            self.get_logger().warn('system_prompt が空（voice.yaml を読んでいない？）')
        self.ollama = Ollama(p('ollama_url', 'http://localhost:11434').value, p('model', 'qwen2.5vl:3b').value,
                             system_prompt, keep_alive=p('keep_alive', '30m').value,
                             num_ctx=p('num_ctx', 4096).value, num_predict=p('num_predict', 32).value,
                             temperature=p('temperature', 0.7).value, timeout_s=p('ollama_timeout_s', 15.0).value)
        self.voicevox = Voicevox(p('voicevox_url', 'http://localhost:50021').value, speaker=p('speaker', 3).value,
                                 speed=p('speed', 1.1).value, pitch=p('pitch', 0.05).value,
                                 intonation=p('intonation', 1.5).value)
        self.player = Player(find_player(p('player', '').value))

        self.lock = threading.Condition()
        self.startup_line = p('startup_line', '起動したよ！').value
        self.startup_pending = p('announce_startup', False).value and bool(self.startup_line)
        self.active_kind = None
        self.pending = None      # (kind, 受け取った時刻, 接近番号)
        self.busy = False
        self.cancel = False
        self.thinking = False    # 画像をモデルに見せている間
        self.state = ''          # behavior の状態
        self.keeper = SnapshotKeeper(p('snapshot_keep_s', 8.0).value)
        self.snapshot = None     # (Snapshot, 逃げ始めた時刻)
        self.frames = deque(maxlen=30)  # (stamp, jpeg)．人の枠は少し遅れて届くので，同じ時刻の画像と組にする
        self.image = None        # (jpeg, 受け取った時刻)
        self.dets = None         # (PersonDetections, 受け取った時刻)
        self.said_pub = self.create_publisher(String, 'voice/said', 10)
        self.create_subscription(TauntEvent, 'voice/taunt', self._on_taunt, 10)
        self.once = p('once_per_escape', False).value
        self.color_template = p('escape_color_template', '').value if self.once and self.vlm_mode == 'feature' else ''
        self.single_prompt = text('single_prompt')
        # Ollama（GPU）で画像を見る種類．自動運転中に使うと認識と GPU を取り合い，次の逃げが遅れる
        self.ollama_kinds = set(texts('ollama_kinds')) or VoiceNode.ollama_kinds
        # 逃げ始めた瞬間に，近づいてくる間の画像で Ollama に聞き始める（逃げている間と確認の間は認識の結果で動かないので，
        # GPU を取り合っても逃げが遅れない）．この秒数（逃げ始めから）で締め切る．0 なら使わない
        self.early_think_s = p('early_think_s', 3.0).value
        self.early = None
        self.cycle = 0
        self.capture = None
        self.image_sub = None
        self.image_topic = p('image_topic', 'front_camera/image_raw/compressed').value
        if self.use_vlm:
            self.create_subscription(PersonDetections, 'perception/detections', self._on_dets, 10)
            if not self.once:
                self._images(True)
        self.create_subscription(RobotState, 'behavior/state', self._on_state, 10)
        self.get_logger().info(f'once_per_escape={self.once}，Ollama で画像を見る種類: {sorted(self.ollama_kinds)}')
        # 準備中は音声ワーカーから同じモデルへの要求を重ねない。
        if self.use_vlm and (self.vlm_mode == 'feature' or any(cfg.vlm_prompt.values())):
            self.reloading = True
            threading.Thread(target=self._warm_up, daemon=True).start()
            self.create_timer(30.0, self._check_recovery)
        threading.Thread(target=self._prepare, daemon=True).start()
        threading.Thread(target=self._worker, daemon=True).start()
        self.get_logger().info(f'Ollama {self.ollama.url}（{self.ollama.model}），VOICEVOX {self.voicevox.url}，'
                               f'再生 {" ".join(self.player.cmd)}，画像を見る: {self.use_vlm}')

    # ---- 起動時の準備 ----
    def _prepare(self):
        cfg = self.planner.cfg
        fixed = list(dict.fromkeys(cfg.lines.get('ready', []) + [s for s in cfg.first_line.values() if s] +
                                   [s for v in cfg.lines.values() for s in v if s]))
        t = time.monotonic()
        try:
            todo = [s for s in fixed if not self.voicevox.load(s)]
            for s in todo:
                while self.state in ESCAPE_NEAR and rclpy.ok():
                    time.sleep(0.2)
                self.voicevox.save(s)
            self.get_logger().info(f'決まったセリフ {len(fixed)} 個の音声を用意した（新しく作ったのは {len(todo)} 個．'
                                   f'{time.monotonic() - t:.1f} 秒）')
            if self.use_vlm and self.color_template:
                for color in COLORS:
                    line = self.color_template.replace('{f}', color)
                    if self.voicevox.load(line):
                        continue
                    while self.state != 'MANUAL' and rclpy.ok():
                        time.sleep(.2)
                    if not rclpy.ok():
                        return
                    self.voicevox.save(line)
                self.get_logger().info('服の色ごとの音声を用意した')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'VOICEVOX につながらない（{self.voicevox.url}）: {e}')

    def _check_recovery(self):
        # ROS コールバックでは通信しない。AUTO 中は画像送信直前の確認だけ行う。
        with self.lock:
            if self.state != 'MANUAL' or self.busy or self.reloading or self.thinking:
                return
        threading.Thread(target=self._recover_gpu, daemon=True).start()

    def _recover_gpu(self):
        try:
            status = self.ollama.gpu_status()
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Ollama の復旧確認を延期: {e}')
            return
        if status not in ('missing', 'partial'):
            return
        with self.lock:
            if self.state != 'MANUAL' or self.busy or self.reloading or self.thinking:
                return
            self.reloading = True
        self._warm_up(reload_model=status == 'partial')

    def _warm_up(self, reload_model=False):
        t = time.monotonic()
        try:
            if reload_model:
                self.ollama.unload()
            prompt = self.single_prompt if self.once else self.feature_prompt
            self.ollama.warm_up(image_size=self.image_size,
                                feature_prompt=prompt if self.vlm_mode == 'feature' else '')
            self.get_logger().info(f'Ollama 準備完了 {self.ollama.model}（{time.monotonic() - t:.1f} 秒）')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Ollama 準備失敗（定型セリフを使用）: {e}')
        finally:
            self.broken = 0
            self.reloading = False

    # ---- 画像をとっておく ----
    def _continuous_image(self, m):
        jpeg = bytes(m.data)
        self.image = (jpeg, time.monotonic())
        self.frames.append(((m.header.stamp.sec, m.header.stamp.nanosec), jpeg))

    def _continuous_dets(self, m):
        now = time.monotonic()
        self.dets = (m, now)
        if not self.use_vlm or not 0 <= m.target_index < len(m.people) or not m.image_width or not m.image_height:
            return
        stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
        jpeg = next((j for s, j in reversed(self.frames) if s == stamp), None)
        if jpeg is None:
            return
        d = m.people[m.target_index]
        size = (m.image_width, m.image_height)
        self.keeper.add(Snapshot(now, jpeg, (d.bbox_x_min, d.bbox_y_min, d.bbox_x_max, d.bbox_y_max), size, d.track_id,
                                 look_score(d.keypoints[0::2], d.keypoints[1::2], d.scores, *size)))

    def _continuous_state(self, m):
        before, self.state = self.state, m.state
        if m.state != 'ESCAPE' or before == 'ESCAPE':
            return
        now = time.monotonic()
        dets, target = self.dets, None
        if dets and now - dets[1] <= self.image_max_age_s and 0 <= dets[0].target_index < len(dets[0].people):
            target = dets[0].people[dets[0].target_index].track_id
        best = self.keeper.best(now, target)
        self.snapshot = (best, now) if best else None
        with self.lock:
            if self.thinking:  # また逃げ始めた → 前の人のセリフを考えるのはやめる
                self.cancel = True

    # ---- 合図 ----
    def _images(self, enabled):
        if enabled and self.image_sub is None:
            self.image_sub = self.create_subscription(
                CompressedImage, self.image_topic, self._on_image, qos_profile_sensor_data)
        elif not enabled and self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None

    def _on_state(self, msg):
        if not self.once or not self.use_vlm:
            return self._continuous_state(msg)
        with self.lock:
            if self.state == msg.state:
                return
            prev, self.state = self.state, msg.state
            if self.thinking and self.state in ('WARY', 'ESCAPE'):
                self.cancel = True
            if self.state == 'WARY' or (self.state == 'ESCAPE' and prev != 'WARY'):
                self.cycle += 1
                self.capture = Capture()
                self._images(True)
            elif self.state == 'ESCAPE' and self.capture and self.capture.best:
                # 接近時の画像があれば、後退中はもう画像を要求しない。
                self._images(False)
            elif self.state not in ('WARY', 'ESCAPE'):
                self._images(False)
                if self.state != 'OBSERVE' or prev != 'ESCAPE':
                    self.capture = None
            if self.state == 'ESCAPE' and prev != 'ESCAPE':
                self._start_early(self.cycle)
            self.lock.notify_all()

    # ---- 逃げ始めに Ollama に聞く ----
    def _start_early(self, cycle):
        """lock の中で呼ぶ．答えは self.early に入る（cycle が変わったら使わない）"""
        if not (self.once and self.use_vlm and self.vlm_mode == 'feature' and self.early_think_s > 0
                and 'escaped' in self.ollama_kinds):
            return
        if self.reloading:
            self.get_logger().info('逃げ始めの Ollama：準備中のため使わない')
            return
        t0 = time.monotonic()
        early = {'cycle': cycle, 'out': {'calls': 0, 'top': '', 'held': '', 'head': '', 'error': None, 'stop': False},
                 'done': threading.Event(), 't0': t0, 'deadline': t0 + self.early_think_s, 'which': ''}
        self.early = early
        threading.Thread(target=self._early_ask, args=(early,), daemon=True).start()

    def _early_ask(self, early):
        out = early['out']
        try:
            best = None
            while time.monotonic() < early['t0'] + 0.8:  # 逃げ始めに画像がまだなければ少し待つ（近づいてくる間の画像が普通はある）
                with self.lock:
                    if self.cycle != early['cycle']:
                        return
                    best = self.capture.best if self.capture else None
                if best:
                    break
                time.sleep(0.05)
            if not best:
                out['error'] = '近づいてくる間の画像がない'
                return
            image, dets = best
            img = decode_jpeg(image[0])
            box = self._target_box(img.shape[1], img.shape[0], dets, True)
            shown = prepare_image(img, box, self.image_size)
            plan = Plan(kind='escaped', vlm_prompt=self.planner.cfg.vlm_prompt.get('escaped', ''))
            self._ask(plan, shown, early['deadline'], out)
        except Exception as e:  # noqa: BLE001
            out['error'] = e
        finally:
            early['done'].set()

    def _early_line(self, kind, cycle, wait):
        """逃げ始めに聞いた答えで kind の型を埋める．なければ ''"""
        early = self.early
        if not early or early['cycle'] != cycle:
            return ''
        if wait:
            early['done'].wait(max(0.0, early['deadline'] - time.monotonic()))
        out = early['out']
        if not early['done'].is_set() or not (out['top'] or out['held'] or out['head']):
            if wait:
                why = out['error'] or f'逃げ始めから {self.early_think_s:.0f} 秒で間に合わなかった'
                self.get_logger().info(f'{kind} 逃げ始めの Ollama={out["calls"]} 回：使えない（{why}）')
            return ''
        text = self._fill(kind, normalize_top(out['top']), held_from_english(out['held'], self.held_words),
                          head_from_english(out['head'], self.head_words))
        self.get_logger().info(f'{kind} 逃げ始めの Ollama={out["calls"]} 回 → 逃げ始めから '
                               f'{time.monotonic() - early["t0"]:.1f} 秒で「{text}」')
        return text

    def _on_dets(self, msg):
        if not self.once:
            return self._continuous_dets(msg)
        self.dets = (msg, time.monotonic())
        if self.capture is not None:
            self._candidate(msg, False)

    def _on_image(self, msg):
        if not self.once:
            return self._continuous_image(msg)
        if self.capture is not None and self.state in ('WARY', 'ESCAPE'):
            self._candidate(msg, True)
        else:
            with self.lock:
                self.image = (bytes(msg.data), time.monotonic())
                if self.once:
                    self._images(False)
                    self.lock.notify_all()

    def _candidate(self, msg, image):
        with self.lock:
            if self.capture is None or self.state not in ('WARY', 'ESCAPE'):
                return
            self.capture.add(msg, image, time.monotonic(), self.image_max_age_s)
            if self.capture.count >= 5 or (self.state == 'ESCAPE' and self.capture.best):
                self._images(False)

    def _snapshot(self, kind, cycle):
        # taunt と state は別トピック。順序が逆でも音声ワーカーだけが待つ。
        with self.lock:
            if kind == 'button':
                if self.state in ('WARY', 'ESCAPE'):
                    return None
                self.lock.wait_for(lambda: self.image is not None or cycle != self.cycle, timeout=1)
                if cycle == self.cycle and self.image:
                    return self.image, self.dets
                return None
            if kind != 'escaped':
                return None
            self.lock.wait_for(lambda: self.state != 'ESCAPE' or cycle != self.cycle, timeout=.5)
            if cycle != self.cycle or self.state != 'OBSERVE' or self.capture is None:
                return None
            capture, self.capture = self.capture, None
            self.get_logger().info(f'後退 #{cycle} 候補 {capture.count} 枚')
            return capture.best

    def _on_taunt(self, msg: TauntEvent):
        name = KINDS.get(msg.kind, f'不明 {msg.kind}')
        with self.lock:
            # AUTO 開始は通常の発話より優先し、着席の合図はさらに優先する。
            if self.pending and self.pending[0] in (KIND_READY, KIND_ROBOT_LOST) and msg.kind != KIND_ROBOT_LOST:
                return
            # 操作案内は再生中のセリフを止めず、直近の一件だけ待たせる。
            if (self.busy and (name.startswith('pad_') or name == 'round_empty')
                    and self.active_kind != KIND_ROBOT_LOST):
                self.pending = (msg.kind, time.monotonic(), self.cycle)
                self.lock.notify()
                return
            if self.busy and msg.kind != KIND_ROBOT_LOST and (
                    msg.kind != KIND_READY or self.active_kind == KIND_ROBOT_LOST):
                self.get_logger().info(f'合図 {name}: しゃべっている途中なので言わない')
                return
            if self.busy:
                self.cancel = True
                self.player.interrupt()
            if self.once and self.use_vlm and KINDS.get(msg.kind) == 'button' and self.state not in ('WARY', 'ESCAPE'):
                self.image = None
                self._images(True)
            self.pending = (msg.kind, time.monotonic(), self.cycle)
            self.lock.notify()

    def _worker(self):
        while rclpy.ok():
            with self.lock:
                while not self.startup_pending and self.pending is None:
                    self.lock.wait()
                kind, t, cycle = self.pending or (None, time.monotonic(), self.cycle)
                self.startup_pending = False
                self.active_kind = kind
                self.pending, self.busy, self.cancel = None, True, False
            try:
                if kind is None:
                    if not self.voicevox.load(self.startup_line):
                        self.voicevox.save(self.startup_line)
                    self._say(self.startup_line, cycle)
                    self._report(self.player.wait())
                elif time.monotonic() - t <= self.event_max_age_s:
                    self._speak(kind, t, cycle)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'しゃべれなかった: {e}')
            finally:
                self.player.stop()
                with self.lock:
                    self.busy = False
                    self.active_kind = None

    # ---- しゃべる ----
    def _say(self, text, cycle):
        """前のセリフが終わってから鳴らし始める（終わるのは待たない）"""
        wav = self.voicevox.synth(text)
        self._report(self.player.wait())
        if self.cancel or (self.once and cycle != self.cycle):
            return
        self.player.start(wav)
        self.said_pub.publish(String(data=text))
        self.get_logger().info(f'椅子「{text}」')

    def _report(self, err):
        if err:
            self.get_logger().error(f'音を鳴らせない: {err}')

    def _color_line(self, snapshot):
        if not snapshot:
            return ''
        image, dets = snapshot
        try:
            color = shirt_color(decode_jpeg(image[0]), dets[0])
            if color:
                line = self.color_template.replace('{f}', color)
                if self.voicevox.load(line):
                    return line
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'服の色を取得できません: {e}')
        return ''

    def _speak(self, kind, t0, cycle):
        plan = self.planner.plan(kind)
        snapshot = self._snapshot(plan.kind, cycle) if self.once and self.use_vlm else None
        if self.once and cycle != self.cycle:
            return
        early = self.early if self.early and self.early['cycle'] == cycle else None
        if plan.kind == 'escaped' and self.use_vlm and (self.color_template or early):
            text = ''
            if early:
                if plan.first_line:
                    self._say(plan.first_line, cycle)
                text = self._early_line('escaped', cycle, True)
            if not text and self.color_template:
                text = self._color_line(snapshot)
                self.get_logger().info(f'escaped Ollama=0 回（{"服の色" if text else "定型セリフ"}）')
            text = text or plan.fallback or ('' if early else plan.first_line)
            if text and not self.cancel and cycle == self.cycle:
                self._say(text, cycle)
                self._report(self.player.wait())
            self.get_logger().info(f'escaped: 合図から言い終わるまで {time.monotonic() - t0:.1f} 秒')
            return
        if plan.first_line:
            self._say(plan.first_line, cycle)
        text = self._early_line(plan.kind, cycle, False) if plan.kind == 'failed_sit' and plan.templates else ''
        looks = (plan.templates and not text) if self.vlm_mode == 'feature' else bool(plan.vlm_prompt)
        if text:
            pass
        elif looks and self.use_vlm and plan.kind not in self.ollama_kinds:
            self.get_logger().info(f'{plan.kind} Ollama=0 回（ollama_kinds にないので定型セリフ）')
        elif looks and self.use_vlm:
            if self.reloading:
                self.get_logger().info(f'{plan.kind} Ollama=0 回（準備中のため定型セリフ）')
            elif not self.once or snapshot:
                text = self._look_and_think(plan, snapshot, cycle)
            else:
                self.get_logger().info(f'{plan.kind} once=True Ollama=0 回（定型セリフ）')
        if self.once and cycle != self.cycle:
            return
        text = text or plan.fallback
        if text and not self.cancel:
            self._say(text, cycle)
        self._report(self.player.wait())
        self.get_logger().info(f'{plan.kind}: 合図から言い終わるまで {time.monotonic() - t0:.1f} 秒')

    def _pick_image(self, kind):
        """モデルに見せる画像 → (画像, 人の枠, 何の画像か)．なければ None"""
        now = time.monotonic()
        if kind in SNAPSHOT_KINDS and self.snapshot and now - self.snapshot[1] <= self.snapshot_max_age_s:
            s, t = self.snapshot
            img = decode_jpeg(s.jpeg)
            h, w = img.shape[:2]
            sx, sy = w / s.size[0], h / s.size[1]
            self.target_id = s.track_id
            box = crop_box((s.box[0] * sx, s.box[1] * sy, s.box[2] * sx, s.box[3] * sy), w, h, self.crop_margin)
            return img, box, f'逃げ始める {t - s.t:.1f} 秒前の画像（見えている点 {s.score}/7）'
        image = self.image
        if image is None or now - image[1] > self.image_max_age_s:
            return None
        img = decode_jpeg(image[0])
        return img, self._target_box(img.shape[1], img.shape[0], self.dets, False), '今の画像'

    def _ask(self, plan, shown, deadline, out):
        """モデルに聞く（別のスレッド）．答えは取れた順に out に入れる"""
        def ask(key, prompt, **kw):
            left = deadline - time.monotonic()
            if left > 0.05 and not out['stop']:
                out['calls'] += 1
                out[key] = self.ollama.generate(prompt, shown, timeout_s=left, **kw)
        try:
            if self.once and self.vlm_mode == 'feature':
                ask('answer', self.single_prompt, system='', temperature=0.0)
                answer = out.get('answer', '')
                data = json.loads(answer[answer.index('{'):answer.rindex('}') + 1])
                for key in ('top', 'held', 'head'):
                    value = data.get(key) or ''
                    if not isinstance(value, str):
                        raise ValueError(key)
                    out[key] = value
            elif self.vlm_mode == 'feature':  # 特徴だけを答えさせる（system は使わない．短く，temperature 0 で毎回同じ答えに）
                ask('top', self.feature_prompt, system='', num_predict=16, temperature=0.0)
                if self.held_prompt:  # 2 回目からは同じ画像なので，画像の処理が使い回されて速い
                    ask('held', self.held_prompt, system='', num_predict=8, temperature=0.0)
                if self.head_prompt:
                    ask('head', self.head_prompt, system='', num_predict=10, temperature=0.0)
            else:
                ask('top', plan.vlm_prompt)
        except Exception as e:  # noqa: BLE001
            out['error'] = e

    def _look_and_think(self, plan, snapshot, cycle) -> str:
        t = time.monotonic()
        try:
            if snapshot:
                image, dets = snapshot
                img = decode_jpeg(image[0])
                box = self._target_box(img.shape[1], img.shape[0], dets, True)
                picked = img, box, '選択画像'
            else:
                picked = self._pick_image(plan.kind)
            if picked is None:
                self.get_logger().warn('カメラの画像が来ていないので，決まったセリフにする')
                return ''
            img, box, which = picked
            shown = prepare_image(img, box, self.image_size)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'画像を用意できないので，決まったセリフにする: {e}')
            return ''
        out = {'calls': 0, 'top': '', 'held': '', 'head': '', 'error': None, 'stop': False}
        deadline = t + self.think_timeout_s
        th = threading.Thread(target=self._ask, args=(plan, shown, deadline, out), daemon=True)
        with self.lock:
            if self.cancel or (self.once and (cycle != self.cycle or self.state in ('WARY', 'ESCAPE'))):
                return ''
            self.thinking = True
        th.start()
        while th.is_alive() and not self.cancel and time.monotonic() < deadline:
            th.join(0.05)
        with self.lock:
            self.thinking = False
        out['stop'] = True
        if self.cancel:
            return ''
        raw, raw_held, raw_head = out['top'], out['held'], out['head']
        self.get_logger().info(f'{plan.kind} once={self.once} Ollama={out["calls"]} 回 {time.monotonic()-t:.2f} 秒')
        if not (raw or raw_held or raw_head):  # 上着だけでも取れていれば使う
            late = time.monotonic() >= deadline
            self.get_logger().warn(f'{self.think_timeout_s:.0f} 秒で間に合わなかったので，決まったセリフにする' if late else
                                   f'Ollama で作れなかったので，決まったセリフにする: {out["error"]}')
            return ''
        if self.once and cycle != self.cycle:
            return ''
        sec = time.monotonic() - t
        broken = is_broken(raw)
        if self.vlm_mode == 'feature':
            text = self._fill(plan.kind, normalize_top(raw), held_from_english(raw_held, self.held_words),
                              head_from_english(raw_head, self.head_words))
            raw = ' / '.join(x.strip() for x in (raw, raw_held, raw_head) if x)
        else:
            text = clean_line(raw, self.planner.cfg.max_chars)
        self.get_logger().info(f'{self.ollama.model}: {sec:.1f} 秒，'
                               f'{which}，{"人だけ切り抜き" if box else "画像全体"}，出力「{raw.strip()}」')
        if self.save_dir:
            self._save(plan.kind, img, shown, box, sec, raw, text)
        self.broken = self.broken + 1 if broken else 0
        if self.broken >= 2 and not self.reloading:
            self.reloading = True
            self.get_logger().warn('モデルの出力が続けて壊れたので，読み込み直す（その間は決まったセリフ）')
            threading.Thread(target=self._warm_up, args=(True,), daemon=True).start()
        return text

    def _save(self, kind, img, shown_b64, box, sec, raw, text):
        """モデルに見せた画像と出力を残す（save_dir．調整用）．index.jsonl に 1 回 1 行．
        カメラの画像全体（対象の人の枠を緑で描く）も _full.jpg で残す"""
        import cv2
        try:
            os.makedirs(self.save_dir, exist_ok=True)
            now = time.time()
            stem = time.strftime('%Y%m%d_%H%M%S', time.localtime(now)) + f'{int(now * 1000) % 1000:03d}_{kind}'
            name = stem + '.jpg'
            with open(os.path.join(self.save_dir, name), 'wb') as f:
                f.write(base64.b64decode(shown_b64))
            full = img.copy()
            if box:
                cv2.rectangle(full, box[:2], box[2:], (0, 255, 0), 3)
            cv2.imwrite(os.path.join(self.save_dir, stem + '_full.jpg'), full, [cv2.IMWRITE_JPEG_QUALITY, 80])
            with open(os.path.join(self.save_dir, 'index.jsonl'), 'a', encoding='utf-8') as f:
                f.write(json.dumps({'image': name, 'kind': kind, 'box': box, 'model_s': round(sec, 2),
                                    'raw': raw.strip(), 'said': text}, ensure_ascii=False) + '\n')
        except OSError as e:
            self.get_logger().warn(f'画像を残せない（{self.save_dir}）: {e}')

    def _fill(self, kind, top, held, head=''):
        """上着・持ち物・頭から選んで型に入れる．同じ人に続けて同じものを使わない"""
        last = self.last_choice.get(self.target_id, '') if self.target_id is not None else ''
        choice, f, h = choose_feature(top, held, self.distinct_words, last, self.both_ratio, self.planner.rng, head)
        text = ''
        if choice == 'both':
            text = self.planner.fill(kind, f, h)
            if not text:  # 両方の型がなければ上着だけ
                choice = 'top'
        if choice in ('top', 'head'):
            text = self.planner.fill(kind, top=f)
        elif choice == 'held':
            text = self.planner.fill(kind, held=f)
        if choice and self.target_id is not None:
            self.last_choice[self.target_id] = choice
        self.get_logger().info(f'特徴：上着「{top or "-"}」，持ち物「{held or "-"}」，頭「{head or "-"}」→ {choice or "なし"}')
        return text

    def _target_box(self, w, h, dets, captured):
        """perception が選んだ対象の人の枠（画像の大きさに合わせる）．なければ None（画像全体を見せる）"""
        self.target_id = None
        if dets is None or (not captured and time.monotonic() - dets[1] > self.image_max_age_s):
            return None
        msg = dets[0]
        if not 0 <= msg.target_index < len(msg.people):
            return None
        sx = w / msg.image_width if msg.image_width else 1.0
        sy = h / msg.image_height if msg.image_height else 1.0
        d = msg.people[msg.target_index]
        self.target_id = d.track_id
        return crop_box((d.bbox_x_min * sx, d.bbox_y_min * sy, d.bbox_x_max * sx, d.bbox_y_max * sy), w, h,
                        self.crop_margin)


def main(args=None):
    rclpy.init(args=args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.player.stop()
        node.destroy_node()
        rclpy.try_shutdown()
