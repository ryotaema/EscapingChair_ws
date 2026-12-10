"""椅子がしゃべるノード．behavior の煽りの合図（voice/taunt）を受けて，セリフを作って鳴らす．

  入力   voice/taunt（TauntEvent）              いつ何を言うか（behavior が出す）
         front_camera/image_raw/compressed      カメラの画像（perception と同じカメラを，トピックでもらう）
         perception/detections                  人の枠（あれば，対象の人だけ切り抜いてモデルに見せる）
  出力   音（paplay か aplay），voice/said（String．言ったセリフ）

種類ごとに言うことは voice.yaml で決める（core.py の説明）．逃げ切ったとき（escaped）は
「あー危なかったぁ！」を先に鳴らしながら，画像を Ollama（Qwen2.5-VL）に見せて，その人に合わせた煽りを作る．
しゃべっている間に来た合図は捨てる．ただし「座られた」（robot_lost）は，言いかけをやめてそちらを言う．
"""
import base64
import json
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from chair_interfaces.msg import PersonDetections, TauntEvent
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .clients import Ollama, Player, Voicevox, decode_jpeg, find_player, prepare_image
from .core import (KIND_ROBOT_LOST, KINDS, Planner, VoiceConfig, choose_feature, clean_line, crop_box,
                   head_from_english, held_from_english, is_broken, normalize_top, parse_words)


class VoiceNode(Node):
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
        self.image_size = p('image_size', 512).value
        self.crop_margin = p('crop_margin', 0.25).value
        self.image_max_age_s = p('image_max_age_s', 1.0).value
        self.event_max_age_s = p('event_max_age_s', 3.0).value
        self.broken = 0          # モデルの出力が続けて壊れた回数
        self.reloading = False
        self.save_dir = os.path.expanduser(p('save_dir', '').value)
        system_prompt = text('system_prompt')
        if not system_prompt:
            self.get_logger().warn('system_prompt が空（voice.yaml を読んでいない？）')
        self.ollama = Ollama(p('ollama_url', 'http://localhost:11434').value, p('model', 'qwen2.5vl:3b').value,
                             system_prompt, keep_alive=p('keep_alive', '30m').value,
                             num_ctx=p('num_ctx', 4096).value, num_predict=p('num_predict', 48).value,
                             temperature=p('temperature', 0.7).value, timeout_s=p('ollama_timeout_s', 15.0).value)
        self.voicevox = Voicevox(p('voicevox_url', 'http://localhost:50021').value, speaker=p('speaker', 3).value,
                                 speed=p('speed', 1.1).value, pitch=p('pitch', 0.05).value,
                                 intonation=p('intonation', 1.5).value)
        self.player = Player(find_player(p('player', '').value))

        self.lock = threading.Condition()
        self.pending = None      # (kind, 受け取った時刻)
        self.busy = False
        self.cancel = False
        self.image = None        # (jpeg, 受け取った時刻)
        self.dets = None         # (PersonDetections, 受け取った時刻)
        self.said_pub = self.create_publisher(String, 'voice/said', 10)
        self.create_subscription(TauntEvent, 'voice/taunt', self._on_taunt, 10)
        self.create_subscription(CompressedImage, p('image_topic', 'front_camera/image_raw/compressed').value,
                                 lambda m: setattr(self, 'image', (bytes(m.data), time.monotonic())),
                                 qos_profile_sensor_data)
        self.create_subscription(PersonDetections, 'perception/detections',
                                 lambda m: setattr(self, 'dets', (m, time.monotonic())), 10)
        threading.Thread(target=self._prepare, daemon=True).start()
        threading.Thread(target=self._worker, daemon=True).start()
        self.get_logger().info(f'Ollama {self.ollama.url}（{self.ollama.model}），VOICEVOX {self.voicevox.url}，'
                               f'再生 {" ".join(self.player.cmd)}，画像を見る: {self.use_vlm}')

    # ---- 起動時の準備 ----
    def _prepare(self):
        cfg = self.planner.cfg
        fixed = {s for s in cfg.first_line.values() if s} | {s for v in cfg.lines.values() for s in v if s}
        t = time.monotonic()
        try:
            for s in fixed:
                self.voicevox.synth(s)
            self.get_logger().info(f'決まったセリフ {len(fixed)} 個の音声を作った（{time.monotonic() - t:.1f} 秒）')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'VOICEVOX につながらない（{self.voicevox.url}）: {e}')
        if self.use_vlm and any(cfg.vlm_prompt.values()):
            t = time.monotonic()
            try:
                self.ollama.warm_up()
                self.get_logger().info(f'{self.ollama.model} を読み込んだ（{time.monotonic() - t:.1f} 秒）')
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'Ollama につながらない（{self.ollama.url}）: {e}')

    # ---- 合図 ----
    def _on_taunt(self, msg: TauntEvent):
        name = KINDS.get(msg.kind, f'不明 {msg.kind}')
        with self.lock:
            if self.busy and msg.kind != KIND_ROBOT_LOST:
                self.get_logger().info(f'合図 {name}: しゃべっている途中なので言わない')
                return
            if self.busy:
                self.cancel = True
                self.player.interrupt()
            self.pending = (msg.kind, time.monotonic())
            self.lock.notify()

    def _worker(self):
        while rclpy.ok():
            with self.lock:
                while self.pending is None:
                    self.lock.wait()
                kind, t = self.pending
                self.pending, self.busy, self.cancel = None, True, False
            try:
                if time.monotonic() - t <= self.event_max_age_s:
                    self._speak(kind, t)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'しゃべれなかった: {e}')
            finally:
                self.player.stop()
                with self.lock:
                    self.busy = False

    # ---- しゃべる ----
    def _say(self, text):
        """前のセリフが終わってから鳴らし始める（終わるのは待たない）"""
        wav = self.voicevox.synth(text)
        self._report(self.player.wait())
        if self.cancel:
            return
        self.player.start(wav)
        self.said_pub.publish(String(data=text))
        self.get_logger().info(f'椅子「{text}」')

    def _report(self, err):
        if err:
            self.get_logger().error(f'音を鳴らせない: {err}')

    def _speak(self, kind, t0):
        plan = self.planner.plan(kind)
        if plan.first_line:
            self._say(plan.first_line)
        text = ''
        looks = plan.templates if self.vlm_mode == 'feature' else bool(plan.vlm_prompt)
        if looks and self.use_vlm and not self.reloading:
            text = self._look_and_think(plan)
        text = text or plan.fallback
        if text and not self.cancel:
            self._say(text)
        self._report(self.player.wait())
        self.get_logger().info(f'{plan.kind}: 合図から言い終わるまで {time.monotonic() - t0:.1f} 秒')

    def _look_and_think(self, plan) -> str:
        image = self.image
        now = time.monotonic()
        if image is None or now - image[1] > self.image_max_age_s:
            self.get_logger().warn('カメラの画像が来ていないので，決まったセリフにする')
            return ''
        t = time.monotonic()
        try:
            img = decode_jpeg(image[0])
            box = self._target_box(img.shape[1], img.shape[0])
            shown = prepare_image(img, box, self.image_size)
            if self.vlm_mode == 'feature':  # 特徴だけを答えさせる（system は使わない．短く，temperature 0 で毎回同じ答えに）
                raw = self.ollama.generate(self.feature_prompt, shown, system='', num_predict=16, temperature=0.0)
                raw_held = raw_head = ''
                if self.held_prompt:  # 2 回目からは同じ画像なので，画像の処理が使い回されて速い
                    raw_held = self.ollama.generate(self.held_prompt, shown, system='', num_predict=8, temperature=0.0)
                if self.head_prompt:
                    raw_head = self.ollama.generate(self.head_prompt, shown, system='', num_predict=10, temperature=0.0)
            else:
                raw = self.ollama.generate(plan.vlm_prompt, shown)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Ollama で作れなかったので，決まったセリフにする: {e}')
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
                               f'{"人だけ切り抜き" if box else "画像全体"}，出力「{raw.strip()}」')
        if self.save_dir:
            self._save(plan.kind, img, shown, box, sec, raw, text)
        self.broken = self.broken + 1 if broken else 0
        if self.broken >= 2 and not self.reloading:
            self.reloading = True
            self.get_logger().warn('モデルの出力が続けて壊れたので，読み込み直す（その間は決まったセリフ）')
            threading.Thread(target=self._reload, daemon=True).start()
        return text

    def _reload(self):
        t = time.monotonic()
        try:
            self.ollama.unload()
            self.ollama.warm_up()
            self.get_logger().info(f'{self.ollama.model} を読み込み直した（{time.monotonic() - t:.1f} 秒）')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'読み込み直せない: {e}')
        finally:
            self.broken = 0
            self.reloading = False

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

    def _target_box(self, w, h):
        """perception が選んだ対象の人の枠（画像の大きさに合わせる）．なければ None（画像全体を見せる）"""
        self.target_id = None
        dets = self.dets
        if dets is None or time.monotonic() - dets[1] > self.image_max_age_s:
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
