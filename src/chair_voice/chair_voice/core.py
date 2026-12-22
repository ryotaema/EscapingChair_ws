"""しゃべる内容を決める部分．ROS にも Ollama・VOICEVOX にも依存しない（テストできるように）．

煽りの種類（TauntEvent.kind）ごとに，
  first_line  先にすぐ言う決まったセリフ（画像を見ている間の間を埋める．空なら言わない）
  templates   特徴を入れる型（{f} に「青いジャケット」などが入る）．vlm_mode: feature のとき，これがある種類だけ画像を見る
  vlm_prompt  画像を見てセリフを直接作らせる指示．vlm_mode: line のとき，これがある種類だけ画像を見る
  lines       決まったセリフの候補（画像を見ないとき，画像から作れなかったときに使う）

vlm_mode: feature（既定）は，モデルに目立つ特徴を「色＋名前」だけ答えさせ，型に入れる．
セリフを直接作らせる（line）と，指示の例文の特徴（マスク，ポニーテールなど）をまねて，見えていない特徴を言いやすい
（比べ方は tools/voice_eval）．
"""
import random
import re
from collections import deque
from dataclasses import dataclass, field

KINDS = {0: 'periodic', 1: 'feint', 2: 'failed_sit', 3: 'robot_lost', 4: 'escaped',
         5: 'greet', 6: 'bye', 7: 'thanks', 8: 'intro',   # 5〜8 は手で出す（R1 / RB を押しながら十字キー）
         9: 'button', 10: 'button_fixed',                 # 9・10 は十字キー右・左（自動運転のセリフとは別）
         11: 'ready',
         12: 'pad_lower',
         13: 'pad_loaded',
         14: 'pad_raise',
         15: 'pad_auto',
         16: 'pad_error',
         17: 'pad_stop',
         18: 'pad_busy',
         19: 'pad_keys',
         20: 'pad_empty',
         21: 'pad_up', 22: 'round_empty'}
KIND_ROBOT_LOST = 3
KIND_READY = 11

NO_PERSON = '人物なし'
_QUOTES = '「」『』"\'“”（）()'


@dataclass
class Plan:
    kind: str
    first_line: str = ''
    vlm_prompt: str = ''
    templates: bool = False   # 特徴を入れる型がある
    fallback: str = ''        # 画像から作れなかったときに言うセリフ（空なら黙る）


@dataclass
class VoiceConfig:
    first_line: dict = field(default_factory=dict)   # 種類 → セリフ
    vlm_prompt: dict = field(default_factory=dict)   # 種類 → 指示
    lines: dict = field(default_factory=dict)        # 種類 → セリフの候補
    templates: dict = field(default_factory=dict)    # 種類 → 特徴を入れる型（{f}）
    held_templates: dict = field(default_factory=dict)  # 種類 → 持ち物 {h} を入れる型（「そこの{h}持ってるやつ！」）
    both_templates: dict = field(default_factory=dict)  # 種類 → 上着 {f} と持ち物 {h} の両方を入れる型
    max_chars: int = 40


class Planner:
    def __init__(self, cfg: VoiceConfig, rng=None):
        self.cfg = cfg
        self.rng = rng or random.Random()
        self.last = {}

    def _choose(self, key, cands):
        cands = [s for s in cands if s.strip()]
        if len(cands) > 1:
            cands = [s for s in cands if s != self.last.get(key)] or cands
        if not cands:
            return ''
        s = self.rng.choice(cands)
        self.last[key] = s
        return s

    def pick(self, kind: str) -> str:
        """決まったセリフから 1 つ選ぶ（同じ種類で続けて同じものを選ばない）"""
        return self._choose(kind, self.cfg.lines.get(kind, []))

    def fill(self, kind: str, top: str = '', held: str = '') -> str:
        """特徴を型に入れる（型がなければ ''）．
        上着だけ → templates（{f}），持ち物だけ → held_templates（{h}．なければ templates に入れる），
        両方 → both_templates（{f} と {h}）"""
        if top and held:
            t = self._choose('b_' + kind, [s for s in self.cfg.both_templates.get(kind, [])
                                           if '{f}' in s and '{h}' in s])
            return t.replace('{f}', top).replace('{h}', held) if t else ''
        if held:
            t = self._choose('h_' + kind, [s for s in self.cfg.held_templates.get(kind, []) if '{h}' in s])
            if t:
                return t.replace('{h}', held)
        t = self._choose('t_' + kind, [s for s in self.cfg.templates.get(kind, []) if '{f}' in s])
        return t.replace('{f}', top or held) if t else ''

    def plan(self, kind_id: int) -> Plan:
        kind = KINDS.get(kind_id, '')
        return Plan(kind=kind, first_line=self.cfg.first_line.get(kind, ''),
                    vlm_prompt=self.cfg.vlm_prompt.get(kind, ''),
                    templates=any('{f}' in s for s in self.cfg.templates.get(kind, [])), fallback=self.pick(kind))


def is_broken(text: str) -> bool:
    """モデルの出力が壊れているか（「????…」「えええ…」のように少ない字の繰り返し）．
    Ollama の qwen2.5vl でときどき起き，続くことがある（読み込み直すと直る）"""
    s = ''.join((text or '').split())
    return len(s) >= 10 and len(set(s)) <= 3


def clean_line(text: str, max_chars: int = 40) -> str:
    """モデルの出力 → 読み上げるセリフ．人物がいない，空なら ''．長すぎたら最初の文の区切りで切る"""
    lines = [s.strip() for s in (text or '').splitlines() if s.strip()]
    if not lines:
        return ''
    s = lines[0]
    for label in ('椅子：', '椅子:', 'セリフ：', 'セリフ:'):
        if s.startswith(label):
            s = s[len(label):]
    s = s.strip().strip(_QUOTES).strip()
    if not s or NO_PERSON in s:
        return ''
    if is_broken(s):
        return ''
    if len(s) > max_chars:
        cut = max((s.rfind(c, 0, max_chars + 1) for c in '！？!?。．'), default=-1)
        s = s[:cut + 1] if cut >= 4 else s[:max_chars]
    return s


_ADJ = {'黒': '黒い', '白': '白い', '赤': '赤い', '青': '青い', '黄色': '黄色い', '黄': '黄色い', '茶色': '茶色い', '茶': '茶色い'}


def normalize_feature(text: str, max_chars: int = 12) -> str:
    """モデルが答えた特徴（「青いジャケット」のつもり）を呼びかけに使える形にする．使えなければ ''．
    「白＋タンクトップ」→「白いタンクトップ」，「青い帽子：Cubs」→「青い帽子」，「黒い帽子＋黒い帽子」→「黒い帽子」，
    英語だけ（「Red」）や長すぎるものは捨てる"""
    if not text or is_broken(text):
        return ''
    s = text.strip().splitlines()[0].strip().strip(_QUOTES + '。．、，.').strip()
    s = re.split(r'[：:（(／/]', s)[0].strip()
    parts = [p.strip() for p in re.split(r'[＋+、，,・と\s]', s) if p.strip()]
    if not parts:
        return ''
    if len(parts) >= 2 and parts[0] in _ADJ:          # 白＋タンクトップ
        s = _ADJ[parts[0]] + parts[1]
    elif len(parts) >= 2 and parts[0] in ('灰色', 'グレー', '紺', '緑', 'ピンク', '紫', 'オレンジ', 'ベージュ', '水色', 'グリーン'):
        s = parts[0] + 'の' + parts[1]
    else:
        s = parts[0]                                   # 黒い帽子＋黒い帽子 → 最初の 1 つ
    if not re.search(r'[ぁ-んァ-ヶ一-龠]', s) or len(s) > max_chars:
        return ''
    return s


# 上着の答えを組み立て直すための言葉（長いものから探す）
_GARMENTS = sorted("""
    Tシャツ ポロシャツ ストライプシャツ シャツ ブラウス スウェットシャツ スウェット トレーナー パーカー フーディー
    セーター ニット カーディガン ジャケット ブルゾン ジャンパー コート レインコート ダウン フリース ウィンドブレーカー
    ベスト ジャージー ジャージ ユニフォーム 制服 スーツ タンクトップ キャミソール トップス ブラトップ ワンピース ドレス
    トップ ローブ ガウン ポンチョ エプロン 白衣 着物 浴衣 水着 ウェットスーツ ウェア パジャマ つなぎ
    帽子 キャップ ニット帽 ヘルメット ネクタイ マフラー スカーフ
""".split(), key=len, reverse=True)
_COLORS = {  # 色の言葉 → 呼びかけの形（「黒い」「グレーの」）
    '黒': '黒い', 'ブラック': '黒い', '白': '白い', 'ホワイト': '白い', '赤': '赤い', 'レッド': '赤い', '青': '青い', 'ブルー': '青い',
    '黄色': '黄色い', '黄': '黄色い', 'イエロー': '黄色い', '茶色': '茶色い', '茶': '茶色い', 'ブラウン': '茶色い',
    'ネイビーブルー': '紺の', 'ネイビー': '紺の', '紺': '紺の', 'グレー': 'グレーの', '灰色': 'グレーの', 'オリーブグリーン': '緑の',
    'グリーン': '緑の', '緑': '緑の', 'ピンク': 'ピンクの', 'パープル': '紫の', '紫': '紫の', 'オレンジ': 'オレンジの',
    'ベージュ': 'ベージュの', '水色': '水色の', 'カーキ': 'カーキの', '金': '金色の', '銀': '銀色の',
}
_COLOR_RE = re.compile('|'.join(sorted(map(re.escape, _COLORS), key=len, reverse=True)))
_PATTERN_RE = re.compile(r'(ストライプ|チェック柄|チェック|ボーダー|花柄|水玉|迷彩|ヒョウ柄|レオパード柄|柄)')
_NO_TOP = ('無着', 'なし', '不明', '見えない', '着ていない', '裸')


_EN_TOPS = [('hooded sweatshirt', 'パーカー'), ('hoodie', 'パーカー'), ('sweatshirt', 'トレーナー'), ('t-shirt', 'Tシャツ'),
            ('tshirt', 'Tシャツ'), ('tee', 'Tシャツ'), ('polo', 'ポロシャツ'), ('shirt', 'シャツ'), ('blouse', 'ブラウス'),
            ('jacket', 'ジャケット'), ('coat', 'コート'), ('sweater', 'セーター'), ('cardigan', 'カーディガン'), ('vest', 'ベスト'),
            ('suit', 'スーツ'), ('uniform', 'ユニフォーム'), ('jersey', 'ユニフォーム'), ('dress', 'ワンピース'), ('top', '服')]


def top_from_english(text: str) -> str:
    """上着の答えが英語なら日本語にする（「black jacket」→「黒いジャケット」，色だけなら「黒い服」）．
    日本語が入っていればそのまま．色も服も分からなければ ''"""
    if not text or re.search(r'[ぁ-んァ-ヶ一-龥]', text):
        return text
    s = text.strip().lower()
    c = next((m.group(1) for m in [re.search(r'\b(' + '|'.join(_EN_COLORS) + r')\b', s)] if m), '')
    name = next((ja for en, ja in _EN_TOPS if re.search(r'\b' + re.escape(en) + r's?\b', s)), '')
    if not c and not name:
        return ''
    return (_EN_COLORS[c] if c else '') + (name or '服')


def normalize_top(text: str, max_chars: int = 14) -> str:
    """上着の答えから服の名前と色を探し，「黒いジャケット」「グレーのストライプのシャツ」の形に組み立て直す．
    服の名前がなく色だけなら「黒い服」．どちらもなければ ''．
    「グレーのフード付きスウェットシャツ」→「グレーのパーカー」，「白いフィラデルフィアのユニフォーム」→「白いユニフォーム」，
    「黒＋Nike」→「黒い服」"""
    if not text or is_broken(text):
        return ''
    text = top_from_english(text)
    s = text.strip().splitlines()[0]
    q = re.search(r'「([^」]*)', s)                    # 「上着は「ベージュ…」→ かぎかっこの中だけ
    s = q.group(1) if q else s
    s = re.split(r'[：:（(／/]', s)[0].strip().strip(_QUOTES + '。．、，.')
    if not s or any(w in s for w in _NO_TOP):
        return ''
    s = re.sub(r'フード付き(の)?(スウェットシャツ|スウェット|トレーナー|ジャケット|シャツ|セーター)', 'パーカー', s)
    c = _COLOR_RE.search(s)
    color = _COLORS[c.group()] if c else ''
    garments = [g for g in _GARMENTS if g in s]
    p = _PATTERN_RE.search(s)
    pattern = p.group() if p else ''
    for g in garments + ['服']:                         # 長い名前から．長すぎれば柄を外し，短い名前にする
        if g == '服' and (garments or not (color or pattern)):
            break
        for pat in ([pattern] if pattern and pattern not in g else []) + ['']:
            join = '' if pat + g in s else 'の'       # 「チェックシャツ」はそのまま，「チェック柄のシャツ」
            out = color + (pat + join if pat else '') + g
            if len(out) <= max_chars:
                return out
    return ''


NOTHING = ('なし', '無し', 'ない', '持っていない', '手ぶら', '不明', '何も')


def normalize_held(text: str) -> str:
    """持ち物の答え →「スマホ」など．持っていない（「なし」）や使えないものは ''"""
    s = normalize_feature(text)
    return '' if not s or any(w in s for w in NOTHING) else s


def parse_words(pairs) -> dict:
    """["phone=スマホ", ...] → {"phone": "スマホ"}（ROS のパラメータは辞書を持てないので文字列の並びで書く）"""
    out = {}
    for p in pairs or []:
        k, sep, v = p.partition('=')
        if sep and k.strip() and v.strip():
            out[k.strip().lower()] = v.strip()
    return out


def held_from_english(text: str, words: dict) -> str:
    """持ち物の英語の答え（「a tennis racket」）→ 日本語（「テニスラケット」）．
    持っていない（nothing），表にない言葉は ''（知らない物の名前は言わない）"""
    s = (text or '').strip().splitlines()[0].lower() if (text or '').strip() else ''
    s = re.sub(r'[^a-z ]', ' ', s)
    if not s.strip() or re.search(r'\b(nothing|none|empty|no)\b', s):
        return ''
    hits = [k for k in words if re.search(rf'\b{re.escape(k)}s?\b', s)]
    return words[max(hits, key=len)] if hits else ''


_EN_COLORS = {'black': '黒い', 'white': '白い', 'red': '赤い', 'blue': '青い', 'yellow': '黄色い', 'brown': '茶色い',
              'gray': 'グレーの', 'grey': 'グレーの', 'green': '緑の', 'pink': 'ピンクの', 'purple': '紫の', 'orange': 'オレンジの',
              'navy': '紺の', 'beige': 'ベージュの', 'tan': 'ベージュの', 'khaki': 'カーキの', 'silver': '銀色の', 'gold': '金色の',
              'multicolored': 'カラフルな', 'colorful': 'カラフルな', 'striped': 'しましまの'}


def head_from_english(text: str, words: dict) -> str:
    """頭にかぶっている物の英語の答え（「red baseball cap」「Helmet, black」）→「赤いキャップ」「黒いヘルメット」．
    かぶっていない（nothing）や表にない物は ''"""
    name = held_from_english(text, words)
    if not name:
        return ''
    s = re.sub(r'[^a-z ]', ' ', (text or '').strip().splitlines()[0].lower())
    c = next((m.group(1) for m in [re.search(r'\b(' + '|'.join(_EN_COLORS) + r')\b', s)] if m), '')
    return (_EN_COLORS[c] if c else '') + name


def choose_feature(top: str, held: str, distinct: list, last: str = '', both_ratio: float = 0.0, rng=None,
                   head: str = ''):
    """上着・持ち物・頭のどれで呼ぶかを決める．(選んだもの, その言葉, 両方のときの持ち物)．
    選んだもの：'top'，'held'，'head'，'both'，''（どれもない）．
      上着が目立つ（distinct の言葉を含む：赤，柄，ユニフォームなど）なら上着，そうでなければ持ち物 → 頭 → 上着の順．
      同じ人に前と同じもの（last）を選びそうなら，次の候補にする．
      上着と持ち物が両方あるとき，both_ratio の割合で両方を使う"""
    vals = {'top': top, 'held': held, 'head': head}
    if not any(vals.values()):
        return '', '', ''
    rng = rng or random
    if top and held and both_ratio and rng.random() < both_ratio:
        return 'both', top, held
    order = (['top'] if top and any(w in top for w in distinct) else []) + ['held', 'head', 'top']
    order = [k for i, k in enumerate(order) if vals[k] and k not in order[:i]]
    pick = order[1] if order[0] == last and len(order) > 1 else order[0]
    return pick, vals[pick], ''


def look_score(xs, ys, scores, width: int, height: int, min_score: float = 0.3) -> int:
    """この画像で，その人の特徴（顔まわり・上着）がどれだけ見えているか（0〜7）．COCO 17 点の
    鼻・両目・両肩・両腰のうち，画像の中にはっきり見えている数．後ろ向きだと顔の 3 点が減る"""
    return sum(1 for i in (0, 1, 2, 5, 6, 11, 12)
               if scores[i] >= min_score and 0 <= xs[i] < width and 0 <= ys[i] < height)


@dataclass
class Snapshot:
    t: float                  # 撮った（受け取った）時刻
    jpeg: bytes
    box: tuple                # 人の枠（画像の座標．切り抜く前）
    size: tuple               # 枠の座標の元になった画像の (幅, 高さ)
    track_id: int
    score: int


class SnapshotKeeper:
    """対象の人の画像を少しの間とっておき，逃げ始めたときに，特徴がいちばんよく見えている 1 枚を選ぶ．
    逃げる直前の人は後ろを向いていて，逃げ終わると遠いか画面の外なので，近づいてきたときの画像を使う"""

    def __init__(self, keep_s: float = 8.0, every_s: float = 0.3):
        self.keep_s = keep_s
        self.every_s = every_s
        self.items = deque()

    def add(self, s: Snapshot):
        while self.items and s.t - self.items[0].t > self.keep_s:
            self.items.popleft()
        last = self.items[-1] if self.items else None
        if last and last.track_id == s.track_id and s.t - last.t < self.every_s:
            if s.score > last.score:  # 間隔が短いうちは，よく見えているほうだけ残す
                s.t = last.t
                self.items[-1] = s
            return
        self.items.append(s)

    def best(self, now: float, track_id=None):
        """よく見えている順，同じなら新しい順．track_id の人の画像がなければ，いちばん新しい対象の人から選ぶ"""
        items = [s for s in self.items if now - s.t <= self.keep_s]
        if not items:
            return None
        same = [s for s in items if s.track_id == track_id]
        if not same:
            same = [s for s in items if s.track_id == items[-1].track_id]
        return max(same, key=lambda s: (s.score, s.t))


def crop_box(bbox, width: int, height: int, margin: float = 0.25, min_size: int = 64):
    """人の枠 (x0, y0, x1, y1) を margin（枠の大きさに対する割合）だけ広げて画像の中に収める．使えなければ None"""
    x0, y0, x1, y1 = bbox
    if not all(v == v for v in bbox) or x1 <= x0 or y1 <= y0:  # NaN・空
        return None
    mx, my = (x1 - x0) * margin, (y1 - y0) * margin
    box = (max(0, int(x0 - mx)), max(0, int(y0 - my)), min(width, int(x1 + mx)), min(height, int(y1 + my)))
    if box[2] - box[0] < min_size or box[3] - box[1] < min_size:
        return None
    return box
