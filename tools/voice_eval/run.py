"""評価用のセットに，やり方（variant）ごとにセリフを作らせて記録する．

  python3 tools/voice_eval/run.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out -v A B C D
  python3 tools/voice_eval/run.py ... -v D --model qwen2.5vl:7b

やり方
  A  今の voice.yaml（指示＋例文で，セリフを直接作らせる）
  B  A の例文の特徴を「○○」に替える（例文の言葉をまねないように）
  C  2 段：まず目立つ特徴を「色＋名前」で答えさせ，決まった型のセリフに入れる
  C2 C の特徴を渡して，セリフはモデルに作らせる（画像は見せない 2 回目の呼び出し）
  E  上着（日本語），持ち物と頭（英語で聞いて日本語に）を別々に聞き，上着が目立つ色・柄なら上着，
     そうでなければ持ち物 → 頭 → 上着（voice_node の既定．voice.yaml の値を使う）
  E1 E を 1 回の呼び出し（2 行で答えさせる）で
  D  2 段：項目ごと（上着の色と種類，帽子，メガネ，マスク，持ち物，髪）を選択肢から選ばせ（JSON），
     優先順に 1 つ選んで型に入れる
出力は out/<variant>[_<model>].jsonl（1 枚 1 行）．
"""
import argparse
import base64
import json
import os
import sys
import time

import re

import cv2
import requests
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'chair_voice'))
from chair_voice.core import (choose_feature, clean_line, head_from_english, held_from_english,  # noqa: E402
                             is_broken, normalize_feature, normalize_held, normalize_top, parse_words)
from chair_voice.clients import prepare_image  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(HERE, '..', '..', 'src', 'chair_bringup', 'config', 'voice.yaml')))
CFG = CFG['voice']['ros__parameters']
SITUATION = CFG['vlm_prompt']['escaped']

SYSTEM_B = CFG['system_prompt'].split('【発話例】')[0] + '''【発話例】（○○には画像で見えた特徴を入れる．例の言葉をそのまま使わない）
おい○○！俺より動きおっせぇな！
そこの○○！ざーんねん，座れませーん！
○○のくせに椅子相手に負けてんじゃん！
○○！もう諦めたらぁ？
'''

# 型（音声担当の例文から）．{f} に特徴が入る
TEMPLATES = ['おい{f}！俺より動きおっせぇな！', 'そこの{f}！ざーんねん，座れませーん！', 'おい{f}！椅子相手に負けてんじゃん！',
             'そこの{f}！もう諦めたらぁ？', '{f}！座れてねぇじゃん！']
NO_FEATURE = 'ざーんねん，座れませーん！'

SYSTEM_C2 = SYSTEM_B.split('画像をよく観察し')[0] + SYSTEM_B[SYSTEM_B.index('【性格】'):]
SITUATION_C2 = ('人間が座ろうとしたが，椅子は逃げ切った．その人間の特徴は「{f}」．'
                'この特徴だけを呼びかけに使って煽るセリフを 1 つ．ほかの特徴は書かない．')
TOP_E = '画像の人物の上着を「色＋名前」で答えて．10 文字以内．上着だけを書き，ほかは何も書かない．'
HELD_E = ('画像の人物が手に持っている物の名前を 1 つだけ答えて．何も持っていなければ「なし」と答える．'
          '名前だけを書き，ほかは何も書かない．')
BOTH_E1 = ('画像の人物について 2 行で答えて．1 行目：上着を「色＋名前」で．'
           '2 行目：手に持っている物の名前（何も持っていなければ「なし」）．ほかは何も書かない．')
DISTINCT = ['赤', '黄', 'ピンク', '紫', 'オレンジ', '緑', 'グリーン', '水色', '金', '銀', '柄', 'ストライプ', 'チェック',
            'ボーダー', 'ユニフォーム']
FEAT_C = '画像の人物が着ている服か，手に持っている物のうち，一番目立つものを 1 つだけ答えて．「色＋名前」の形で，10 文字以内．特徴だけを書き，ほかは何も書かない．'

COLORS = ['黒', '白', '灰色', '赤', '青', '紺', '水色', '緑', '黄色', '茶色', 'ピンク', '紫', 'オレンジ', 'ベージュ', '柄', '不明']
SCHEMA_D = {
    'type': 'object',
    'properties': {
        'person': {'type': 'boolean'},
        'top_color': {'enum': COLORS},
        'top_type': {'enum': ['Tシャツ', 'シャツ', 'パーカー', 'セーター', 'ジャケット', 'コート', 'スーツ', 'ワンピース',
                              'ユニフォーム', 'タンクトップ', '不明']},
        'headwear': {'enum': ['なし', 'キャップ', 'ニット帽', '帽子', 'ヘルメット', 'フード']},
        'glasses': {'enum': ['なし', 'メガネ', 'サングラス']},
        'mask': {'type': 'boolean'},
        'holding': {'enum': ['なし', 'スマホ', 'バッグ', 'リュック', '傘', 'ボール', 'ラケット', 'バット', '飲み物',
                             '食べ物', '本', 'その他']},
        'hair': {'enum': ['短い', '長い', '結んでいる', '見えない']},
    },
    'required': ['person', 'top_color', 'top_type', 'headwear', 'glasses', 'mask', 'holding', 'hair'],
}
PROMPT_D = ('画像の中央の人物を観察して，項目ごとに答えて．はっきり見えないものは「なし」「不明」「見えない」，'
            'マスクは口元が覆われているときだけ true にする．推測で答えない．')
ADJ = {'黒': '黒い', '白': '白い', '赤': '赤い', '青': '青い', '黄色': '黄色い', '茶色': '茶色い'}


def feature_from_d(d: dict) -> str:
    """項目ごとの答え → 呼びかけに使う特徴 1 つ（目立つ順：持ち物 → 帽子 → メガネ → マスク → 上着）"""
    if not d.get('person', True):
        return ''
    if d.get('holding') not in (None, 'なし', 'その他'):
        return d['holding']
    if d.get('headwear') not in (None, 'なし'):
        return d['headwear']
    if d.get('glasses') not in (None, 'なし'):
        return d['glasses']
    if d.get('mask'):
        return 'マスク'
    color, kind = d.get('top_color', '不明'), d.get('top_type', '不明')
    if kind == '不明':
        return ''
    if color in ('不明', '柄'):
        return ('柄の' + kind) if color == '柄' else kind
    return ADJ.get(color, color + 'の') + kind


class Ollama:
    def __init__(self, url, model):
        self.url, self.model = url, model

    def gen(self, prompt, img_b64, system='', predict=48, temp=0.7, fmt=None):
        body = {'model': self.model, 'system': system, 'prompt': prompt, 'images': [img_b64] if img_b64 else [],
                'stream': False,
                'keep_alive': '30m', 'options': {'num_ctx': 4096, 'num_predict': predict, 'temperature': temp}}
        if fmt:
            body['format'] = fmt
        r = requests.post(f'{self.url}/api/generate', json=body, timeout=120)
        r.raise_for_status()
        return r.json()

    def unload(self):
        requests.post(f'{self.url}/api/generate', json={'model': self.model, 'keep_alive': 0}, timeout=60)


def run_one(v, ol, b64, i):
    """1 枚分．(raw, line, feature, extra)"""
    if v in ('A', 'B'):
        r = ol.gen(SITUATION, b64, CFG['system_prompt'] if v == 'A' else SYSTEM_B)
        return r['response'], clean_line(r['response'], 40), '', {}
    if v in ('C', 'C2'):
        r = ol.gen(FEAT_C, b64, predict=16, temp=0.2)
        f = normalize_feature(r['response'])
        if v == 'C' or not f:
            return r['response'], (TEMPLATES[i % len(TEMPLATES)].format(f=f) if f else NO_FEATURE), f, {}
        r2 = ol.gen(SITUATION_C2.format(f=f), None, SYSTEM_C2, temp=0.8)
        line = clean_line(r2['response'], 40)
        return r['response'] + ' / ' + r2['response'], line or TEMPLATES[i % len(TEMPLATES)].format(f=f), f, {}
    if v in ('E', 'E1'):
        if v == 'E':  # voice.yaml と同じ（上着は日本語，持ち物は英語で聞いて held_words で日本語に）
            r1 = ol.gen(CFG['feature_prompt'], b64, predict=16, temp=0.0)
            r2 = ol.gen(CFG['held_prompt'], b64, predict=8, temp=0.0)
            r3 = ol.gen(CFG['head_prompt'], b64, predict=10, temp=0.0) if CFG.get('head_prompt') else {'response': ''}
            raw_top, raw_held, raw_head = r1['response'], r2['response'], r3['response']
            top, held = normalize_top(raw_top), held_from_english(raw_held, parse_words(CFG['held_words']))
            head = head_from_english(raw_head, parse_words(CFG.get('head_words', [])))
            choice, f, _ = choose_feature(top, held, CFG['distinct_words'], head=head)
            tpl = CFG['held_templates' if choice == 'held' else 'templates']['escaped']
            line = tpl[i % len(tpl)].replace('{f}', f).replace('{h}', f) if f else NO_FEATURE
            return (' / '.join((raw_top, raw_held, raw_head)), line, f,
                    {'top': top, 'held': held, 'head': head, 'choice': choice})
        else:
            r = ol.gen(BOTH_E1, b64, predict=32, temp=0.2)
            ls = [re.sub(r'^\s*(\d行目|上着|持ち物|手に持っている物)\s*[：:]\s*', '', x) for x in r['response'].splitlines()
                  if x.strip()]
            raw_top, raw_held = (ls + ['', ''])[:2]
        top, held = normalize_feature(raw_top), normalize_held(raw_held)  # E1：日本語で 1 回（比べる用）
        choice, f, _ = choose_feature(top, held, DISTINCT)
        line = TEMPLATES[i % len(TEMPLATES)].format(f=f) if f else NO_FEATURE
        return raw_top + ' / ' + raw_held, line, f, {'top': top, 'held': held, 'choice': choice}
    if v == 'D':
        r = ol.gen(PROMPT_D, b64, predict=120, temp=0.0, fmt=SCHEMA_D)
        try:
            d = json.loads(r['response'])
        except json.JSONDecodeError:
            return r['response'], NO_FEATURE, '', {'parse_error': True}
        f = feature_from_d(d)
        return r['response'], (TEMPLATES[i % len(TEMPLATES)].format(f=f) if f else NO_FEATURE), f, {'d': d}
    raise ValueError(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('set')
    ap.add_argument('out')
    ap.add_argument('-v', '--variants', nargs='+', default=['A', 'B', 'C', 'D'])
    ap.add_argument('--model', default='qwen2.5vl:3b')
    ap.add_argument('--url', default='http://localhost:11434')
    ap.add_argument('-n', type=int, default=0)
    a = ap.parse_args()
    gt = [json.loads(line) for line in open(os.path.join(a.set, 'gt.jsonl'), encoding='utf-8')]
    gt = gt[:a.n] if a.n else gt
    os.makedirs(a.out, exist_ok=True)
    ol = Ollama(a.url, a.model)
    tag = '' if a.model == 'qwen2.5vl:3b' else '_' + a.model.split(':')[-1]
    for v in a.variants:
        path = os.path.join(a.out, f'{v}{tag}.jsonl')
        broken_run = reloads = 0
        ol.gen('.', base64.b64encode(open(os.path.join(a.set, gt[0]['image']), 'rb').read()).decode(), predict=1)
        with open(path, 'w', encoding='utf-8') as f:
            for i, g in enumerate(gt):
                b64 = prepare_image(cv2.imread(os.path.join(a.set, g['image'])), None, 512)  # voice_node と同じ前処理
                t = time.perf_counter()
                raw, line, feat, extra = run_one(v, ol, b64, i)
                sec = time.perf_counter() - t
                broken = is_broken(raw)
                broken_run = broken_run + 1 if broken else 0
                if broken_run >= 2:  # voice_node と同じく読み込み直す
                    ol.unload()
                    reloads += 1
                    broken_run = 0
                f.write(json.dumps(dict(image=g['image'], variant=v, model=a.model, raw=raw.strip(), line=line,
                                        feature=feat, sec=round(sec, 3), broken=broken, **extra),
                                   ensure_ascii=False) + '\n')
                f.flush()
        print(f'{v}{tag}: {len(gt)} 枚 → {path}（読み込み直し {reloads} 回）', flush=True)


if __name__ == '__main__':
    main()
