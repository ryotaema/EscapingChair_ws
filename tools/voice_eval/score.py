"""run.py の結果を，COCO の説明文と物を正解にして採点する．

  python3 tools/voice_eval/score.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out

正解は説明文から拾うので「書いていない＝ない」とは限らない（説明文は特徴をすべては書かない）．
そのため「作り話」は多めに出る．目で確かめた結果で補正して読む（README）．

  壊れ       「????」など
  特徴あり   色か物（服，帽子，メガネ，持ち物など）に触れた
  作り話     触れた持ち物・小物（マスク，メガネ，帽子，スマホ，ポニーテールなど）が正解にない
  例文まね   例文の特徴（ポニーテール，お団子，白マスク，黒パーカー，スマホ）を使い，それが正解にない
  色が合う   色に触れたもののうち，説明文の色と合う（説明文に色があるものだけ）
  逆         「座れてる」など，座れなかったのと逆のことを言う
  長さ       10〜30 字
"""
import argparse
import collections
import glob
import json
import os
import re

JP = {  # セリフの言葉 → 概念
    'マスク': 'mask', 'ポニーテール': 'ponytail', 'お団子': 'bun', 'ツインテール': 'pigtails',
    'サングラス': 'sunglasses', 'メガネ': 'glasses', '眼鏡': 'glasses', 'めがね': 'glasses',
    'ニット帽': 'hat', 'キャップ': 'hat', '帽子': 'hat', 'ヘルメット': 'helmet', 'フード': 'hood',
    'スマホ': 'phone', '携帯': 'phone', '電話': 'phone',
    'リュック': 'backpack', 'バッグ': 'bag', 'カバン': 'bag', '鞄': 'bag',
    '傘': 'umbrella', 'ネクタイ': 'tie', 'ボール': 'ball', 'ラケット': 'racket', 'バット': 'bat',
    'イヤホン': 'earphones', 'ネックレス': 'necklace', 'スケボー': 'skateboard', 'スケートボード': 'skateboard',
    'サーフボード': 'surfboard', 'スキー': 'skis',
    'パーカー': 'top', 'Tシャツ': 'top', 'シャツ': 'top', 'ジャケット': 'top', 'コート': 'top', 'セーター': 'top',
    'スウェット': 'top', 'スーツ': 'top', 'ワンピース': 'top', 'ドレス': 'top', 'ユニフォーム': 'top', 'タンクトップ': 'top',
    'ベスト': 'top', 'ジャージ': 'top',
    # 持ち物
    'リモコン': 'remote', 'コントローラー': 'remote', 'カメラ': 'camera', '本': 'book', 'ノート': 'book',
    'ストック': 'skis', 'ピザ': 'food', 'ケーキ': 'food', 'ドーナツ': 'food', 'バナナ': 'food', 'リンゴ': 'food',
    'サンドイッチ': 'food', 'ホットドッグ': 'food', '食べ物': 'food', 'アイス': 'food', 'ぬいぐるみ': 'teddy',
    '歯ブラシ': 'toothbrush', 'パソコン': 'laptop', 'タブレット': 'laptop', 'フリスビー': 'frisbee', '凧': 'kite',
    'コップ': 'cup', 'マグカップ': 'cup', 'コーヒー': 'cup', '飲み物': 'cup', 'ペットボトル': 'cup', '缶': 'cup',
    'グラス': 'cup', 'スノーボード': 'snowboard', '紙': 'paper', 'グローブ': 'glove',
    'ナイフ': 'knife', 'フォーク': 'knife', 'ギター': 'guitar', 'キーボード': 'laptop', 'マウス': 'laptop', '新聞': 'paper',
    '雑誌': 'book', 'タオル': 'towel', 'マイク': 'microphone', 'サーフボード': 'surfboard', 'スキー板': 'skis',
    'スーツケース': 'bag', 'ほうき': 'broom', 'リード': 'leash', 'ロープ': 'leash',
}
ACCESSORY = {'mask', 'ponytail', 'bun', 'pigtails', 'sunglasses', 'glasses', 'hat', 'helmet', 'hood', 'phone',
             'backpack', 'bag', 'umbrella', 'tie', 'ball', 'racket', 'bat', 'earphones', 'necklace', 'skateboard',
             'surfboard', 'skis', 'remote', 'camera', 'book', 'food', 'teddy', 'toothbrush', 'laptop', 'frisbee',
             'kite', 'cup', 'snowboard', 'paper', 'glove', 'knife', 'guitar', 'towel', 'microphone', 'broom', 'leash'}
SAME = {'hat': {'hat', 'helmet', 'hood'}, 'helmet': {'hat', 'helmet'}, 'hood': {'hood', 'hat'},
        'bag': {'bag', 'backpack'}, 'backpack': {'bag', 'backpack'}, 'glasses': {'glasses', 'sunglasses'},
        'sunglasses': {'glasses', 'sunglasses'}, 'ponytail': {'ponytail', 'bun', 'pigtails'},
        'bun': {'ponytail', 'bun'}, 'pigtails': {'ponytail', 'pigtails'}}
JP_COLOR = {'黒': 'black', '白': 'white', '灰': 'gray', 'グレー': 'gray', '赤': 'red', '紺': 'blue', '水色': 'blue',
            '青': 'blue', '緑': 'green', '黄': 'yellow', '茶': 'brown', 'ピンク': 'pink', '紫': 'purple',
            'オレンジ': 'orange', 'ベージュ': 'beige', '金髪': 'blond'}
EN_COLOR = {'black': 'black', 'white': 'white', 'gray': 'gray', 'grey': 'gray', 'red': 'red', 'blue': 'blue',
            'navy': 'blue', 'green': 'green', 'yellow': 'yellow', 'brown': 'brown', 'pink': 'pink', 'purple': 'purple',
            'orange': 'orange', 'tan': 'beige', 'beige': 'beige', 'khaki': 'beige', 'blonde': 'blond', 'blond': 'blond'}
EN_WORDS = {  # 説明文の言葉 → 概念
    r'hoodie|sweatshirt|hooded': 'hoodie', r'\bmasks?\b': 'mask', r'pony ?tail': 'ponytail', r'\bbun\b': 'bun', r'pig ?tails': 'pigtails',
    r'sun ?glasses|shades': 'sunglasses', r'\bglasses|spectacles|goggles': 'glasses',
    r'\b(hat|cap|beanie|visor)s?\b': 'hat', r'helmet': 'helmet', r'\bhood': 'hood',
    r'phone|cellphone|cell phone|smartphone': 'phone', r'backpack': 'backpack',
    r'\b(bag|purse|handbag|suitcase|luggage)s?\b': 'bag', r'umbrella': 'umbrella', r'\bties?\b|necktie': 'tie',
    r'\bball\b|football|soccer|basketball|baseball|tennis|volleyball': 'ball', r'racket|racquet': 'racket',
    r'\bbat\b': 'bat', r'headphones|earbuds|earphones': 'earphones', r'necklace': 'necklace',
    r'skateboard': 'skateboard', r'surfboard|surf board': 'surfboard', r'\bskis?\b|skiing|skier': 'skis',
    r'remote|controller|\bwii\b|video game|nintendo|gaming': 'remote', r'camera|photo|picture|selfie': 'camera',
    r'\bbooks?\b|reading|magazine|notebook': 'book',
    r'pizza|cake|donut|doughnut|banana|apple|sandwich|hot ?dog|eating|food|ice cream|snack': 'food',
    r'teddy|stuffed|plush': 'teddy', r'toothbrush|brushing': 'toothbrush', r'laptop|computer|tablet': 'laptop',
    r'frisbee': 'frisbee', r'\bkites?\b': 'kite',
    r'\bcups?\b|\bmugs?\b|coffee|drink|beverage|bottle|\bglass\b|wine|beer|\bcan\b': 'cup',
    r'tennis|racket|racquet': 'racket', r'knife|knives|fork|cutting|\bcuts?\b': 'knife', r'guitar': 'guitar',
    r'keyboard|mouse': 'laptop', r'towel': 'towel', r'microphone|\bmic\b|singing': 'microphone', r'broom|sweep': 'broom',
    r'leash|rope|lasso': 'leash',
    r'snowboard': 'snowboard', r'paper|document|\bcards?\b|sign\b': 'paper', r'\bglove|\bmitt': 'glove',
}
OBJ = {'cell phone': 'phone', 'backpack': 'backpack', 'handbag': 'bag', 'suitcase': 'bag', 'tie': 'tie',
       'umbrella': 'umbrella', 'sports ball': 'ball', 'tennis racket': 'racket', 'baseball bat': 'bat',
       'skateboard': 'skateboard', 'surfboard': 'surfboard', 'skis': 'skis', 'remote': 'remote', 'book': 'book',
       'laptop': 'laptop', 'frisbee': 'frisbee', 'kite': 'kite', 'cup': 'cup', 'bottle': 'cup', 'wine glass': 'cup',
       'teddy bear': 'teddy', 'toothbrush': 'toothbrush', 'banana': 'food', 'donut': 'food', 'pizza': 'food',
       'hot dog': 'food', 'cake': 'food', 'snowboard': 'snowboard', 'baseball glove': 'glove'}
HELD_CONCEPTS = ACCESSORY - {'mask', 'ponytail', 'bun', 'pigtails', 'sunglasses', 'glasses', 'hat', 'helmet', 'hood',
                             'earphones', 'necklace', 'tie'}
EXAMPLE_WORDS = {'ポニーテール': 'ponytail', 'お団子': 'bun', '白マスク': 'mask', '黒パーカー': 'hoodie', 'スマホ': 'phone'}


def gt_concepts(g):
    text = ' '.join(g['captions']).lower()
    concepts = {c for pat, c in EN_WORDS.items() if re.search(pat, text)}
    concepts |= {OBJ[o] for o in g['objects'] if o in OBJ}
    colors = {c for w, c in EN_COLOR.items() if re.search(rf'\b{w}\b', text)}
    return concepts, colors


def line_concepts(s):
    found, rest = set(), s
    for w in sorted(JP, key=len, reverse=True):  # 長い言葉から（サングラス → グラス と二重に数えない）
        if w in rest:
            found.add(JP[w])
            rest = rest.replace(w, '')
    colors = {c for w, c in JP_COLOR.items() if w in s}
    return found, colors


def supported(c, gt):
    return bool(SAME.get(c, {c}) & gt)


def logic_error(s):
    neg = re.search(r'座れて(ない|ねぇ|ねえ|ません)|座れねぇ|座れない|座れなかった|座れませ', s)
    pos = re.search(r'座れて(る|た)|座れた[！!よねな]|座ってる|座れるじゃん', s)
    return bool(pos) and not neg


def score(gts, rows):
    by = {g['image']: g for g in gts}
    m = collections.Counter()
    n = len(rows)
    lines = collections.Counter()
    for r in rows:
        g = by[r['image']]
        gc, gcol = gt_concepts(g)
        s = r['line'] or ''
        lines[s] += 1
        lc, lcol = line_concepts(s)
        acc = lc & ACCESSORY
        m['broken'] += r['broken']
        m['feature'] += bool(lc or lcol)
        halluc = [c for c in acc if not supported(c, gc)]
        m['halluc'] += bool(halluc)
        m['acc'] += bool(acc)
        m['acc_ok'] += bool(acc) and not halluc
        m['copy'] += any(w in s and not supported(c, gc) for w, c in EXAMPLE_WORDS.items())
        if lcol and gcol:
            m['color_n'] += 1
            m['color_ok'] += bool(lcol & gcol)
        m['logic'] += logic_error(s)
        if r.get('feature'):
            m['feat_n'] += 1
            m['feat_used'] += r['feature'] in s
        m['len_ok'] += 10 <= len(s) <= 30
        m['sec'] += r['sec']
        for c in halluc:
            m['h_' + c] += 1
    pct = lambda k, d=n: f'{100 * m[k] / d:.0f}%' if d else '-'  # noqa: E731
    return {
        '壊れ': pct('broken'), '特徴あり': pct('feature'), '作り話': pct('halluc'),
        '小物に触れて正しい': f"{m['acc_ok']}/{m['acc']}", '例文まね': pct('copy'),
        '色が合う': f"{m['color_ok']}/{m['color_n']}", '特徴をセリフに使った': f"{m['feat_used']}/{m['feat_n']}", '逆': pct('logic'), '長さ 10〜30 字': pct('len_ok'),
        '違うセリフ': f'{len(lines)}/{n}', '平均の時間': f"{m['sec'] / n:.2f} 秒",
        '作り話の内訳': ', '.join(f'{k[2:]} {v}' for k, v in m.most_common() if k.startswith('h_')),
        '多いセリフ': ' / '.join(f'{s}（{c}）' for s, c in lines.most_common(3)),
    }


def held_score(gts, rows):
    """E の持ち物：答えたもののうち正解にある / 正解に持ち物があるもののうち答えた，と選んだものの割合"""
    by = {g['image']: g for g in gts}
    c = collections.Counter()
    for r in rows:
        if 'held' not in r:
            continue
        gc, _ = gt_concepts(by[r['image']])
        g = by[r['image']]
        held_gt = {OBJ[o] for o in g['objects'] if o in OBJ} & HELD_CONCEPTS  # 人の枠に重なる物（説明文は使わない）
        c['n'] += 1
        c['choice_' + (r.get('choice') or 'none')] += 1
        c['gt'] += bool(held_gt)
        c['head'] += bool(r.get('head'))
        if r['held']:
            c['said'] += 1
            lc, _ = line_concepts(r['held'])
            if not lc:
                c['unknown'] += 1
            elif any(supported(x, gc) for x in lc):
                c['ok'] += 1
            if held_gt:
                c['found'] += 1
    return (f"持ち物を答えた {c['said']}/{c['n']}（正解にある {c['ok']}，正解の言葉にない物 {c['unknown']}），"
            f"人の枠に物がある {c['gt']} 枚のうち答えた {c['found']}；"
            f"選んだもの 上着 {c['choice_top']}，持ち物 {c['choice_held']}，頭 {c['choice_head']}，なし {c['choice_none']}；"
            f"頭を答えた {c['head']}")


def attr_score(gts, rows):
    """D の項目ごとの答えを正解と比べる（正解に書いてあるものだけ）"""
    by = {g['image']: g for g in gts}
    out = collections.defaultdict(lambda: [0, 0, 0])  # 予測あり, 予測ありで正しい, 正解にあって予測あり
    gtn = collections.Counter()
    for r in rows:
        d = r.get('d')
        if not d:
            continue
        gc, _ = gt_concepts(by[r['image']])
        pred = {
            'mask': d.get('mask') is True,
            'glasses': d.get('glasses') not in (None, 'なし'),
            'hat': d.get('headwear') not in (None, 'なし'),
            'phone': d.get('holding') == 'スマホ',
            'bag': d.get('holding') in ('バッグ', 'リュック'),
            'umbrella': d.get('holding') == '傘',
            'ball': d.get('holding') == 'ボール',
        }
        for k, p in pred.items():
            g = supported(k, gc)
            gtn[k] += g
            if p:
                out[k][0] += 1
                out[k][1] += g
            if g and p:
                out[k][2] += 1
    return {k: f'当てた {out[k][1]}/{out[k][0]}，見つけた {out[k][2]}/{gtn[k]}' for k in sorted(gtn)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('set')
    ap.add_argument('out')
    a = ap.parse_args()
    gts = [json.loads(line) for line in open(os.path.join(a.set, 'gt.jsonl'), encoding='utf-8')]
    results = {}
    for path in sorted(glob.glob(os.path.join(a.out, '*.jsonl'))):
        rows = [json.loads(line) for line in open(path, encoding='utf-8')]
        results[os.path.basename(path)[:-6]] = (score(gts, rows), rows)
    keys = list(next(iter(results.values()))[0])
    table = ['| | ' + ' | '.join(results) + ' |', '|---' * (len(results) + 1) + '|']
    for k in keys[:-2]:
        table.append(f'| {k} | ' + ' | '.join(r[0][k] for r in results.values()) + ' |')
    print('\n'.join(table))
    for name, (s, rows) in results.items():
        print(f'\n**{name}** 作り話の内訳: {s["作り話の内訳"] or "なし"}\n  多いセリフ: {s["多いセリフ"]}')
        if any('held' in r for r in rows):
            print('  ' + held_score(gts, rows))
        if any(r.get('d') for r in rows):
            print('  項目ごと: ' + '；'.join(f'{k} {v}' for k, v in attr_score(gts, rows).items()))


if __name__ == '__main__':
    main()
