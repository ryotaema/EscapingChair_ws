"""COCO val2017 から，人がはっきり写った画像を選んで切り抜き，評価用のセットを作る．

  python3 tools/voice_eval/make_set.py ~/datasets/coco ~/datasets/voice_eval/set -n 150

切り抜きは voice_node と同じ（人の枠を crop_box で 25% 広げる）．正解（gt.jsonl）は
  captions  COCO の説明文（5 つ）．服の色，帽子，メガネなどが書いてあることが多い
  objects   人の枠と重なる COCO の物（cell phone，backpack，handbag，tie，umbrella など）
COCO の注釈は CC BY 4.0．画像は Flickr の各ライセンス（リポジトリには入れない）．
"""
import argparse
import json
import os
import random
import sys
from collections import defaultdict

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'chair_voice'))
from chair_voice.core import crop_box  # noqa: E402

HELD = {'cell phone', 'backpack', 'handbag', 'tie', 'umbrella', 'suitcase', 'sports ball', 'frisbee', 'skateboard',
        'surfboard', 'tennis racket', 'baseball bat', 'baseball glove', 'skis', 'snowboard', 'kite', 'cup', 'bottle',
        'wine glass', 'laptop', 'book', 'teddy bear', 'remote', 'banana', 'donut', 'pizza', 'hot dog', 'cake', 'toothbrush'}


def overlap(a, b):
    """b（物の枠）のうち a（人の枠）に入っている割合"""
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x1 - x0) * max(0, y1 - y0)
    area = max(1e-6, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / area


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('coco')
    ap.add_argument('out')
    ap.add_argument('-n', type=int, default=150)
    ap.add_argument('--min_h', type=int, default=220, help='人の枠の高さの下限（ピクセル）')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--exclude', nargs='*', default=[], help='この評価セット（フォルダ）の画像は使わない（確かめる用のセットを分ける）')
    a = ap.parse_args()
    skip = set()
    for d in a.exclude:
        skip |= {json.loads(line)['coco_id'] for line in open(os.path.join(d, 'gt.jsonl'), encoding='utf-8')}
    inst = json.load(open(os.path.join(a.coco, 'annotations', 'instances_val2017.json')))
    caps = json.load(open(os.path.join(a.coco, 'annotations', 'captions_val2017.json')))
    cat = {c['id']: c['name'] for c in inst['categories']}
    imgs = {i['id']: i for i in inst['images']}
    by_img = defaultdict(list)
    for an in inst['annotations']:
        by_img[an['image_id']].append(an)
    captions = defaultdict(list)
    for c in caps['annotations']:
        captions[c['image_id']].append(c['caption'].strip())

    cands = []
    for iid, anns in by_img.items():
        if iid in skip:
            continue
        people = [x for x in anns if cat[x['category_id']] == 'person' and not x['iscrowd']]
        if not 1 <= len(people) <= 2 or any(cat[x['category_id']] == 'person' and x['iscrowd'] for x in anns):
            continue
        p = max(people, key=lambda x: x['area'])
        x, y, w, h = p['bbox']
        if h < a.min_h or w < 60:
            continue
        if len(people) == 2 and min(q['area'] for q in people) > 0.3 * p['area']:
            continue  # 2 人が同じくらいの大きさなら，説明文がどちらの人のことか分からないので使わない
        box = (x, y, x + w, y + h)
        objs = sorted({cat[o['category_id']] for o in anns if cat[o['category_id']] in HELD and
                       overlap(box, (o['bbox'][0], o['bbox'][1], o['bbox'][0] + o['bbox'][2],
                                     o['bbox'][1] + o['bbox'][3])) > 0.5})
        cands.append((iid, box, objs))
    random.Random(a.seed).shuffle(cands)
    os.makedirs(a.out, exist_ok=True)
    n = 0
    with open(os.path.join(a.out, 'gt.jsonl'), 'w', encoding='utf-8') as f:
        for iid, box, objs in cands:
            if n >= a.n:
                break
            info = imgs[iid]
            img = cv2.imread(os.path.join(a.coco, 'val2017', info['file_name']))
            c = crop_box(box, info['width'], info['height'], 0.25)
            if img is None or c is None:
                continue
            name = f'{iid:012d}.jpg'
            cv2.imwrite(os.path.join(a.out, name), img[c[1]:c[3], c[0]:c[2]], [cv2.IMWRITE_JPEG_QUALITY, 92])
            f.write(json.dumps({'image': name, 'coco_id': iid, 'license': info.get('license'),
                                'captions': captions[iid], 'objects': objs}, ensure_ascii=False) + '\n')
            n += 1
    print(f'{n} 枚（候補 {len(cands)}）→ {a.out}')


if __name__ == '__main__':
    main()
