"""目で確かめる用：画像と，やり方ごとのセリフ（特徴）を並べた 1 枚を作る．

  python3 tools/voice_eval/grid.py ~/datasets/voice_eval/set ~/datasets/voice_eval/out -v A C --start 0 -n 12 -o grid.jpg
"""
import argparse
import json
import os

from PIL import Image, ImageDraw

from sheet_font import font


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('set')
    ap.add_argument('out')
    ap.add_argument('-v', '--variants', nargs='+', default=['A', 'C'])
    ap.add_argument('--start', type=int, default=0)
    ap.add_argument('-n', type=int, default=12)
    ap.add_argument('-o', '--output', default='grid.jpg')
    ap.add_argument('--cols', type=int, default=3)
    a = ap.parse_args()
    gts = [json.loads(x) for x in open(os.path.join(a.set, 'gt.jsonl'), encoding='utf-8')][a.start:a.start + a.n]
    res = {v: {r['image']: r for r in map(json.loads, open(os.path.join(a.out, v + '.jsonl'), encoding='utf-8'))}
           for v in a.variants}
    W, H, TH = 420, 330, 220
    f = font(17)
    sheet = Image.new('RGB', (W * a.cols, H * ((len(gts) + a.cols - 1) // a.cols)), (255, 255, 255))
    for k, g in enumerate(gts):
        im = Image.open(os.path.join(a.set, g['image'])).convert('RGB')
        im.thumbnail((W - 10, TH))
        x, y = (k % a.cols) * W, (k // a.cols) * H
        sheet.paste(im, (x + 5, y + 5))
        d = ImageDraw.Draw(sheet)
        d.text((x + 5, y + TH + 8), f'#{a.start + k}', font=f, fill=(120, 120, 120))
        for j, v in enumerate(a.variants):
            r = res[v][g['image']]
            txt = r['feature'] if r.get('feature') else r['line']
            d.text((x + 50 if j == 0 else x + 5, y + TH + 8 + j * 26), f'{v}: {txt}'[:24], font=f, fill=(30, 30, 30))
    sheet.save(a.output, quality=88)
    print(a.output)


if __name__ == '__main__':
    main()
