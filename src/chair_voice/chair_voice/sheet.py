"""save_dir に残した画像と出力を 1 枚の画像に並べる（調整用）．

  ros2 run chair_voice voice_sheet ~/voice_log              # ~/voice_log/sheet.jpg を作る
  ros2 run chair_voice voice_sheet ~/voice_log -n 8 -o a.jpg  # 新しい 8 回分だけ

1 回 1 行：カメラの画像全体（緑の枠が対象の人）｜モデルに見せた画像｜種類・時間・モデルの出力・言ったセリフ
"""
import argparse
import json
import os
import subprocess
import textwrap

from PIL import Image, ImageDraw, ImageFont

ROW_H = 260
TEXT_W = 560


def _font(size):
    for name in ('Noto Sans CJK JP', 'Noto Serif CJK JP', 'IPAGothic', 'TakaoGothic'):
        try:
            path = subprocess.run(['fc-match', '-f', '%{file}', name], capture_output=True, text=True).stdout
            if path and os.path.exists(path):
                return ImageFont.truetype(path, size)
        except (OSError, ValueError):
            pass
    return ImageFont.load_default()


def _thumb(path, h):
    try:
        im = Image.open(path).convert('RGB')
    except OSError:
        return Image.new('RGB', (h, h), (60, 60, 60))
    return im.resize((max(1, int(im.width * h / im.height)), h))


def make_sheet(folder, n=0):
    with open(os.path.join(folder, 'index.jsonl'), encoding='utf-8') as f:
        rows = [json.loads(line) for line in f if line.strip()]
    rows = rows[-n:] if n else rows
    font, small = _font(22), _font(18)
    tiles = []
    for r in rows:
        stem = r['image'][:-4]
        full = _thumb(os.path.join(folder, stem + '_full.jpg'), ROW_H - 20)
        shown = _thumb(os.path.join(folder, r['image']), ROW_H - 20)
        tile = Image.new('RGB', (full.width + shown.width + TEXT_W + 40, ROW_H), (255, 255, 255))
        tile.paste(full, (10, 10))
        tile.paste(shown, (full.width + 20, 10))
        d = ImageDraw.Draw(tile)
        x = full.width + shown.width + 30
        crop = '人だけ切り抜き' if r.get('box') else '画像全体'
        d.text((x, 12), f"{r['kind']}　{r['model_s']} 秒　{crop}", font=small, fill=(90, 90, 90))
        d.text((x, 44), '出力：', font=small, fill=(90, 90, 90))
        d.multiline_text((x, 68), '\n'.join(textwrap.wrap(r['raw'] or '（空）', 24)[:4]), font=font,
                         fill=(30, 30, 30), spacing=6)
        said = r['said'] or '（使わない → 決まったセリフ）'
        d.text((x, 196), '言った：', font=small, fill=(90, 90, 90))
        d.text((x, 220), textwrap.shorten(said, 30, placeholder='…') if len(said) > 30 else said, font=font,
               fill=(200, 30, 30) if r['said'] else (150, 150, 150))
        tiles.append(tile)
    if not tiles:
        raise SystemExit('index.jsonl に記録がない')
    w = max(t.width for t in tiles)
    sheet = Image.new('RGB', (w, ROW_H * len(tiles)), (230, 230, 230))
    for i, t in enumerate(tiles):
        sheet.paste(t, (0, i * ROW_H))
    return sheet


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('-n', type=int, default=0, help='新しい n 回分だけ（0 なら全部）')
    ap.add_argument('-o', '--out', default='', help='出力（空なら folder/sheet.jpg）')
    a = ap.parse_args(argv)
    folder = os.path.expanduser(a.folder)
    out = a.out or os.path.join(folder, 'sheet.jpg')
    make_sheet(folder, a.n).save(out, quality=90)
    print(out)


if __name__ == '__main__':
    main()
