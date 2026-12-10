import os
import subprocess

from PIL import ImageFont


def font(size):
    for name in ('Noto Sans CJK JP', 'Noto Serif CJK JP'):
        path = subprocess.run(['fc-match', '-f', '%{file}', name], capture_output=True, text=True).stdout
        if path and os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()
