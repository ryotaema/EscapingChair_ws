"""Webカメラ（V4L2）の設定項目（露光・ゲインなど）を名前で読み書きする．v4l2-ctl が無い PC でも使える．

  ros2 run chair_perception v4l2_controls /dev/video0                       # 一覧と今の値
  ros2 run chair_perception v4l2_controls /dev/video0 auto_exposure=1 exposure_time_absolute=100 gain=30

名前は v4l2-ctl と同じ（小文字，空白は _）．camera_node のパラメータ camera_controls にも同じ書き方で渡せる
（"auto_exposure=1,exposure_time_absolute=100"）．値はカメラを抜き差しすると元に戻る．
詳しくは docs/dds_image_transport.md の「カメラの設定」．
"""
from __future__ import annotations

import fcntl
import os
import struct
import sys

_QFMT = "II32siiiiI2I"  # struct v4l2_queryctrl
_IOC = lambda nr, size: (3 << 30) | (size << 16) | (ord("V") << 8) | nr  # noqa: E731  _IOWR('V', nr, size)
_QUERYCTRL = _IOC(36, struct.calcsize(_QFMT))
_G_CTRL = _IOC(27, 8)
_S_CTRL = _IOC(28, 8)
_QUERYMENU = _IOC(37, 44)
_NEXT = 0x80000000
_TYPES = {1: "int", 2: "bool", 3: "menu", 4: "button", 9: "intmenu"}


def device_path(source: str) -> str | None:
    """camera_node の source（"0" や "/dev/video0"）→ デバイスのパス．Webカメラでなければ None"""
    if source.isdigit():
        return f"/dev/video{source}"
    if source.startswith(("/dev/video", "/dev/v4l/")):
        return source
    return None


def _key(name: str) -> str:
    return name.lower().replace(",", "").replace(" ", "_")


def list_controls(fd: int) -> dict[str, dict]:
    """{名前: {id, type, min, max, step, default, inactive}}"""
    out, cid = {}, _NEXT
    while True:
        buf = bytearray(struct.pack(_QFMT, cid, 0, b"", 0, 0, 0, 0, 0, 0, 0))
        try:
            fcntl.ioctl(fd, _QUERYCTRL, buf)
        except OSError:
            return out
        id_, typ, name, mn, mx, step, dflt, flags, _, _ = struct.unpack(_QFMT, buf)
        cid = id_ | _NEXT
        if typ == 6 or flags & 0x1:  # 見出し（class）と無効な項目は飛ばす
            continue
        out[_key(name.split(b"\0")[0].decode())] = {
            "id": id_, "type": _TYPES.get(typ, str(typ)), "min": mn, "max": mx, "step": step, "default": dflt,
            "inactive": bool(flags & 0x10)}


def get(fd: int, cid: int) -> int:
    buf = bytearray(struct.pack("Ii", cid, 0))
    fcntl.ioctl(fd, _G_CTRL, buf)
    return struct.unpack("Ii", buf)[1]


def _menu(fd: int, cid: int, mn: int, mx: int) -> dict[int, str]:
    out = {}
    for i in range(mn, mx + 1):
        buf = bytearray(struct.pack("II32sI", cid, i, b"", 0))
        try:
            fcntl.ioctl(fd, _QUERYMENU, buf)
            out[i] = struct.unpack("II32sI", buf)[2].split(b"\0")[0].decode()
        except OSError:
            pass
    return out


def parse(spec: str) -> list[tuple[str, int]]:
    """"a=1,b=2" や "a=1 b=2" → [(a, 1), (b, 2)]"""
    items = [s for s in spec.replace(",", " ").split() if s]
    return [(k.strip(), int(v)) for k, v in (s.split("=", 1) for s in items)]


def apply(device: str, spec: str | list[tuple[str, int]]) -> list[str]:
    """設定を順に書き，結果を文字列で返す．知らない名前や書けない値は "失敗" として返す（例外にしない）．
    露光の時間は auto_exposure を手動（1）にしてから書く必要があるので，指定の順に書く．"""
    pairs = parse(spec) if isinstance(spec, str) else spec
    if not pairs:
        return []
    fd = os.open(device, os.O_RDWR)
    try:
        ctrls = list_controls(fd)
        out = []
        for name, value in pairs:
            c = ctrls.get(name)
            if c is None:
                out.append(f"{name}: この名前の項目がない")
                continue
            try:
                fcntl.ioctl(fd, _S_CTRL, bytearray(struct.pack("Ii", c["id"], value)))
                out.append(f"{name}={get(fd, c['id'])}")
            except OSError as e:
                out.append(f"{name}={value}: 失敗（{e.strerror}）")
        return out
    finally:
        os.close(fd)


def main(argv: list[str] | None = None) -> None:
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return
    dev = device_path(argv[0]) or argv[0]
    if len(argv) > 1:
        for line in apply(dev, " ".join(argv[1:])):
            print(line)
        return
    fd = os.open(dev, os.O_RDWR)
    try:
        for name, c in list_controls(fd).items():
            extra = f" {_menu(fd, c['id'], c['min'], c['max'])}" if c["type"] == "menu" else ""
            ro = " (inactive)" if c["inactive"] else ""
            print(f"{name:34s} {c['type']:5s} min={c['min']} max={c['max']} step={c['step']} "
                  f"default={c['default']} value={get(fd, c['id'])}{ro}{extra}")
    finally:
        os.close(fd)


if __name__ == "__main__":
    main()
