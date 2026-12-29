#!/usr/bin/env python3
"""The idle screen's picture and wordmark, as fpvOS makes them, in assets/idle_bg.bin. Needs Pillow.

bake_bg.py background.png service/hud_font/ChakraPetch-SemiBold.ttf assets/idle_bg.bin

The picture is br-external/board/ascent-vrx-pro/rootfs-overlay/etc/kestrel/background.png of github.com/gehee/fpvOS
(GPL-3.0), a byte a pixel: stored as RGB it would take 6 MB of the install's RAM. The wordmark's size is fpvOS's
(hud/osd_images.cpp, hud/hud_idle.cpp): the largest whose ink fits 1024 x 133 of a 2048 x 256 texture drawn
0.3315 of the screen high.
"""
import gzip
import struct
import sys

from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
SCALE = 0.3315 * H / 256
picture = Image.open(sys.argv[1]).convert("RGB").resize((W, H), Image.LANCZOS)
paletted = picture.quantize(256, dither=Image.Dither.FLOYDSTEINBERG)
colours = bytes(paletted.getpalette()[:768]).ljust(768, b"\0")

size = 400
while True:
    font = ImageFont.truetype(sys.argv[2], size)
    l, t, r, b = font.getbbox("fpvOS")
    if r - l <= 1024 * SCALE and b - t <= 256 * 0.52 * SCALE:
        break
    size -= 1
masks = []
for text, x in (("fpv", 0), ("OS", font.getlength("fpv"))):
    mask = Image.new("L", (r - l, b - t))
    ImageDraw.Draw(mask).text((x - l, -t), text, 255, font)
    masks.append(mask.tobytes())
with gzip.GzipFile(sys.argv[3], "wb", mtime=0) as out:  # read through zlib
    out.write(struct.pack("<4sHH", b"FPBG", W, H) + colours + paletted.tobytes())
    out.write(struct.pack("<HH", r - l, b - t) + masks[0] + masks[1])
