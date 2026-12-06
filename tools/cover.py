#!/usr/bin/env python3
"""Draw the release cover: a CDU bezel showing a real firmware screenshot, plus title text.
usage: cover.py SCREEN.ppm OUT.png FONT_DIR"""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageFilter

scr_path, out, fd = sys.argv[1], sys.argv[2], sys.argv[3]
W, H = 1280, 720
img = Image.new("RGB", (W, H))
d = ImageDraw.Draw(img)
# night cockpit background: vertical gradient
for y in range(H):
    t = y / H
    d.line([(0, y), (W, y)], fill=(int(14 + 10 * t), int(18 + 10 * t), int(24 + 12 * t)))
# faint glare panel lines
for x in range(0, W, 64):
    d.line([(x, 0), (x, H)], fill=(24, 30, 38))

F = lambda name, px: ImageFont.truetype(f"{fd}/{name}.ttf", px)

# ---- bezel
bx, by, bw, bh = 600, 70, 620, 580
shadow = Image.new("L", (W, H), 0)
ImageDraw.Draw(shadow).rounded_rectangle([bx + 10, by + 24, bx + bw + 10, by + bh + 24], 40, fill=170)
shadow = shadow.filter(ImageFilter.GaussianBlur(22))
img.paste((0, 0, 0), (0, 0), shadow)
bez = Image.new("RGB", (bw, bh))
bd = ImageDraw.Draw(bez)
for y in range(bh):
    t = y / bh
    c = int(78 - 30 * t)
    bd.line([(0, y), (bw, y)], fill=(c, c + 3, c + 6))
mask = Image.new("L", (bw, bh), 0)
ImageDraw.Draw(mask).rounded_rectangle([0, 0, bw - 1, bh - 1], 36, fill=255)
img.paste(bez, (bx, by), mask)
d.rounded_rectangle([bx, by, bx + bw - 1, by + bh - 1], 36, outline=(120, 126, 132), width=2)

# screen: firmware screenshot at 2x, nearest neighbour for crisp pixels
scr = Image.open(scr_path).resize((480, 270), Image.NEAREST)
sx, sy = bx + (bw - 480) // 2, by + 44
d.rounded_rectangle([sx - 10, sy - 10, sx + 490, sy + 280], 8, fill=(20, 22, 24), outline=(96, 100, 106), width=3)
img.paste(scr, (sx, sy))
# line-select keys aligned with the six data rows
rows = [24.5 + 19 * i for i in range(6)]
for r in rows:
    yy = sy + int(r * 2)
    for xx in (bx + 22, bx + bw - 22 - 34):
        d.rounded_rectangle([xx, yy - 9, xx + 34, yy + 9], 4, fill=(70, 74, 79), outline=(30, 32, 34))
        d.line([(xx + 8, yy), (xx + 26, yy)], fill=(200, 205, 200), width=2)
# function keys
labels = [["INIT\nREF", "RTE", "CLB", "CRZ", "DES"], ["MENU", "LEGS", "DEP\nARR", "HOLD", "PROG"], ["N1\nLIMIT", "FIX", "PREV\nPAGE", "NEXT\nPAGE", "EXEC"]]
kf = F("B612-Bold", 15)
kw, kh, gap = 92, 52, 14
x0 = bx + (bw - (5 * kw + 4 * gap)) // 2
for j, row in enumerate(labels):
    for i, lab in enumerate(row):
        x, y = x0 + i * (kw + gap), sy + 300 + j * (kh + 14)
        d.rounded_rectangle([x, y + 4, x + kw, y + kh + 4], 8, fill=(22, 23, 25))
        d.rounded_rectangle([x, y, x + kw, y + kh], 8, fill=(58, 62, 66), outline=(110, 116, 122))
        if lab == "EXEC":
            d.rounded_rectangle([x + 22, y + 7, x + kw - 22, y + 13], 3, fill=(246, 242, 206))
        d.multiline_text((x + kw / 2, y + kh / 2 + (4 if lab == "EXEC" else 0)), lab, font=kf, fill=(236, 238, 234), anchor="mm", align="center", spacing=1)

# ---- text
d.text((70, 150), "CDU737", font=F("B612-Bold", 110), fill=(240, 244, 240))
d.text((74, 280), "Boeing 737 FMC CDU simulator", font=F("B612-Bold", 30), fill=(95, 216, 239))
d.text((74, 322), "for M5Stack Cardputer ADV", font=F("B612-Regular", 28), fill=(190, 200, 196))
feats = ["GPS position, time & waypoint sequencing", "Import X-Plane FMS / Garmin FPL / text routes",
         "RTE · LEGS · PERF · N1 · TAKEOFF · PROG · HOLD"]
ff = F("B612-Regular", 20)
for i, t in enumerate(feats):
    y = 410 + i * 44
    d.rectangle([76, y + 7, 86, y + 17], fill=(75, 227, 122))
    d.text((102, y), t, font=ff, fill=(222, 228, 224))
d.text((74, 600), "github.com/INLEI12138/Cardputer-ADV-CDU737", font=F("B612-Regular", 18), fill=(130, 142, 136))
img.save(out, optimize=True)
