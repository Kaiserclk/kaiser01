#!/usr/bin/env python3
"""生成 LCD/OLED 用的等宽点阵字库

用法:
    python3 tools/gen_font.py --w 6  --h 8  --name font6x8  > src/font6x8.c
    python3 tools/gen_font.py --w 8  --h 16 --name font8x16 > src/font8x16.c

取模方式: 纵向取模, 低位在上 (bit0 = 最上一行)。
每个字形 = W 列, 每列 H 位; H<=8 用 uint8_t, H>8 用 uint16_t。
"""
import argparse
from PIL import Image, ImageDraw, ImageFont

# 优先用像素字体 Terminus: 8px 下正好铺满 6x8 格子, 字形清晰无锯齿
FONT_CANDIDATES = [
    "/usr/share/fonts/truetype/terminus/TerminusTTF-4.46.0.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
    "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
]

# 命中像素字体时不居中, 直接左上角对齐(它的度量就是为整格设计的)
PIXEL_FONTS = ("Terminus",)

FIRST, LAST = 0x20, 0x7E


def load_font(px):
    for path in FONT_CANDIDATES:
        try:
            return ImageFont.truetype(path, px), path
        except OSError:
            continue
    raise SystemExit("找不到等宽字体, 请安装 fonts-dejavu-core / fonts-terminus")


def render(font, ch, w, h, pixel_font):
    img = Image.new("1", (w, h), 0)
    d = ImageDraw.Draw(img)
    if pixel_font:
        d.text((0, 0), ch, font=font, fill=1)
    else:
        bbox = d.textbbox((0, 0), ch, font=font)
        gw = bbox[2] - bbox[0]
        gh = bbox[3] - bbox[1]
        d.text(((w - gw) / 2 - bbox[0], (h - gh) / 2 - bbox[1]), ch, font=font, fill=1)
    cols = []
    for x in range(w):
        bits = 0
        for y in range(h):
            if img.getpixel((x, y)):
                bits |= (1 << y)
        cols.append(bits)
    return cols


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--w", type=int, default=6)
    ap.add_argument("--h", type=int, default=8)
    ap.add_argument("--name", default=None)
    ap.add_argument("--px", type=int, default=None, help="字体像素大小, 默认 h-3")
    args = ap.parse_args()

    w, h = args.w, args.h
    name = args.name or f"font{w}x{h}"
    px = args.px or h
    ctype = "uint16_t" if h > 8 else "uint8_t"
    fmt = "0x%04X" if h > 8 else "0x%02X"

    font, font_path = load_font(px)
    pixel_font = any(k in font_path for k in PIXEL_FONTS)
    out = []
    out.append(f"/* 自动生成: {w}x{h} ASCII 点阵字库, 纵向取模, 低位在上 (bit0 = 最上一行)")
    out.append(f" * 由 tools/gen_font.py 用 {font_path.rsplit('/', 1)[-1]} {px}px 渲染生成, 勿手工修改 */")
    out.append(f'#include "{name}.h"\n')
    out.append(f"const {ctype} {name}_data[][{w}] = {{")
    for code in range(FIRST, LAST + 1):
        ch = chr(code)
        cols = render(font, ch, w, h, pixel_font)
        body = ", ".join(fmt % c for c in cols)
        out.append(f"    [{code - FIRST:3d}] = {{{body}}},  /* '{ch}' */")
    out.append("};")
    out.append("")
    out.append(f"const uint8_t {name}_first = 0x{FIRST:02X};")
    out.append(f"const uint8_t {name}_last  = 0x{LAST:02X};")
    print("\n".join(out))


if __name__ == "__main__":
    main()