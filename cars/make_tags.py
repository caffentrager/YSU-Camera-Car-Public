#!/usr/bin/env python3
"""Print sheets for AprilTag 36h11 tags at an exact size, each with the white margin the detector needs.

    python make_tags.py --preset signs7 --size-mm 60 --pdf tags_7_60mm.pdf          # the 7 tags, A4 pages, true size
    python make_tags.py --preset signs7 --size-mm 40 --pdf tags_7_40mm.pdf          # smaller
    python make_tags.py --ids 10 --size-mm 60 --dpi 600 --out car1_rear_id10.png    # one tag as a PNG (print resolution inside)
    python make_tags.py --ids 4 5 --labels "좌" "우" --size-mm 50 --pdf my.pdf

Print the PDF at 100 % ("actual size", no "fit to page"), matte paper, then measure a black square with a ruler: that
number (in metres) is TAG_SIZE_M on the bench. The distance measurement is only as good as that number and FOCAL_PX.
Labels are drawn with Pillow when it is installed (Korean needs a font such as Malgun Gothic); otherwise only "id N".

Ids: 0 = pause (stop, then drive on)  1 = halt  2 = slow  3 = fast   (command tags beside the track, tags.py)
     4 = left  5 = right  6 = straight                              (direction tags, for a junction; not used by cars/ yet)
     10 / 11 / 12 = car1 / car2 / car3 (on the back of the car)
"""
import argparse
import struct
import zlib

import cv2
import numpy as np

from tags import FAMILY

PRESETS = {      # the 7 tags: left, right, straight, pause, car1, car2, car3
    "signs7": [(4, "좌"), (5, "우"), (6, "직진"), (0, "일시정지"), (10, "1호"), (11, "2호"), (12, "3호")],
}
FONTS = ["C:/Windows/Fonts/malgun.ttf", "C:/Windows/Fonts/malgunbd.ttf", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
         "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/System/Library/Fonts/AppleSDGothicNeo.ttc"]


def set_png_dpi(path, dpi):
    """Write the print resolution (pHYs chunk) into the PNG: without it printers guess 72/96 dpi and the tag comes out
    at the wrong size. Plain bytes, no extra library."""
    d = open(path, "rb").read()
    ppm = int(round(dpi / 0.0254))
    body = b"pHYs" + struct.pack(">IIB", ppm, ppm, 1)
    chunk = struct.pack(">I", 9) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)
    i = 8 + 8 + 13 + 4                                  # signature, IHDR chunk (length + type + 13 data + crc)
    if d[i + 4:i + 8] == b"pHYs":
        return
    open(path, "wb").write(d[:i] + chunk + d[i:])


def draw_label(cell, text, x, y, size_px):
    """Text under the tag. Pillow + a Korean font when available, else OpenCV's ASCII font (the id part only)."""
    try:
        from PIL import Image, ImageDraw, ImageFont
        font = None
        for f in FONTS:
            try:
                font = ImageFont.truetype(f, size_px)
                break
            except OSError:
                pass
        if font is not None:
            img = Image.fromarray(cell)
            ImageDraw.Draw(img).text((x, y), text, fill=0, font=font)
            cell[:] = np.asarray(img)
            return
    except ImportError:
        pass
    ascii_text = text.encode("ascii", "ignore").decode().strip() or "tag"
    cv2.putText(cell, ascii_text, (x, y + size_px), cv2.FONT_HERSHEY_SIMPLEX, size_px / 40, 0, 2, cv2.LINE_AA)


def make_cell(dictionary, tid, label, side, dpi):
    margin = side // 4                                  # white quiet zone around the tag (at least one module = side / 8)
    label_h = int(round(8 / 25.4 * dpi))
    w, h = side + 2 * margin, side + 2 * margin + label_h
    cell = np.full((h, w), 255, np.uint8)
    cell[margin:margin + side, margin:margin + side] = cv2.aruco.generateImageMarker(dictionary, tid, side)
    mm = side / dpi * 25.4
    text = f"{label}  id {tid}  {mm:.0f} mm" if label else f"id {tid}  {mm:.1f} mm"
    draw_label(cell, text, margin, side + margin + int(label_h * 0.1), int(label_h * 0.6))
    cv2.rectangle(cell, (0, 0), (w - 1, h - 1), 200, 1)                                   # cut line
    return cell


def grid(cells, per_row):
    ch, cw = cells[0].shape
    rows = -(-len(cells) // per_row)
    sheet = np.full((rows * ch, min(len(cells), per_row) * cw), 255, np.uint8)
    for k, c in enumerate(cells):
        r, col = divmod(k, per_row)
        sheet[r * ch:(r + 1) * ch, col * cw:(col + 1) * cw] = c
    return sheet


def a4_pages(cells, dpi, margin_mm=8.0):
    """Fill A4 portrait pages with the cells at true size, as many per page as fit; returns a list of page arrays."""
    from PIL import Image
    W, H = int(210 / 25.4 * dpi), int(297 / 25.4 * dpi)
    m = int(margin_mm / 25.4 * dpi)
    ch, cw = cells[0].shape
    per_row, per_col = (W - 2 * m) // cw, (H - 2 * m) // ch
    if per_row < 1 or per_col < 1:
        raise SystemExit(f"one tag cell ({cw / dpi * 25.4:.0f} x {ch / dpi * 25.4:.0f} mm) does not fit on A4: use a smaller --size-mm")
    n = per_row * per_col
    pages = []
    for p0 in range(0, len(cells), n):
        page = np.full((H, W), 255, np.uint8)
        block = grid(cells[p0:p0 + n], per_row)
        x0 = (W - block.shape[1]) // 2
        page[m:m + block.shape[0], x0:x0 + block.shape[1]] = block
        pages.append(Image.fromarray(page))
    return pages, per_row, per_col


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--preset", choices=sorted(PRESETS), help="a ready-made set: signs7 = left, right, straight, pause, car1, car2, car3")
    ap.add_argument("--ids", type=int, nargs="+", default=None)
    ap.add_argument("--labels", nargs="+", help="a name per id, printed under the tag")
    ap.add_argument("--size-mm", type=float, default=60.0, help="side of the black square (default 60)")
    ap.add_argument("--dpi", type=int, default=600)
    ap.add_argument("--out", help="one PNG with all tags in a grid (print resolution embedded)")
    ap.add_argument("--per-row", type=int, default=3, help="tags per row in the PNG grid")
    ap.add_argument("--pdf", help="A4 portrait pages at true size (needs Pillow), several pages if they do not fit on one")
    a = ap.parse_args()

    if a.preset:
        items = PRESETS[a.preset]
    else:
        ids = a.ids if a.ids else [10, 11, 12]
        labels = a.labels or [""] * len(ids)
        if len(labels) != len(ids):
            ap.error("--labels needs one name per id")
        items = list(zip(ids, labels))
    side = int(round(a.size_mm / 25.4 * a.dpi))
    side -= side % 8                                    # the marker is 8x8 modules: whole pixels per module keep it sharp
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILY))
    cells = [make_cell(dictionary, tid, label, side, a.dpi) for tid, label in items]
    real = side / a.dpi * 25.4
    if a.out:
        cv2.imwrite(a.out, grid(cells, a.per_row))
        set_png_dpi(a.out, a.dpi)
        print(f"{a.out}: {len(cells)} tag(s), black square {real:.1f} mm at {a.dpi} dpi")
    if a.pdf:
        pages, pr, pc = a4_pages(cells, a.dpi)
        pages[0].save(a.pdf, "PDF", resolution=float(a.dpi), save_all=True, append_images=pages[1:])
        print(f"{a.pdf}: {len(cells)} tag(s), black square {real:.1f} mm, {pr} x {pc} per A4 page, {len(pages)} page(s)")
    if not (a.out or a.pdf):
        ap.error("give --out and/or --pdf")


if __name__ == "__main__":
    main()
