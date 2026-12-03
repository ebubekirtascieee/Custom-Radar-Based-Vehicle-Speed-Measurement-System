#!/usr/bin/env python3
"""Report/slide figure: the rear plate at 18.8 m under three shutter times at 100 km/h, as the
camera sees it (top) and after Wiener deblurring with the smear known from the radar speed (bottom).
Each tile carries the OCR reading (FastALPR detector + Turkish-constrained decoding).

Input: blur_crops/deblur_18.8m_{0.5,5,8}px.png, written by
    python blur_video.py --deblur --nsr 0.003 --noise 2 --save-crops
(each PNG = camera crop on top, deblurred crop below, 600 x 200 px each, nearest-neighbour zoom).
Output: fig_blur_comparison.png (300 dpi) and .pdf.
"""
from pathlib import Path

import cv2
import matplotlib
import matplotlib.pyplot as plt

from tr_plate_decode import TurkishPlateReader

HERE = Path(__file__).resolve().parent
TRUTH = "34OZU401"
PANELS = [("0.5", "1/7500 s"), ("5", "1/750 s"), ("8", "1/470 s")]
INK, MUTED, GOOD, BAD = "#1F2937", "#6B7280", "#3E9A5C", "#C2410C"

matplotlib.rcParams.update({"font.family": "Noto Sans", "font.size": 9, "text.color": INK})


def show(s):
    """Plate string with the usual spaces: 34OZU401 -> 34 OZU 401."""
    i = 2
    while i < len(s) and s[i].isalpha():
        i += 1
    return f"{s[:2]} {s[2:i]} {s[i:]}"


def main():
    reader = TurkishPlateReader()
    fig, axes = plt.subplots(2, 3, figsize=(7.2, 2.55), gridspec_kw=dict(hspace=0.55, wspace=0.06))
    for col, (blur, shutter) in enumerate(PANELS):
        both = cv2.imread(str(HERE / f"blur_crops/deblur_18.8m_{blur}px.png"))
        h = both.shape[0] // 2
        for row, img in enumerate((both[:h], both[h:])):
            res = reader.read(img)
            ax = axes[row, col]
            ax.imshow(cv2.cvtColor(img[:, 60:-60], cv2.COLOR_BGR2RGB), interpolation="nearest")
            ax.set_xticks([]), ax.set_yticks([])
            for s in ax.spines.values():
                s.set_color("#D5D9E0")
            if res:
                r = max(res, key=lambda r: r["p_turkish"])
                ok = r["turkish"] == TRUTH and r["p_turkish"] > 0.5
                label = f'{show(r["turkish"])}   p = {r["p_turkish"]:.2f}'
            else:
                ok, label = False, "no plate found"
            ax.set_xlabel(("✓  " if ok else "✗  ") + label, color=GOOD if ok else BAD, fontsize=8.5,
                          fontfamily="DejaVu Sans Mono" if res else None, labelpad=3)
            if row == 0:
                ax.set_title(f"{blur} px blur  ", fontsize=10, fontweight="semibold", loc="left", pad=4)
                ax.set_title(f"shutter {shutter}", fontsize=8.5, color=MUTED, loc="right", pad=4)
        print(blur, "px done")
    axes[0, 0].set_ylabel("camera", fontsize=9, color=MUTED)
    axes[1, 0].set_ylabel("deblurred", fontsize=9, color=MUTED)
    for ext in ("png", "pdf"):
        fig.savefig(HERE / f"fig_blur_comparison.{ext}", dpi=300, bbox_inches="tight", facecolor="white")
    print("wrote fig_blur_comparison.png / .pdf")


if __name__ == "__main__":
    main()
