#!/usr/bin/env python3
"""Put a Turkish licence plate on every CARLA 0.9.16 car by replacing the cooked plate texture.

CARLA's packaged build keeps its content as loose cooked files. Most cars draw their plate with
MI_LicensePLate -> T_LicensePlate_d (512x512 DXT5, US 2:1 plate in rows ~147-387). This script
draws a Turkish 520x110 mm plate onto a dark bracket in that area, encodes it as DXT5 with a full
mip chain, injects it into the .uasset/.uexp/.ubulk with UE4-DDS-Tools and copies the result
into the CARLA install. Restart CARLA afterwards. All cars share the texture, so they all carry
the same number (Charger 2020 and Ford Crown have their own plate materials and keep theirs).

    python carla_plate_mod.py install "34 OZU 401"
    python carla_plate_mod.py preview "06 ABC 1234"      # only writes plate_mod_preview.png
    python carla_plate_mod.py restore                    # put the original CARLA plate back

Needs: Pillow >= 11 (DXT5 writer), UE4-DDS-Tools (https://github.com/matyalatte/UE4-DDS-Tools)
at --tool, and the backup made on first install in sim/carla_mod_backup/.
"""
import argparse
import io
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

CARLA = Path(os.environ.get("CARLA_ROOT", "/mnt/mc/CARLA_0.9.16"))  # set CARLA_ROOT to your install
PLATE_DIR = CARLA / "CarlaUE4/Content/Carla/Static/GenericMaterials/Licenseplates"
NAME = "T_LicensePlate_d"
HERE = Path(__file__).resolve().parent
BACKUP = HERE / "carla_mod_backup/Licenseplates"
FONT = "/usr/share/fonts/TTF/DejaVuSansCondensed-Bold.ttf"
TR_BLUE = (0, 61, 165)

# where the US plate sits in the 512x512 texture (measured from the original alpha mask)
X0, X1, Y0, Y1 = 9, 502, 147, 387


def turkish_plate(text, w, h):
    """520 x 110 mm Turkish plate at w x h px: blue TR strip, black condensed characters."""
    s = 4                                    # draw 4x larger, then downsample (anti-aliasing)
    W, H = w * s, h * s
    img = Image.new("RGB", (W, H), (246, 246, 244))
    d = ImageDraw.Draw(img)
    band = round(W * 40 / 520)              # 40 mm blue strip
    r = round(H * 0.08)
    d.rounded_rectangle([0, 0, W - 1, H - 1], radius=r, fill=(246, 246, 244), outline=(20, 20, 20), width=3 * s)
    d.rounded_rectangle([3 * s, 3 * s, band, H - 1 - 3 * s], radius=r, fill=TR_BLUE)
    d.rectangle([band - r, 3 * s, band, H - 1 - 3 * s], fill=TR_BLUE)
    d.text((band / 2 + 1.5 * s, H * 0.80), "TR", fill="white", anchor="mm",
           font=ImageFont.truetype(FONT, round(H * 0.22)))
    # characters: ~75 mm tall on a 110 mm plate, fitted into the white area
    size = round(H * 0.95)
    avail = W - band - 2 * 14 * s
    while True:
        f = ImageFont.truetype(FONT, size)
        x0, y0, x1, y1 = d.textbbox((0, 0), text, font=f)
        if (y1 - y0) <= H * 0.68 and (x1 - x0) <= avail:
            break
        size -= 1
    d.text((band + (W - band) / 2, H / 2), text, fill=(15, 15, 15), anchor="mm", font=f)
    return img.resize((w, h), Image.LANCZOS)


def build_texture(text, orig_rgba):
    """512x512 RGBA: dark bracket in the US plate area with the Turkish plate centred on it."""
    a = orig_rgba.copy()
    alpha = a[..., 3].copy()
    a[..., :3] = 28                                         # bracket colour (black plastic)
    tex = Image.fromarray(a, "RGBA")
    pw = (X1 - X0) - 56                                  # margin: the mesh UVs crop the outer ~20 px
    ph = round(pw * 110 / 520)
    plate = turkish_plate(text, pw, ph)
    px = X0 + 28
    py = (Y0 + Y1) // 2 - ph // 2
    tex.paste(plate, (px, py))
    # light grain so it isn't perfectly flat
    rgb = np.asarray(tex.convert("RGB")).astype(np.int16)
    rng = np.random.default_rng(401)
    rgb = np.clip(rgb + rng.normal(0, 2.0, rgb.shape), 0, 255).astype(np.uint8)
    out = np.dstack([rgb, alpha])
    return Image.fromarray(out, "RGBA")


def dxt5_bytes(img):
    """Raw DXT5 block data of one mip level (Pillow writes a 128-byte DDS header first)."""
    w, h = img.size
    if w < 4 or h < 4:                                      # smallest DXT block is 4x4
        img = img.resize((max(4, w), max(4, h)), Image.BOX)
    buf = io.BytesIO()
    img.save(buf, "DDS", pixel_format="DXT5")
    data = buf.getvalue()
    assert data[:4] == b"DDS " and data[84:88] == b"DXT5", "unexpected DDS header from Pillow"
    return data[128:]


def write_dds(img, header_src, path):
    """DDS with the original header (512x512, DXT5, 10 mips) and our own mip chain."""
    raw = Path(header_src).read_bytes()
    if raw[84:88] == b"DX10":                               # 148-byte header, DXGI BC3 (77/78)
        assert struct.unpack_from("<I", raw, 128)[0] in (77, 78), "original is not BC3/DXT5"
        header = raw[:148]
    else:
        assert raw[84:88] == b"DXT5", "original is not DXT5"
        header = raw[:128]
    mips = struct.unpack_from("<I", header, 28)[0]
    w, h = img.size
    data = bytearray()
    for _ in range(mips):
        data += dxt5_bytes(img.resize((w, h), Image.LANCZOS) if img.size != (w, h) else img)
        w, h = max(1, w // 2), max(1, h // 2)
    Path(path).write_bytes(header + bytes(data))
    expect = len(raw) - len(header)
    assert len(data) == expect, f"mip data {len(data)} B, original {expect} B"


def run_tool(tool, *args):
    cmd = [sys.executable, str(Path(tool) / "src/main.py"), *map(str, args), "--version=4.26"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode or "Success" not in r.stdout:
        sys.exit(f"UE4-DDS-Tools failed:\n{r.stdout}\n{r.stderr}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["install", "preview", "restore"])
    ap.add_argument("text", nargs="?", default="34 OZU 401")
    ap.add_argument("--tool", default=str(HERE / "tools/UE4-DDS-Tools"))
    args = ap.parse_args()

    if args.cmd == "restore":
        for f in BACKUP.glob(f"{NAME}.*"):
            shutil.copy2(f, PLATE_DIR / f.name)
        print("original CARLA plate restored; restart CARLA")
        return

    if not BACKUP.exists():
        BACKUP.mkdir(parents=True)
        for f in PLATE_DIR.glob(f"{NAME}.*"):
            shutil.copy2(f, BACKUP / f.name)

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        run_tool(args.tool, BACKUP / f"{NAME}.uasset", "--mode=export", "--export_as=dds", f"--save_folder={tmp}")
        orig_dds = tmp / f"{NAME}.dds"
        orig = np.asarray(Image.open(orig_dds).convert("RGBA"))
        tex = build_texture(args.text, orig)
        tex.save(HERE / "plate_mod_preview.png")
        print(f"preview: {HERE / 'plate_mod_preview.png'}")
        if args.cmd == "preview":
            return
        new_dds = tmp / "new" / f"{NAME}.dds"
        new_dds.parent.mkdir()
        write_dds(tex, orig_dds, new_dds)
        out = tmp / "out"
        run_tool(args.tool, BACKUP / f"{NAME}.uasset", new_dds, "--mode=inject", f"--save_folder={out}")
        files = list(out.rglob(f"{NAME}.*"))
        assert {f.suffix for f in files} >= {".uasset", ".uexp"}, files
        for f in files:
            shutil.copy2(f, PLATE_DIR / f.name)
            print(f"installed {f.name} ({f.stat().st_size} B)")
    print(f'plate "{args.text}" installed; restart CARLA to see it')


if __name__ == "__main__":
    main()
