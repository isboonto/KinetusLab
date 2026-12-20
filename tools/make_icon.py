"""Draw the KinetusLab icon (a cart-pole on a blue tile) -> assets/icon.png and assets/icon.ico.

Usage (from mujoco_lab_rs/):  python tools/make_icon.py      (needs Pillow)
"""
from pathlib import Path

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parent.parent
S = 1024  # draw large, then downsample for smooth edges


def draw():
    im = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rounded_rectangle([40, 40, S - 40, S - 40], radius=200, fill=(28, 92, 196, 255))
    # rail
    d.rounded_rectangle([130, 735, S - 130, 765], radius=15, fill=(210, 222, 240, 255))
    # cart
    d.rounded_rectangle([330, 610, 694, 760], radius=40, fill=(255, 255, 255, 255))
    # pole (tilted) and bob
    pivot, tip = (512, 640), (680, 250)
    d.line([pivot, tip], fill=(40, 44, 52, 255), width=46)
    d.ellipse([pivot[0] - 38, pivot[1] - 38, pivot[0] + 38, pivot[1] + 38], fill=(40, 44, 52, 255))
    r = 105
    d.ellipse([tip[0] - r, tip[1] - r, tip[0] + r, tip[1] + r], fill=(255, 128, 30, 255))
    return im


def main():
    out = ROOT / "assets"
    out.mkdir(exist_ok=True)
    im = draw()
    im.resize((256, 256), Image.LANCZOS).save(out / "icon.png")
    im.resize((256, 256), Image.LANCZOS).save(
        out / "icon.ico", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
    print("wrote", out / "icon.png", "and", out / "icon.ico")


if __name__ == "__main__":
    main()
