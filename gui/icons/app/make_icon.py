#!/usr/bin/env python3
"""Draws jgnss's own icon: the Sky tab's plot, small. Needs Pillow.
Run it here to make jgnss_*.png (the window's) and jgnss.ico (the
Windows program's) again; both are kept in git, so a build doesn't run it."""
import math
from PIL import Image, ImageDraw

SIZES = [16, 20, 24, 32, 40, 48, 64, 128, 256]
BACK, RING, RIM = (14, 22, 72), (120, 135, 190), (214, 224, 250)
GREEN, YELLOW, BLUE, WHITE = (90, 200, 95), (253, 216, 53), (66, 165, 245), (255, 255, 255)
# azimuth, distance from the middle (0 overhead, 1 the horizon), colour
SATS = [(48, .56, GREEN), (150, .62, YELLOW), (262, .52, BLUE), (322, .74, GREEN)]


def draw(n):
    k = 16                                  # drawn 16 times too big, then shrunk
    N = n * k
    im = Image.new("RGBA", (N, N), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    c, small = N / 2, n <= 24

    def disc(x, y, r, fill=None, line=None, w=0):
        d.ellipse([x - r, y - r, x + r, y + r], fill=fill, outline=line, width=round(w))

    R = N / 2 - k * .25
    rim = max(k * 1.0, N * .035)
    disc(c, c, R, BACK, RIM, rim)
    line = max(k * .75, N * .014)
    r_in = R - rim
    for f in ([.52] if small else [.36, .68]):
        disc(c, c, r_in * f, None, RING, line)
    if not small:
        for dx, dy in ((1, 0), (0, 1)):
            d.line([c - dx * r_in, c - dy * r_in, c + dx * r_in, c + dy * r_in], fill=RING, width=round(line))
    s = r_in * (.25 if small else .175)
    for az, f, colour in SATS:
        a = math.radians(az)
        x, y = c + r_in * f * math.sin(a), c - r_in * f * math.cos(a)
        if not small:
            disc(x, y, s + max(k * .6, N * .014), WHITE)
        disc(x, y, s, colour)
    return im.resize((n, n), Image.LANCZOS)


if __name__ == "__main__":
    ims = {n: draw(n) for n in SIZES}
    for n in (16, 24, 32, 48, 64, 256):
        ims[n].save(f"jgnss_{n}.png", optimize=True)
    ims[256].save("jgnss.ico", sizes=[(n, n) for n in SIZES], append_images=[ims[n] for n in SIZES[:-1]])
