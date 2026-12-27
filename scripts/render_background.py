# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
"""Draws the 360 degree picture that SteamVR shows around you when no game runs. Usage: render_background.py out.png"""
import sys
import numpy as np
from PIL import Image

W, H, BAND = 6144, 3072, 256
EYE = 1.7  # metres above the floor, the same as steamvr.backgroundCameraHeight
rng = np.random.default_rng(7)


def mix(a, b, t):
    return a + (b - a) * t[..., None]


def smooth(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def color(hexa):
    c = np.array([int(hexa[i:i + 2], 16) for i in (0, 2, 4)], np.float32) / 255
    return c ** 2.2


ZENITH, HIGH, LOW, HORIZON = color("070b1c"), color("14234a"), color("3f5f93"), color("c48f74")
FLOOR_NEAR, FLOOR_FAR, LINE = color("0c1222"), color("35507c"), color("7fc4e8")


def lines(coord, spacing, width, footprint):
    """Coverage of lines at multiples of spacing, box filtered over one pixel's footprint."""
    d = np.abs((coord / spacing + 0.5) % 1.0 - 0.5) * spacing
    w = np.maximum(footprint, 1e-6)
    cover = np.clip((width / 2 + w / 2 - d) / w, 0, 1) * np.minimum(1, width / w)
    return cover


out = np.empty((H, W, 3), np.uint8)
azimuth = ((np.arange(W, dtype=np.float32) + 0.5) / W - 0.5) * 2 * np.pi
sin_a, cos_a = np.sin(azimuth)[None], np.cos(azimuth)[None]
step = np.pi / H
stars = rng.random((420, 4))
for top in range(0, H, BAND):
    e = (0.5 - (np.arange(top, top + BAND, dtype=np.float32) + 0.5) / H) * np.pi
    e = e[:, None]
    deg = np.degrees(e) * np.ones_like(sin_a)
    img = mix(HORIZON, LOW, smooth(0, 9, deg))
    img = mix(img, HIGH, smooth(5, 38, deg))
    img = mix(img, ZENITH, smooth(28, 85, deg))
    if e.min() < 0:
        below = np.maximum(-e, 1e-4)
        r = EYE / np.tan(below)
        x, z = r * sin_a, r * cos_a
        dr = EYE / np.sin(below) ** 2 * step  # along the view, metres per pixel
        dt = np.maximum(r, 0.05) * 2 * np.pi / W  # across
        fx = np.abs(sin_a) * dr + np.abs(cos_a) * dt
        fz = np.abs(cos_a) * dr + np.abs(sin_a) * dt
        fade = np.exp(-r / 14)
        minor = np.maximum(lines(x, 1, 0.012, fx), lines(z, 1, 0.012, fz)) * fade * 0.55
        major = np.maximum(lines(x, 5, 0.022, fx), lines(z, 5, 0.022, fz)) * np.exp(-r / 40) * 0.9
        one = np.ones_like(sin_a)
        floor = mix(FLOOR_NEAR, FLOOR_FAR, smooth(1, 45, r) * one)
        floor = mix(floor, LINE, np.clip(np.maximum(minor, major), 0, 1))
        floor = mix(floor, HORIZON, np.exp(-np.degrees(below) / 0.9) * one)
        img = np.where((e < 0)[..., None], floor, img)
    # A soft glow ahead, so that forward is easy to find.
    glow = np.exp(-(np.degrees(azimuth)[None] / 38) ** 2 - (deg / 9) ** 2)
    img = img + glow[..., None] * color("ffb27a") * 0.28
    rows = np.degrees(e[:, 0])
    for a, h, b, s in stars:
        height = 18 + 68 * h ** 0.8
        if rows[-1] - 0.3 < height < rows[0] + 0.3:
            px, py = a * W, (0.5 - height / 180) * H - top
            stretch = 1 / np.cos(np.radians(height))
            half = int(4 * stretch) + 1
            cols = np.arange(int(px) - half, int(px) + half + 1)
            ys = np.arange(max(0, int(py) - 4), min(BAND, int(py) + 5))
            if len(ys):
                size = 0.7 + 0.6 * s
                spot = np.exp(-(((cols - px) / stretch) ** 2)[None] / size ** 2 - ((ys - py) ** 2)[:, None] / size ** 2)
                fadein = smooth(18, 35, np.float32(height))
                img[ys[:, None], (cols % W)[None]] += spot[..., None] * (0.12 + 0.5 * b * b) * fadein
    srgb = np.clip(img, 0, 1) ** (1 / 2.2) * 255
    # Noise of one step hides banding in the slow gradients.
    out[top:top + BAND] = np.clip(srgb + rng.random(srgb.shape[:2])[..., None], 0, 255).astype(np.uint8)

Image.fromarray(out).save(sys.argv[1], optimize=True)
