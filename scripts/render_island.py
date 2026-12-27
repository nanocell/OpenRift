# Copyright 2026, Van Aarde Krynauw and OpenRift contributors
# SPDX-License-Identifier: BSL-1.0
"""Builds the low-poly island that SteamVR shows around you when no game runs.

Usage: blender -b --factory-startup -P render_island.py -- OUTPUT_FOLDER [--draft]

SteamVR's compositor draws one mesh with at most 65k vertices and one texture, without any light. So the light and
the shadows are calculated here with Cycles and stored in the texture. Everything is within 95 m, further away
there is no visible depth in a headset. Writes:
  stage/island.obj, .mtl, .png   the model, in metres, floor at 0, forward is -Z
  island.png                     the same scene as a 360 degree picture, for when the model cannot be shown
  stage/island.motion            the same triangles for OpenRift-Island, which draws them itself, and how each moves
  preview-*.png                  views of the finished model
"""
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Vector, geometry, noise

arguments = sys.argv[sys.argv.index("--") + 1:]
OUT, DRAFT = os.path.abspath(arguments[0]), "--draft" in arguments
STAGE = os.path.join(OUT, "stage")
os.makedirs(STAGE, exist_ok=True)

SIZE = 2048  # SteamVR compresses larger textures, which damages flat colours.
WATER = -0.32
SKY_RADIUS, SEA_RADIUS = 95.0, 93.0
EYE = 1.7
rng = np.random.default_rng(11)


def color(hexa):
    c = np.array([int(hexa[i:i + 2], 16) for i in (0, 2, 4)], float) / 255
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def smooth(a, b, x):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


def mix(a, b, t):
    return a + (b - a) * t


HAZE = color("cfe6ee")
SKY = [(-8, "cfe6ee"), (0, "cfe6ee"), (6, "b5dbea"), (18, "8cc6e3"), (40, "5ba3d4"), (90, "3478b8")]


def sky_color(degrees):
    heights = [s[0] for s in SKY]
    parts = np.array([color(s[1]) for s in SKY])
    return np.stack([np.interp(degrees, heights, parts[:, i]) for i in range(3)], -1)


# ------------------------------------------------------------------------------------------------ triangles
# Blender's axes: x right, y forward, z up.
triangles, colors, hazes, ghosts = [], [], [], []
# How the corners move in OpenRift-Island: a kind and three numbers for it, and a phase. See island_scene.cpp.
STILL, SWAY, SEA, CLOUD, BOAT = range(5)
still = lambda p: (STILL, 0, 0, 0, 0)
motion, motions = still, []


def haze_at(distance):
    return 0.62 * smooth(16, 92, distance)


def add(points, faces, face_color, vary=0.05, haze=None, ghost=False):
    """face_color is a colour or a function of the face's centre and normal. A ghost casts no shadow."""
    points = np.asarray(points, float)
    for face in faces:
        for k in range(1, len(face) - 1):
            tri = points[[face[0], face[k], face[k + 1]]]
            normal = np.cross(tri[1] - tri[0], tri[2] - tri[0])
            length = np.linalg.norm(normal)
            if length < 1e-7:
                continue
            centre = tri.mean(0)
            c = face_color(centre, normal / length) if callable(face_color) else face_color
            triangles.append(tri)
            motions.append([motion(p) for p in tri])
            colors.append(np.clip(c * (1 + rng.uniform(-vary, vary)), 0, 0.95))
            hazes.append(haze_at(math.hypot(centre[0], centre[1])) if haze is None else haze)
            ghosts.append(float(ghost))


def icosphere(level):
    import bmesh
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=level, radius=1)
    points = np.array([v.co[:] for v in bm.verts])
    faces = [[v.index for v in f.verts] for f in bm.faces]
    bm.free()
    return points, faces


BLOB, BLOB_FACES = icosphere(2)  # 80 faces
SMALL, SMALL_FACES = icosphere(1)  # 20 faces


def turned(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])


def rock(x, y, z, size, shade="9a9a98", flat=0.65, small=False):
    base, faces = (SMALL, SMALL_FACES) if small else (BLOB, BLOB_FACES)
    p = base * (1 + rng.uniform(-0.2, 0.2, (len(base), 1)))
    # Cut some sides off, for large flat faces.
    for _ in range(5):
        n = rng.normal(size=3)
        n /= np.linalg.norm(n)
        over = np.maximum(p @ n - rng.uniform(0.55, 0.8), 0)
        p = p - over[:, None] * n
    p = turned(p * size * np.array([rng.uniform(0.85, 1.35), 1, flat]), rng.uniform(0, 6.3))
    grey, warm = color(shade), color("b7ab98")
    add(p + [x, y, z + size * flat * (0.0 if small else 0.2)], faces, lambda c, n: mix(grey, warm, max(n[2], 0) * 0.6), 0.06)


def sway(x, y, z, height, amount):
    return lambda p: (SWAY, amount * min(1, max(0, (p[2] - z) / height)) ** 1.6, 0.35 * x + 0.2 * y, 0, 0)


def pine(x, y, z, height):
    global motion
    motion = sway(x, y, z, height, 0.022 * height)
    sides, tiers = 5, 3
    ring = lambda r, h, off, jag=0.0: [[x + math.cos(2 * math.pi * (i + off) / sides) * r * (1 + rng.uniform(-jag, jag)),
                                        y + math.sin(2 * math.pi * (i + off) / sides) * r * (1 + rng.uniform(-jag, jag)),
                                        z + h + rng.uniform(-jag, jag) * r * 0.4] for i in range(sides)]
    trunk = ring(height * 0.035, -height * 0.05, 0)[::2] + ring(height * 0.03, height * 0.25, 0)[::2]
    add(trunk, [[0, 1, 4, 3], [1, 2, 5, 4], [2, 0, 3, 5]], color("6d4a33"))
    dark, light = color("1f6b43"), color("3f9a55")
    for t in range(tiers):
        low, top = height * (0.16 + 0.25 * t), height * (0.55 + 0.225 * t)
        r = height * (0.25 - 0.062 * t)
        off = rng.random()
        points = ring(r, low, off, 0.12) + [[x, y, z + top], [x, y, z + low + r * 0.25]]
        faces = [[i, (i + 1) % sides, sides] for i in range(sides)] 
        add(points, faces, mix(dark, light, t / 2.5), 0.09)
    motion = still


def round_tree(x, y, z, height):
    global motion
    motion = sway(x, y, z, height, 0.018 * height)
    trunk = [[x + math.cos(a) * height * s, y + math.sin(a) * height * s, z + h * height]
             for s, h in ((0.05, -0.05), (0.035, 0.5)) for a in (0, 2.1, 4.2)]
    add(trunk, [[0, 1, 4, 3], [1, 2, 5, 4], [2, 0, 3, 5]], color("6d4a33"))
    for dx, dy, dz, r in ((0, 0, 0.68, 0.3), (0.2, 0.08, 0.55, 0.2)):
        p = BLOB * (1 + rng.uniform(-0.14, 0.14, (len(BLOB), 1))) * r * height * [1, 1, 0.9]
        add(p + [x + dx * height, y + dy * height, z + dz * height], BLOB_FACES,
            lambda c, n: mix(color("2f8a45"), color("63b152"), max(n[2], 0)), 0.07)
    motion = still


def palm(x, y, z, height, lean, direction):
    global motion
    trunk = motion = sway(x, y, z, height * 0.97, 0.075)
    rings, sides = 9, 6
    d = np.array([math.cos(direction), math.sin(direction), 0])
    points = []
    for i in range(rings):
        t = i / (rings - 1)
        centre = np.array([x, y, z - 0.15]) + d * lean * t ** 1.8 + [0, 0, height * t]
        r = 0.17 * (1 - 0.45 * t) * (1.25 if i == 0 else 1) * (1.07 if i % 2 else 0.95)
        points += [centre + [math.cos(2 * math.pi * k / sides + i * 0.3) * r,
                             math.sin(2 * math.pi * k / sides + i * 0.3) * r, 0] for k in range(sides)]
    faces = [[i * sides + k, i * sides + (k + 1) % sides, (i + 1) * sides + (k + 1) % sides, (i + 1) * sides + k]
             for i in range(rings - 1) for k in range(sides)]
    add(points, faces, color("9a7650"), 0.1)
    top = np.array(points[-sides:]).mean(0)
    for k in range(3):
        a = k * 2.1 + direction
        add(SMALL * 0.13 + top + [math.cos(a) * 0.16, math.sin(a) * 0.16, -0.1], SMALL_FACES, color("6b4a2e"))
    fronds, parts = 10, 6
    for f in range(fronds):
        a = 2 * math.pi * f / fronds + rng.uniform(-0.2, 0.2)
        length = height * rng.uniform(0.42, 0.52)
        rise, drop = rng.uniform(0.35, 0.75), rng.uniform(1.0, 1.45)
        out, side = np.array([math.cos(a), math.sin(a), 0]), np.array([-math.sin(a), math.cos(a), 0])
        spine, left, right = [], [], []
        for i in range(parts + 1):
            t = i / parts
            p = top + out * length * (t - 0.12 * t * t) + [0, 0, length * (rise * t - drop * t * t)]
            w = length * 0.17 * math.sin(math.pi * min(1, 0.12 + 0.88 * t)) ** 0.7 if i < parts else 0
            fold = [0, 0, -w * 0.55]
            spine.append(p)
            left.append(p + side * w + fold - out * w * 0.25 * (i % 2))
            right.append(p - side * w + fold - out * w * 0.25 * (i % 2))
        n = parts + 1
        motion = lambda p, a=a, length=length: (
            SWAY, 0.075, trunk(p)[2], 0.085 * min(1.2, math.hypot(p[0] - top[0], p[1] - top[1]) / length) ** 1.5, a * 2.3)
        faces = [q for i in range(parts) for q in ([i, i + 1, n + i + 1, n + i], [i + 1, i, 2 * n + i, 2 * n + i + 1])]
        add(spine + left + right, faces, mix(color("3f9447"), color("86bd4e"), rng.random() * 0.7), 0.09)
    motion = still


def box(centre, half, tint, angle=0.0, vary=0.08):
    corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float) * half
    faces = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
    add(turned(corners, angle) + centre, faces, tint, vary)


# ------------------------------------------------------------------------------------------------ the scene
def shore(angle):
    """Radius of the island where the sand meets the water."""
    return 9.6 + 1.3 * np.sin(2 * angle + 0.6) + 0.7 * np.sin(3 * angle + 2.1) + 0.35 * np.sin(5 * angle)


def sand_height(x, y):
    r, a = math.hypot(x, y), math.atan2(y, x)
    height = -0.75 * smooth(0.62, 1.3, r / (shore(a) * 1.075))  # Through the water at the shore.
    dunes = smooth(4.2, 6.8, r) * (1 - smooth(0.72, 0.98, r / shore(a)))
    behind = smooth(-0.2, 0.7, -math.sin(a))  # Low in front, for the view.
    height += dunes * (0.12 + 0.75 * behind) * (0.75 + 0.6 * noise.noise(Vector((x * 0.35, y * 0.35, 3))))
    # The floor of the room is level, with just enough relief to catch the light.
    return height + noise.noise(Vector((x * 1.3, y * 1.3, 9))) * mix(0.012, 0.045, smooth(3.2, 5.5, r))


def delaunay(points):
    result = geometry.delaunay_2d_cdt([Vector(p) for p in points], [], [], 0, 1e-5)
    return [v[:] for v in result[0]], [list(f) for f in result[2]]


def sand():
    points, r = [(0.05, 0.03)], 0.0
    while r < 13:
        step = 0.5 + 0.03 * r
        r += step
        count = int(2 * math.pi * r / step)
        off = rng.random()
        for i in range(count):
            a = 2 * math.pi * (i + off) / count
            jitter = rng.uniform(-0.3, 0.3, 2) * step
            points.append((r * math.cos(a) + jitter[0], r * math.sin(a) + jitter[1]))
    flat, faces = delaunay(points)
    solid = [(x, y, sand_height(x, y)) for x, y in flat]
    faces = [f for f in faces if max(solid[i][2] for i in f) > WATER - 0.05]
    dry, pale, wet = color("f3d2a0"), color("fce4c0"), color("cfa875")
    add(solid, faces, lambda c, n: mix(wet, mix(dry, pale, 0.5 + 0.5 * noise.noise(Vector(c) * 0.5)),
                                       smooth(WATER + 0.02, WATER + 0.16, c[2])), 0.035)


ISLETS = [  # x, y, radius, height, trees
    (-17, 25, 4.6, 1.7, 7), (15, 31, 6.0, 2.4, 10), (33, 17, 5.2, 2.0, 8), (-36, 10, 6.5, 2.8, 11),
    (-3, 47, 7.5, 2.6, 12), (-29, -21, 5.4, 2.2, 8), (24, -30, 6.2, 2.4, 9), (40, -8, 5.0, 1.6, 6), (2, -43, 6.8, 2.6, 9)]


def offshore(x, y):
    """Metres from the shore of the island, negative on land."""
    return math.hypot(x, y) - float(shore(math.atan2(y, x)))


def sea_motion(p):
    r, d = math.hypot(p[0], p[1]), offshore(p[0], p[1])
    clear = 0.7 if d < 0.3 else mix(0.40, 1.0, float(smooth(0.6, 11, d)))
    return SEA, 0.0 if r > SEA_RADIUS - 1 else 0.022 + 0.0032 * r, clear, 0, 0


def water():
    global motion
    points, r = [], 6.4
    while r < SEA_RADIUS * 0.96:
        count = int(2 * math.pi / 0.115)
        off = rng.random()
        for i in range(count):
            a = 2 * math.pi * (i + off + rng.uniform(-0.3, 0.3)) / count
            q = r * (1 + rng.uniform(-0.03, 0.03))
            points.append((q * math.cos(a), q * math.sin(a)))
        r *= 1.108
    edge = [(SEA_RADIUS * math.cos(2 * math.pi * i / 64), SEA_RADIUS * math.sin(2 * math.pi * i / 64)) for i in range(64)]
    flat, faces = delaunay(points + edge)
    solid = []
    for x, y in flat:
        r = math.hypot(x, y)
        wave = 0.0 if r > SEA_RADIUS - 1 else (0.015 + 0.0045 * r) * rng.uniform(-1, 1)
        solid.append((x, y, WATER + wave * smooth(0.9, 1.25, r / shore(math.atan2(y, x)))))
    foam, shallow, lagoon, deep = color("e6f4ea"), color("8fdccb"), color("35b9c0"), color("1b7fb0")

    def tint(c, n):
        r = math.hypot(c[0], c[1])
        near = r - shore(math.atan2(c[1], c[0]))
        for x, y, radius, *_ in ISLETS:
            near = min(near, (math.hypot(c[0] - x, c[1] - y) - radius) * 0.9)
        near += 0.5 * noise.noise(Vector((c[0] * 0.4, c[1] * 0.4, 0)))
        t = mix(shallow, lagoon, smooth(0.8, 5, near))
        t = mix(t, deep, smooth(5, 26, near))
        # A baked texture cannot reflect the sky, so some faces are brighter.
        t = mix(t, color("bfeaf0"), 0.30 * smooth(0.25, 0.9, rng.random()) * smooth(1, 8, near))
        return mix(foam, t, smooth(0.05, 0.75, near))

    centre_out = lambda f: np.mean([math.hypot(*flat[i]) - shore(math.atan2(flat[i][1], flat[i][0])) for i in f]) > -1.6
    motion = sea_motion
    add(solid, [f for f in faces if centre_out(f)], tint, 0.035, ghost=True)
    motion = still


def islet(x, y, radius, height, trees):
    """Slabs of rock with grass on top."""
    sides, base, spots = 11, WATER - 0.4, []
    layers = 3
    for layer in range(layers):
        r = radius * (1 - 0.2 * layer)
        cx, cy = x + rng.uniform(-0.1, 0.1) * radius, y + rng.uniform(-0.1, 0.1) * radius
        top = WATER + height * (layer + 1) / layers
        outline = [r * rng.uniform(0.82, 1.1) for _ in range(sides)]
        ring = lambda scale, z: [[cx + math.cos(2 * math.pi * i / sides) * outline[i] * scale,
                                  cy + math.sin(2 * math.pi * i / sides) * outline[i] * scale,
                                  z + rng.uniform(-0.05, 0.05) * height] for i in range(sides)]
        points = ring(1.02, base) + ring(0.97, top - 0.12 * height) + ring(0.88, top) + [[cx, cy, top + 0.04 * height]]
        n = sides
        walls = [[j * n + i, j * n + (i + 1) % n, (j + 1) * n + (i + 1) % n, (j + 1) * n + i] for j in range(2) for i in range(n)]
        cap = [[2 * n + i, 2 * n + (i + 1) % n, 3 * n] for i in range(n)]
        stone = color("a59c8f") if layer else color("cdb890")
        add(points, walls, stone, 0.1)
        add(points, cap, color("6fae58") if layer else color("dcc793"), 0.07)
        base = top - 0.2
        if layer:
            spots.append((cx, cy, r * 0.75, top))
    for i in range(trees):
        cx, cy, r, top = spots[i % len(spots)]
        a, q = rng.uniform(0, 6.3), r * math.sqrt(rng.random())
        if layer and i % len(spots) == 0:
            q = r * rng.uniform(0.92, 1.0)  # On the ledge, clear of the slab above.
        place = (cx + q * math.cos(a), cy + q * math.sin(a), top)
        if rng.random() < 0.2:
            round_tree(*place, radius * rng.uniform(0.42, 0.55))
        else:
            pine(*place, radius * rng.uniform(0.5, 0.85))
    for _ in range(3):
        a = rng.uniform(0, 6.3)
        rock(x + math.cos(a) * radius * 1.12, y + math.sin(a) * radius * 1.12, WATER - 0.1, radius * rng.uniform(0.1, 0.2), small=True)


def mountain(angle, distance, radius, height, snow):
    """angle in degrees, 0 is straight ahead, to the right is positive."""
    cx, cy = distance * math.sin(math.radians(angle)), distance * math.cos(math.radians(angle))
    sides, rings, seed = 11, 6, rng.uniform(0, 100)
    points = [[cx + rng.uniform(-0.05, 0.05) * radius, cy, height]]
    for j in range(1, rings + 1):
        t = j / rings
        for i in range(sides):
            a = 2 * math.pi * (i + 0.5 * (j % 2)) / sides
            ridge = noise.noise(Vector((math.cos(a) * 1.6 + seed, math.sin(a) * 1.6, t * 0.6)))
            r = radius * t * (1 + 0.35 * ridge + rng.uniform(-0.07, 0.07))
            h = height * ((1 - t) ** 1.25 + 0.42 * ridge * math.sin(math.pi * t) + rng.uniform(-0.035, 0.035) * (t < 0.95))
            x, y = cx + r * math.cos(a), cy + r * math.sin(a)
            far = math.hypot(x, y)
            if far > SEA_RADIUS - 1:  # Nothing may reach through the sky.
                x, y = x * (SEA_RADIUS - 1) / far, y * (SEA_RADIUS - 1) / far
            points.append([x, y, max(h, 0) if j < rings else WATER - 0.6])
    at = lambda j, i: 1 + (j - 1) * sides + i % sides
    faces = [[0, at(1, i), at(1, i + 1)] for i in range(sides)]
    for j in range(1, rings):
        for i in range(sides):
            if j % 2:
                faces += [[at(j, i), at(j + 1, i), at(j + 1, i + 1)], [at(j, i), at(j + 1, i + 1), at(j, i + 1)]]
            else:
                faces += [[at(j, i), at(j + 1, i), at(j, i + 1)], [at(j, i + 1), at(j + 1, i), at(j + 1, i + 1)]]
    grey, brown, green, white = color("858d9a"), color("9c8467"), color("4f9152"), color("f4f8fb")

    def tint(c, n):
        level = c[2] / height + 0.1 * noise.noise(Vector(c) * 0.35)
        t = mix(brown, grey, smooth(0.1, 0.45, level))
        t = mix(green, t, smooth(0.05, 0.2, level + 0.25 * (0.75 - n[2])))
        return white if level > snow and n[2] > 0.25 else t

    add(points, faces, tint, 0.05, haze=0.08 + 0.36 * float(smooth(58, 88, distance)))


def cloud(angle, elevation, distance, size):
    global motion
    motion = lambda p: (CLOUD, 0, 0, 0, 0)
    a, e = math.radians(angle), math.radians(elevation)
    centre = np.array([math.sin(a) * math.cos(e), math.cos(a) * math.cos(e), math.sin(e)]) * distance
    across = np.array([math.cos(a), -math.sin(a), 0])
    parts = 4
    for i in range(parts):
        t = (i / (parts - 1) - 0.5) * 2
        r = size * (1 - 0.55 * abs(t)) * rng.uniform(0.85, 1.1)
        p = BLOB * (1 + rng.uniform(-0.1, 0.1, (len(BLOB), 1))) * r
        p[:, 2] = np.where(p[:, 2] < -0.25 * r, -0.25 * r + (p[:, 2] + 0.25 * r) * 0.15, p[:, 2]) * 0.85
        add(p + centre + across * t * size * 1.75 + [0, 0, 0.25 * r], BLOB_FACES, np.array([0.93, 0.94, 0.95]), 0.015,
            haze=0.38, ghost=True)
    motion = still


def jetty(angle):
    """A small landing stage with a rowing boat."""
    global motion
    a = math.radians(angle)
    out, side = np.array([math.sin(a), math.cos(a), 0]), np.array([math.cos(a), -math.sin(a), 0])
    start = float(shore(math.atan2(out[1], out[0]))) - 1.5
    wood = color("a97f55")
    turn = -a
    for i in range(17):
        c = out * (start + i * 0.36) + [0, 0, 0.1 + rng.uniform(-0.01, 0.01)]
        box(c, [0.75 + rng.uniform(-0.05, 0.05), 0.155, 0.03], wood, turn, 0.14)
    for i in range(4):
        for s in (-1, 1):
            c = out * (start + 0.7 + i * 1.65) + side * 0.72 * s
            box(c + [0, 0, -0.15], [0.07, 0.07, 0.75], color("7d5b3c"), turn)
    # The boat: rings of points from stern to bow.
    middle = out * (start + 4.6) + side * 1.75 + [0, 0, WATER]
    motion = lambda p: (BOAT, 0.045 * (p[2] - WATER), 1.0, 0.018, 0)
    outside, inside = [], []
    for t, width, lift in ((-1, 0.36, 0.05), (-0.45, 0.55, 0), (0.25, 0.55, 0), (0.75, 0.32, 0.06), (1.1, 0.0, 0.16)):
        c = middle + out * t * 1.45
        outside.append([c + side * -width + [0, 0, 0.36 + lift], c + side * -width * 0.55 + [0, 0, -0.08 + lift],
                        c + side * width * 0.55 + [0, 0, -0.08 + lift], c + side * width + [0, 0, 0.36 + lift]])
        inside.append([p * 1.0 + (c - p) * 0.12 * np.array([1, 1, 0]) + [0, 0, 0.0 if k in (0, 3) else 0.12]
                       for k, p in enumerate(outside[-1])])
    inside[0] = [p + out * 0.03 for p in inside[0]]  # A stern with two sides.
    for shell, tint in ((outside, color("d8604a")), (inside, color("c99f6d"))):
        points = [p for ring in shell for p in ring]
        faces = [[i * 4 + k, i * 4 + k + 1, i * 4 + k + 5, i * 4 + k + 4] for i in range(4) for k in range(3)] + [[0, 1, 2, 3]]
        add(points, faces, tint, 0.05)
    for t in (-0.55, 0.35):
        box(middle + out * t + [0, 0, 0.24], [0.5, 0.12, 0.02], wood, turn)
    motion = still


def sailing_boat(angle, distance):
    global motion
    motion = lambda p: (BOAT, 0.05 * (p[2] - WATER), 4.0, 0.05, 0)
    a = math.radians(angle)
    c = np.array([math.sin(a) * distance, math.cos(a) * distance, WATER])
    hull = [[-1.9, 0, 0.55], [-1.5, -0.55, 0.5], [1.0, -0.6, 0.5], [2.3, 0, 0.7], [1.0, 0.6, 0.5], [-1.5, 0.55, 0.5],
            [-1.4, 0, -0.2], [1.5, 0, -0.2]]
    add(turned(np.array(hull), -0.55) + c, [[1, 2, 7, 6], [2, 3, 7], [3, 4, 7], [4, 5, 6, 7], [5, 0, 6], [0, 1, 6],
                                         [0, 5, 4, 3, 2, 1]], color("eef0ee"))
    box(c + [0, 0, 2.6], [0.04, 0.04, 2.3], color("7d5b3c"))
    sails = [[-0.05, 0, 0.9], [-1.7, 0.25, 0.95], [-0.05, 0, 4.8], [0.1, 0, 4.3], [0.1, 0, 0.85], [2.0, -0.2, 0.8]]
    add(turned(np.array(sails), -0.55) + c, [[0, 2, 1]], color("f7f2e4"))
    add(turned(np.array(sails), -0.55) + c, [[3, 4, 5]], color("ee8a5c"))
    motion = still


def grass(x, y):
    global motion
    z = sand_height(x, y)
    motion = sway(x, y, z, 0.4, 0.05)
    for _ in range(9):
        a, r = rng.uniform(0, 6.3), rng.uniform(0, 0.16)
        h, lean = rng.uniform(0.2, 0.42), rng.uniform(0.05, 0.2)
        p = np.array([x + r * math.cos(a), y + r * math.sin(a), z - 0.03])
        w = np.array([-math.sin(a), math.cos(a), 0]) * 0.022
        add([p - w, p + w, p + [math.cos(a) * lean, math.sin(a) * lean, h]], [[0, 1, 2]],
            mix(color("6ea04c"), color("a9bf62"), rng.random()))
    motion = still


def on_sand(angle, part):
    a = math.radians(90 - angle)
    r = float(shore(a)) * part
    return r * math.cos(a), r * math.sin(a)


sand()
water()
for one in ISLETS:
    islet(*one)
print(f"sand, water and islets: {len(triangles)} triangles")
for angle, part, height, lean, direction in ((-52, 0.70, 4.6, 1.5, 2.6), (-66, 0.62, 3.7, 1.0, 3.6), (118, 0.70, 4.9, 1.7, -0.5),
                                              (165, 0.66, 4.2, 1.1, -1.9), (178, 0.74, 5.2, 1.6, -1.2)):
    x, y = on_sand(angle, part)
    palm(x, y, sand_height(x, y), height, lean, direction)
for angle, part, size in ((-34, 0.88, 0.75), (-28, 0.95, 0.45), (-41, 0.93, 0.4), (28, 0.97, 0.42), (74, 0.86, 0.55), (128, 0.8, 0.8),
                          (137, 0.86, 0.45), (-105, 0.9, 0.9), (-114, 0.95, 0.5), (-96, 0.95, 0.4), (-160, 0.85, 0.7)):
    x, y = on_sand(angle, part)
    rock(x, y, sand_height(x, y), size)
for _ in range(30):
    x, y = on_sand(rng.uniform(-180, 180), rng.uniform(0.6, 0.92))
    rock(x, y, sand_height(x, y), rng.uniform(0.05, 0.13), "b3a48c", small=True)
for angle in (-58, -49, -70, 112, 121, 126, 150, 158, 169, 174, 184, 192, -140, -150, -88):
    grass(*on_sand(angle + rng.uniform(-3, 3), rng.uniform(0.6, 0.78)))
jetty(52)
sailing_boat(-9, 33)
# The range ahead is the highest. To the back right the sea is open.
for angle, distance, radius, height, snow in (
        (-78, 72, 15, 13, 0.7), (-62, 80, 17, 20, 0.6), (-47, 70, 14, 14, 0.72), (-36, 84, 17, 27, 0.52), (-23, 73, 14, 17, 0.64),
        (-11, 85, 18, 32, 0.48), (2, 76, 13, 19, 0.6), (12, 86, 17, 28, 0.5), (25, 74, 15, 18, 0.64), (37, 84, 17, 23, 0.55),
        (50, 72, 13, 12, 0.75), (62, 80, 15, 16, 0.65), (78, 76, 12, 9, 2), (-94, 80, 15, 16, 0.66), (-110, 74, 12, 9, 2),
        (-127, 82, 14, 12, 0.75), (-146, 86, 12, 7, 2), (178, 86, 13, 8, 2), (163, 84, 10, 5, 2)):
    mountain(angle, distance, radius, height, snow)
for angle, elevation, distance, size in ((-55, 27, 84, 5.0), (-18, 34, 84, 6.2), (14, 27, 86, 4.6), (44, 24, 85, 6.0), (83, 17, 86, 5.6),
                                         (112, 27, 85, 5.2), (140, 13, 87, 5.4), (172, 22, 85, 6.2), (-150, 17, 86, 5.0), (-118, 28, 85, 6.0),
                                         (-86, 21, 86, 4.4), (60, 48, 85, 4.6), (-100, 52, 85, 4.4)):
    cloud(angle, elevation, distance, size)

print(f"with mountains and clouds: {len(triangles)} triangles")
triangles, colors, hazes = np.array(triangles), np.array(colors), np.array(hazes)
count = len(triangles)
assert count * 3 + 500 <= 62000, f"{count} triangles, SteamVR draws at most 65k vertices"
print(f"scene: {count} triangles, furthest point {np.linalg.norm(triangles, axis=2).max():.1f} m")

# ------------------------------------------------------------------------------------------------ texture layout
# Each triangle has texels of its own, so edges stay sharp. How many depends on how large it looks from the middle.
SKY_STRIP = 16
eye = np.array([0, 0, EYE])
edges = np.linalg.norm(triangles - np.roll(triangles, 1, 1), axis=2)
nearest = np.maximum(np.linalg.norm(triangles - eye, axis=2).min(1), 1.2)
view = edges.max(1) / nearest  # radians
CLASSES = np.array([3, 4, 6, 8, 11, 15, 20, 27, 36, 48, 64, 86])
PAD = 5  # Between cells, and between the two triangles that share one.


def layout(density):
    sizes = CLASSES[np.minimum(np.searchsorted(CLASSES, view * density), len(CLASSES) - 1)]
    order = np.argsort(-sizes, kind="stable")
    uv = np.zeros((count, 3, 2))
    x = y = SKY_STRIP
    y, row, k = 0, 0, 0
    while k < count:
        s = sizes[order[k]]
        pair = order[k:k + 2] if k + 1 < count and sizes[order[k + 1]] == s else order[k:k + 1]
        cell = s + PAD
        if x + cell > SIZE:
            x, y = SKY_STRIP, y + row
            row = 0
        row = max(row, cell)
        if y + cell > SIZE:
            return None
        x0, y0 = x + 1.5, y + 1.5
        # Legs of s texels. The second one is turned around and three texels away from the first.
        uv[pair[0]] = [[x0, y0], [x0 + s - 1, y0], [x0, y0 + s - 1]]
        if len(pair) > 1:
            q = 2
            uv[pair[1]] = [[x0 + s - 1 + q, y0 + s - 1 + q], [x0 + q, y0 + s - 1 + q], [x0 + s - 1 + q, y0 + q]]
        x += cell
        k += len(pair)
    return uv / SIZE


low, high = 5.0, 4000.0
for _ in range(24):
    middle = math.sqrt(low * high)
    if layout(middle) is not None:
        low = middle
    else:
        high = middle
uvs = layout(low)
print(f"texture: {low:.0f} texels per radian")

# ------------------------------------------------------------------------------------------------ light
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.device = "CPU"
preferences = bpy.context.preferences.addons["cycles"].preferences
for kind in ("OPTIX", "CUDA"):
    try:
        preferences.compute_device_type = kind
        preferences.get_devices()
        for device in preferences.devices:
            device.use = device.type == kind
        scene.cycles.device = "GPU"
        break
    except TypeError:
        continue
scene.view_settings.view_transform = "Standard"
scene.cycles.max_bounces = 4
scene.cycles.transparent_max_bounces = 16

mesh = bpy.data.meshes.new("island")
mesh.from_pydata(triangles.reshape(-1, 3).tolist(), [], np.arange(count * 3).reshape(-1, 3).tolist())
mesh.uv_layers.new(name="uv").data.foreach_set("uv", uvs.reshape(-1))
base = mesh.attributes.new("base", "FLOAT_COLOR", "FACE")
base.data.foreach_set("color", np.concatenate([colors, hazes[:, None]], 1).reshape(-1))
island = bpy.data.objects.new("island", mesh)
scene.collection.objects.link(island)
bpy.context.view_layer.objects.active = island
island.select_set(True)

lit = bpy.data.materials.new("lit")
lit.use_nodes = True
nodes, links = lit.node_tree.nodes, lit.node_tree.links
nodes.clear()
output, blend = nodes.new("ShaderNodeOutputMaterial"), nodes.new("ShaderNodeMixShader")
surface, distance_haze = nodes.new("ShaderNodeBsdfDiffuse"), nodes.new("ShaderNodeEmission")
attribute = nodes.new("ShaderNodeAttribute")
attribute.attribute_name = "base"
mesh.attributes.new("ghost", "FLOAT", "FACE").data.foreach_set("value", np.array(ghosts))
ghost, path, either, hide, clear, see = (nodes.new(k) for k in (
    "ShaderNodeAttribute", "ShaderNodeLightPath", "ShaderNodeMath", "ShaderNodeMath", "ShaderNodeBsdfTransparent", "ShaderNodeMixShader"))
ghost.attribute_name = "ghost"
either.operation, hide.operation = "MAXIMUM", "MULTIPLY"
links.new(path.outputs["Is Shadow Ray"], either.inputs[0])
links.new(path.outputs["Is Diffuse Ray"], either.inputs[1])
links.new(either.outputs[0], hide.inputs[0])
links.new(ghost.outputs["Fac"], hide.inputs[1])
distance_haze.inputs["Color"].default_value = (*HAZE, 1)
links.new(attribute.outputs["Color"], surface.inputs["Color"])
links.new(attribute.outputs["Alpha"], blend.inputs["Fac"])
links.new(surface.outputs[0], blend.inputs[1])
links.new(distance_haze.outputs[0], blend.inputs[2])
links.new(hide.outputs[0], see.inputs["Fac"])
links.new(blend.outputs[0], see.inputs[1])
links.new(clear.outputs[0], see.inputs[2])
links.new(see.outputs[0], output.inputs["Surface"])
baked = bpy.data.images.new("island", SIZE, SIZE, float_buffer=True)
target = nodes.new("ShaderNodeTexImage")
target.image = baked
nodes.active = target
mesh.materials.append(lit)

world = bpy.data.worlds.new("sky")
world.use_nodes = True
background = world.node_tree.nodes["Background"]
background.inputs["Color"].default_value = (*color("b4d6ee"), 1)
background.inputs["Strength"].default_value = 0.62
scene.world = world
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
sun.data.energy, sun.data.angle, sun.data.color = 2.7, math.radians(1.2), (1.0, 0.93, 0.80)
# From the left behind the viewer, so that the mountains ahead are lit and still have a dark side.
sun.rotation_euler = Vector((0.80, 0.42, -0.62)).to_track_quat("-Z", "Y").to_euler()
scene.collection.objects.link(sun)

scene.cycles.samples = 48 if DRAFT else 512
scene.cycles.use_denoising = False
bpy.ops.object.bake(type="COMBINED", margin=2, margin_type="EXTEND", use_clear=True)

pixels = np.empty(SIZE * SIZE * 4, np.float32)
baked.pixels.foreach_get(pixels)
pixels = pixels.reshape(SIZE, SIZE, 4)
# The sky is a strip from 8 degrees below the horizon to straight up.
strip = sky_color(np.linspace(-8, 90, SIZE))
pixels[:, :SKY_STRIP - 2, :3] = strip[:, None]
pixels[..., 3] = 1
print(f"brightest texel {pixels[..., :3].max():.2f}, share above 1: {(pixels[..., :3] > 1).any(-1).mean():.4f}")
pixels = np.clip(pixels, 0, 1)
srgb = np.where(pixels <= 0.0031308, pixels * 12.92, 1.055 * pixels ** (1 / 2.4) - 0.055)
srgb[..., 3] = 1
picture = bpy.data.images.new("texture", SIZE, SIZE, alpha=False)
picture.pixels.foreach_set(srgb.astype(np.float32).reshape(-1))
picture.filepath_raw = os.path.join(STAGE, "island.png")
picture.file_format = "PNG"
picture.save()

# ------------------------------------------------------------------------------------------------ the finished model
around, heights = 48, [-8, 0, 6, 14, 24, 36, 50, 65, 80]
sky_points, sky_uv, sky_faces = [], [], []
for h in heights + [90]:
    for i in range(around if h < 90 else 1):
        a, e = 2 * math.pi * i / around, math.radians(h)
        sky_points.append((SKY_RADIUS * math.cos(e) * math.cos(a), SKY_RADIUS * math.cos(e) * math.sin(a), SKY_RADIUS * math.sin(e)))
        sky_uv.append((6 / SIZE, ((h + 8) / 98 * (SIZE - 1) + 0.5) / SIZE))
for j in range(len(heights)):
    for i in range(around):
        k = (i + 1) % around
        here, right = j * around + i, j * around + k
        if j + 1 < len(heights):
            sky_faces += [(here, here + around, right), (right, here + around, right + around)]
        else:
            sky_faces.append((here, len(sky_points) - 1, right))

points = np.concatenate([triangles.reshape(-1, 3), np.array(sky_points)])
all_uv = np.concatenate([uvs.reshape(-1, 2), np.array(sky_uv)])
faces = np.concatenate([np.arange(count * 3).reshape(-1, 3), np.array(sky_faces) + count * 3])
print(f"model: {len(points)} vertices, {len(faces)} triangles")
assert len(points) <= 65000, "SteamVR draws at most 65k vertices"
note = "# Copyright 2026, Van Aarde Krynauw and OpenRift contributors\n# SPDX-License-Identifier: BSL-1.0\n# Made by scripts/render_island.py\n"
with open(os.path.join(STAGE, "island.obj"), "w", newline="\n") as file:
    file.write(note + "mtllib island.mtl\no island\n")
    file.writelines(f"v {x:.4f} {z:.4f} {-y:.4f}\n" for x, y, z in points)
    file.writelines(f"vt {u:.6f} {v:.6f}\n" for u, v in all_uv)
    file.write("vn 0 1 0\nusemtl island\n")
    file.writelines(f"f {a}/{a}/1 {b}/{b}/1 {c}/{c}/1\n" for a, b, c in faces + 1)
with open(os.path.join(STAGE, "island.mtl"), "w", newline="\n") as file:
    file.write(note + "newmtl island\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nillum 0\nmap_Kd island.png\n")

# ------------------------------------------------------------------------------------------------ the moving one
# The sea floor is only here. It shows through the water near the island, and the still model's water is opaque.
floor_rng = np.random.default_rng(5)
floor, floor_color, around = [], [], 72
steps = [-1.6, -0.6, 0.4, 1.5, 2.8, 4.3, 6.0, 8.0, 10.5, 13.5]
grid = []
for d in steps:
    for i in range(around):
        a = 2 * math.pi * (i + 0.5 * (len(grid) // around % 2)) / around
        r = float(shore(a)) + d + floor_rng.uniform(-0.25, 0.25)
        grid.append((r * math.cos(a), r * math.sin(a), WATER - 0.27 - 0.13 * max(d, 0) + floor_rng.uniform(-0.05, 0.05)))
for j in range(len(steps) - 1):
    for i in range(around):
        k, n = (i + 1) % around, j * around
        for face in ((n + i, n + around + i, n + k), (n + k, n + around + i, n + around + k)):
            corners = np.array([grid[q] for q in face])
            deep = float(smooth(0, 11, offshore(*corners.mean(0)[:2])))
            floor.append(corners)
            floor_color.append(mix(color("e6cf9c"), color("2fa9b4"), 0.25 + 0.7 * deep) * floor_rng.uniform(0.78, 0.92))
motions = np.array(motions, np.float32)
seabed = np.array(floor)


def corners_of(tris, uv, tint, moves):
    """Per corner: position, texture place (negative is none), colour or phase, kind and its three numbers."""
    p = tris.reshape(-1, 3)
    return np.concatenate([np.stack([p[:, 0], p[:, 2], -p[:, 1]], 1), uv, tint, moves], 1).astype("<f4")


sky_corners = np.array(sky_faces).reshape(-1)
flat = motions.reshape(-1, 5)
moving = corners_of(triangles, np.stack([uvs[..., 0], 1 - uvs[..., 1]], -1).reshape(-1, 2),
                    np.stack([flat[:, 4], flat[:, 4] * 0, flat[:, 4] * 0], 1), flat[:, :4])
sky_part = corners_of(np.array(sky_points)[sky_corners], np.array(sky_uv)[sky_corners] * [1, -1] + [0, 1],
                      np.zeros((len(sky_corners), 3)), np.zeros((len(sky_corners), 4)))
floor_part = corners_of(seabed, np.full((len(seabed) * 3, 2), -1.0), np.repeat(np.array(floor_color), 3, 0),
                        np.zeros((len(seabed) * 3, 4)))
sea = flat[:, 0] == SEA
solid = np.concatenate([moving[~sea], floor_part, sky_part])
with open(os.path.join(STAGE, "island.motion"), "wb") as file:
    file.write(b"RIFTISL1" + np.array([len(solid), sea.sum()], "<u4").tobytes())
    # The shore, seen from above, anticlockwise from the right.
    file.write(np.array([shore(2 * math.pi * i / 256) for i in range(256)], "<f4").tobytes())
    file.write(solid.tobytes() + moving[sea].tobytes())
print(f"moving model: {len(solid) // 3} solid and {sea.sum() // 3} water triangles")

# ------------------------------------------------------------------------------------------------ pictures
# These read the files back and use no light, the way SteamVR draws them.
bpy.data.objects.remove(island)
bpy.data.objects.remove(sun)
scene.world = None
bpy.ops.wm.obj_import(filepath=os.path.join(STAGE, "island.obj"), forward_axis="NEGATIVE_Z", up_axis="Y")
model = bpy.context.selected_objects[0]
unlit = bpy.data.materials.new("unlit")
unlit.use_nodes = True
nodes, links = unlit.node_tree.nodes, unlit.node_tree.links
nodes.clear()
output, light, image = nodes.new("ShaderNodeOutputMaterial"), nodes.new("ShaderNodeEmission"), nodes.new("ShaderNodeTexImage")
image.image = bpy.data.images.load(os.path.join(STAGE, "island.png"))
links.new(image.outputs["Color"], light.inputs["Color"])
links.new(light.outputs[0], output.inputs["Surface"])
model.data.materials.clear()
model.data.materials.append(unlit)
camera = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
camera.data.clip_end = 500
scene.collection.objects.link(camera)
scene.camera = camera
scene.cycles.max_bounces = 0
scene.cycles.samples = 16 if DRAFT else 32
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGB"


def shoot(name, width, height, yaw, pitch, position=(0, 0, EYE)):
    camera.location = position
    camera.rotation_euler = (math.radians(90 + pitch), 0, math.radians(-yaw))
    scene.render.resolution_x, scene.render.resolution_y = width, height
    scene.render.filepath = os.path.join(OUT, name)
    bpy.ops.render.render(write_still=True)


camera.data.angle = math.radians(88)
for name, yaw, pitch in (("ahead", 0, 0), ("right", 75, -4), ("behind", 170, 0), ("left", -80, 0), ("floor", 0, -52)):
    shoot(f"preview-{name}.png", 1600, 900, yaw, pitch)
shoot("preview-island.png", 1600, 900, 28, -24, (-9, -17, 11))
camera.data.type = "PANO"
camera.data.panorama_type = "EQUIRECTANGULAR"
shoot("island.png", *((2048, 1024) if DRAFT else (4096, 2048)), 0, 0)
print("done")
