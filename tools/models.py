#!/usr/bin/env python3
"""Make src/models.bin and src/bellies.bin from 3D models of the FlightGear project (docs/CREDITS.md).

    python tools/models.py [--preview OUT.png]

The models are AC3D text files in reference/models, which git ignores: x aft, y up, z right.
Each model becomes a grid of heights and of reflection values, seen from above. The planes also have
the same grids seen from below, with the wheels up: ISAR sees that side when the radar is lower.
"""
import re
import struct
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "reference" / "models"
# Lights, effects, spare parts and the inside: not a part of the shape.
SKIP = re.compile(r"spot|light|lnd|beam|flame|flash|parachute|chute|interior|cabin|seat|pilot|shadow|glow|contrail|smoke|"
                  r"disc|disk|propblur|blur|stewardess|fuelhose|boom_?down|hud|panel-|cockpit(?!shell|windows)|tracer|water|wake|trous|^rect$", re.I)

# The wheels and their doors: not on the lower side in flight.
GEAR = re.compile(r"gear|^mg|mgdoor|wheel|tyre|tire|oleo|strut|scissor|^roue|porteroue|^temp|articule|^UC-(?!.*Sponson)|hub$|nlg|wlg|"
                  r"compression|taxi|ladder|retract|(main|nose) door|(main|inner|outer)door|door(inner|outer)|[lr]hng|damper", re.I)

# name, files with an offset, metres for each cell, radar kind, extra names to skip
P, B = "planes/", "buildings/"
MODELS = [
    ("757", [(P + "757-200.ac", 0, 0, 0), (P + "757-200RB211engines.ac", 0, 0, 0)], 0.25, "plane", None),
    ("747", [(P + "747-400_fuselage.ac", 0, 0, 0), (P + "747-400_wings.ac", 0, 0, 0)], 0.25, "plane", None),
    ("ATR-72", [(P + "ATR-72-500.ac", 0, 0, 0)], 0.2, "plane", None),
    ("C-130", [(P + "c130.ac", 0, 0, 0)], 0.25, "plane", None),
    ("KC-135", [(P + "KC135.ac", 0, 0, 0)], 0.25, "plane", None),
    ("B-52", [(P + "B-52F-002-027e.ac", 0, 0, 0)], 0.25, "plane", None),
    ("F-15", [(P + "f15c.ac", 0, 0, 0)], 0.15, "plane", None),
    ("F-16", [(P + "f16.ac", 0, 0, 0)], 0.15, "plane", None),
    ("A-10", [(P + "A10-004-015l3.ac", 0, 0, 0)], 0.15, "plane", None),
    ("UH-60", [(P + "uh60.ac", 0, 0, 0)], 0.15, "plane", None),
] + [(n, [(B + f + ".ac", 0, 0, 0)], c, "house", None) for n, f, c in [
    ("tower a", "EGHH_tower", 0.25), ("tower b", "LFBI_Tower", 0.25),
    ("hangar a", "Hangar_EPSW_2", 0.3), ("hangar b", "Hangar_large2", 0.25), ("hangar c", "EDWB_MSCHangar", 0.25),
    ("hangar d", "EDWB_HangarBRight", 0.25), ("hangar e", "EDWB_DSAirServHangar", 0.25), ("hangar f", "Hangar_large1", 0.25),
    ("terminal", "Terminal-ru1", 0.25),
    ("house a", "french_house_c", 0.2), ("house b", "generic-norwegian-house-2", 0.2), ("house c", "GenericOmahaHouse", 0.2),
    ("terrace", "Terrace17_1", 0.25), ("flats a", "eurobuilding1", 0.25), ("flats b", "HighriseRed", 0.25),
    ("shops", "Retail100x55", 0.3), ("hotel", "hotel-generic-01", 0.3), ("office", "tower-grey-black", 0.25),
    ("containers", "ContArea200", 0.3), ("tank", "KOFF_Tank_20M", 0.2),
]] + [(n, [(B + f + ".ac", 0, 0, 0)], 0.4, "ship", None) for n, f in [
    ("container ship", "HamburgExpress"), ("cruise ship", "cruise_ship"), ("cruiser", "CG47"), ("frigate", "OliverPerryFFG"),
]] + [
    # Its parts are in Models/ of the aircraft, with no prefix "737-". "a-light" is a lamp.
    ("737", [(P + f"737-{f}.ac", 0, 0, 0) for f in ("800", "LWing", "RWing", "HorzStab", "VertStab", "winglet")], 0.2, "plane", "^a-light"),
    ("Cessna", [], 0.1, "plane", None),
    ("MiG-29", [(P + "mig29.ac", 0, 0, 0)], 0.15, "plane", None),
    ("Su-33", [(P + "su33.ac", 0, 0, 0)], 0.15, "plane", None),
]


def load(path):
    """All objects of an AC3D file: name, vertices, faces."""
    lines = path.read_text(encoding="latin1").split("\n")
    out, at = [], 0

    def find():
        nonlocal at
        while at < len(lines) and not lines[at].startswith("OBJECT"):
            at += 1
        at += 1
        return at <= len(lines)

    def obj(m, t, hidden):
        nonlocal at
        name, verts, faces = "", np.zeros((0, 3)), []
        while at < len(lines):
            f = lines[at].split()
            at += 1
            if not f:
                continue
            if f[0] == "name":
                name = " ".join(f[1:]).strip('"')
                hidden = hidden or bool(SKIP.search(name))
            elif f[0] == "data":
                n = int(f[1])
                while n > 0:
                    n -= len(lines[at]) + 1
                    at += 1
            elif f[0] == "rot":
                m = np.array(f[1:10], float).reshape(3, 3) @ m
            elif f[0] == "loc":
                t = t + np.array(f[1:4], float) @ m
            elif f[0] == "numvert":
                n = int(f[1])
                verts = np.array([v.split()[:3] for v in lines[at:at + n]], float).reshape(-1, 3) @ m + t
                at += n
            elif f[0] == "refs":
                n = int(f[1])
                faces.append([int(v.split()[0]) for v in lines[at:at + n]])
                at += n
            elif f[0] == "kids":
                if faces and not hidden:
                    out.append((name, verts, [q for q in faces if len(q) > 2]))
                for _ in range(int(f[1])):
                    if find():
                        obj(m, t, hidden)
                return

    find()
    obj(np.eye(3), np.zeros(3), False)
    return out


def raster(objects, cell, box=None):
    """The highest surface in each cell. Rows: x (nose first). Columns: z. `box`: the limits of the grid."""
    tri = []
    for _, v, faces in objects:
        for f in faces:
            tri += [(v[f[0]], v[f[k]], v[f[k + 1]]) for k in range(1, len(f) - 1)]
    tri = np.array(tri)
    lo, hi = box or (tri.min((0, 1)), tri.max((0, 1)))
    # Three points across each cell, then the highest one: thin parts stay.
    fine = cell / 3
    n = [int(np.ceil((hi[c] - lo[c]) / cell)) + 2 for c in (0, 2)]
    z = np.full((n[0] * 3, n[1] * 3), -1e9)
    q = (tri - lo)
    q[..., 0] = q[..., 0] / fine + 3
    q[..., 2] = q[..., 2] / fine + 3
    for a, b, c in q:
        x0, x1 = int(np.floor(min(a[0], b[0], c[0]))), int(np.ceil(max(a[0], b[0], c[0])))
        y0, y1 = int(np.floor(min(a[2], b[2], c[2]))), int(np.ceil(max(a[2], b[2], c[2])))
        d = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2])
        if abs(d) < 1e-9:
            # A wall: only its top edge is visible from above.
            for s, e in ((a, b), (b, c), (c, a)):
                k = int(max(abs(e[0] - s[0]), abs(e[2] - s[2]))) + 2
                w = np.linspace(0, 1, k)[:, None]
                p = s + (e - s) * w
                np.maximum.at(z, (np.clip(p[:, 0], 0, z.shape[0] - 1).astype(int), np.clip(p[:, 2], 0, z.shape[1] - 1).astype(int)), p[:, 1])
            continue
        gx, gy = np.mgrid[x0:x1 + 1, y0:y1 + 1] + 0.5
        u = ((gx - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (gy - a[2])) / d
        v = ((b[0] - a[0]) * (gy - a[2]) - (gx - a[0]) * (b[2] - a[2])) / d
        e = 0.02
        ok = (u >= -e) & (v >= -e) & (u + v <= 1 + e)
        h = np.where(ok, a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]), -1e9)
        s = z[x0:x1 + 1, y0:y1 + 1]
        np.maximum(s, h[:s.shape[0], :s.shape[1]], out=s)
    z = z.reshape(n[0], 3, n[1], 3).max((1, 3))
    z = np.where(z > -1e8, z + lo[1], z)
    # Close holes of one cell between surfaces.
    full = ndimage.binary_closing(z > -1e8, iterations=1)
    near = ndimage.grey_dilation(z, size=3)
    return np.where(z > -1e8, z, np.where(full, near, -1e9))


def cessna():
    """A simple Cessna 172 from its main sizes: 8.3 m long, 11.0 m wide and 2.7 m high."""
    out = []

    def body(name, rings, at=(0, 0, 0)):
        # x, middle height, half height and half width of each ring.
        k = np.linspace(0, 2 * np.pi, 17)
        v = np.array([(x, y + a * np.cos(c), b * np.sin(c)) for x, y, a, b in rings for c in k]) + np.array(at)
        out.append((name, v, [[i * 17 + j, i * 17 + j + 1, i * 17 + j + 18, i * 17 + j + 17] for i in range(len(rings) - 1) for j in range(16)]))

    def plate(name, corners):
        out.append((name, np.array(corners, float), [list(range(len(corners)))]))

    body("fuselage", [(0.0, 1.15, 0.12, 0.12), (0.25, 1.15, 0.38, 0.45), (1.3, 1.2, 0.5, 0.52), (1.9, 1.4, 0.72, 0.55), (3.4, 1.45, 0.72, 0.55),
                      (4.4, 1.4, 0.48, 0.42), (8.0, 1.4, 0.12, 0.06)])
    for s in (-1, 1):
        plate("wing", [(1.75, 2.15, 0), (1.75, 2.2, s * 2.6), (1.95, 2.3, s * 5.5), (3.07, 2.28, s * 5.5), (3.38, 2.18, s * 2.6), (3.38, 2.13, 0)])
        plate("tail", [(6.9, 1.45, 0), (7.15, 1.45, s * 1.72), (7.95, 1.45, s * 1.72), (8.15, 1.45, 0)])
        plate("strut", [(2.2, 0.85, s * 0.5), (2.3, 2.15, s * 2.5), (2.42, 2.15, s * 2.5), (2.32, 0.85, s * 0.5)])
        body("wheel", [(2.45, 0.21, 0.02, 0.05), (2.66, 0.21, 0.21, 0.08), (2.87, 0.21, 0.02, 0.05)], (0, 0, s * 1.27))
    body("wheel", [(0.6, 0.18, 0.02, 0.05), (0.78, 0.18, 0.18, 0.08), (0.96, 0.18, 0.02, 0.05)])
    # Thin upright parts need some width to be visible from above.
    for z in (-0.05, 0.05):
        plate("fin", [(6.2, 1.5, z), (7.45, 2.72, z), (8.0, 2.72, z), (8.28, 1.5, z)])
    plate("fin top", [(7.45, 2.72, -0.05), (7.45, 2.72, 0.05), (8.0, 2.72, 0.05), (8.0, 2.72, -0.05)])
    plate("propeller", [(-0.02, 1.15, -0.95), (0.06, 1.2, -0.95), (0.06, 1.2, 0.95), (-0.02, 1.15, 0.95)])
    return out


def build(name, files, cell, kind, skip):
    objects = cessna() if name == "Cessna" else []
    for f, *offset in files:
        objects += [(n, v + np.array(offset), q) for n, v, q in load(SRC / f) if not (skip and re.search(skip, n))]
    if name == "747":
        # The engine is one file, and the wings have the pylons.
        engine = load(SRC / (P + "GE_CF6-80C2B1F.ac"))
        for x, y, z in ((-6.5, -2.9, 13.6), (-6.5, -2.9, -13.3), (1.2, -2.3, 21.4), (1.2, -2.3, -21.2)):
            objects += [(n, v + np.array((x, y, z)), q) for n, v, q in engine]
    if name == "ATR-72":
        # The engines are not in the file: a round body below each wing.
        x, k = np.linspace(0, 1, 13), np.linspace(0, 2 * np.pi, 17)
        r = 0.55 * np.sin(np.pi * np.clip(x * 0.9 + 0.08, 0, 1)) ** 0.5
        for side in (-4.05, 4.05):
            v = np.array([(-4.4 + 5.2 * a, -0.45 + b * np.cos(c), side + b * np.sin(c)) for a, b in zip(x, r) for c in k])
            objects.append(("engine", v, [[i * 17 + j, i * 17 + j + 1, i * 17 + j + 18, i * 17 + j + 17] for i in range(12) for j in range(16)]))
    if name == "container ship":
        # This file has the bow at -z.
        objects = [(n, np.stack([v[:, 2], v[:, 1], -v[:, 0]], 1), q) for n, v, q in objects]
    h = raster(objects, cell)
    solid = h > -1e8
    # The ground is below the wheels. Ships and houses: the lowest level of the file is water or soil.
    low = {"plane": min(v[:, 1].min() for _, v, _ in objects), "house": 0.0, "ship": 0.0}[kind]
    h = np.where(solid, np.maximum(h - low, 0.05), 0.0)
    top = h.max()
    # Edges, creases and small parts reflect in many directions. Smooth skin does not.
    mat = material(h, solid, cell)
    # No empty border.
    r, c = np.where(solid.any(1))[0], np.where(solid.any(0))[0]
    s = np.s_[r[0]:r[-1] + 1, c[0]:c[-1] + 1]
    if kind != "plane":
        return h[s], mat[s], top, None
    # The lower side: the same grid with the height turned over.
    flip = np.array((1, -1, 1))
    every = np.concatenate([v for _, v, _ in objects])
    lo, hi = every.min(0), every.max(0)
    # The Cessna and the helicopter fly with the wheels down. The boom of the tanker is up.
    keep = name in ("Cessna", "UH-60")
    boom = {"tube", "cylinder", "leftfin", "rightfin"} if name == "KC-135" else set()
    body = [(n, v * flip, q) for n, v, q in objects if keep or not (GEAR.search(n) or n in boom)]
    b = raster(body, cell, (np.array((lo[0], -hi[1], lo[2])), np.array((hi[0], -lo[1], hi[2]))))
    if hi[2] - lo[2] > 15 and not keep:
        # Close the wheel wells below the fuselage.
        mid = np.abs(np.arange(b.shape[1]) * cell - (hi[2] - lo[2]) / 2) < 2.1
        b = np.where(mid & (b > -1e8), ndimage.grey_closing(b, size=(1, int(4 / cell) | 1)), b)
    there = (b > -1e8) & solid
    b = np.where(there, np.clip(-b - low, 0, h), 0.0)
    return h[s], mat[s], top, (b[s], material(b, there, cell)[s])


def material(h, solid, cell):
    """Reflection values, 1 to 255, and 0 where nothing is."""
    step = ndimage.maximum_filter(h, 3) - ndimage.minimum_filter(h, 3)
    bend = np.abs(h - ndimage.uniform_filter(h, 5))
    rough = np.clip(bend / cell * 0.45 + step / cell * 0.05, 0, 1)
    return np.where(solid, 1 + np.round(254 * rough), 0).astype(np.uint8)


def main():
    out, shots, below = [], [], []
    for name, files, cell, kind, skip in MODELS:
        h, mat, top, under = build(name, files, cell, kind, skip)
        print(f"{name:15} {h.shape[0] * cell:6.1f} x {h.shape[1] * cell:5.1f} m, {top:5.1f} m high, {h.size // 1024} k cells")
        out.append(struct.pack("<16sHHff", name.encode(), *h.shape, cell, top))
        out.append(np.round(h / top * 255).astype(np.uint8).tobytes())
        out.append(mat.tobytes())
        shots.append((name, h, mat, cell))
        if under:
            below.append(np.round(under[0] / top * 255).astype(np.uint8).tobytes() + under[1].tobytes())
            shots.append((name + " below", under[0], under[1], cell))
        else:
            below.append(b"")
    data = struct.pack("<I", len(MODELS)) + b"".join(out)
    (ROOT / "src" / "models.bin").write_bytes(data)
    (ROOT / "src" / "bellies.bin").write_bytes(b"".join(below))
    print(len(data) // 1024, "kB, lower sides", sum(map(len, below)) // 1024, "kB")
    if "--preview" in sys.argv:
        from PIL import Image, ImageDraw
        page = Image.new("L", (1800, 2000), 30)
        d = ImageDraw.Draw(page)
        x = y = row = 0
        for name, h, mat, cell in shots:
            light = np.clip(120 + 40 * (np.roll(h, 1, 0) - h + np.roll(h, 1, 1) - h) / cell * -1, 40, 255)
            im = Image.fromarray(np.where(mat > 0, light, 10).astype(np.uint8))
            k = min(290 / im.width, 230 / im.height)
            im = im.resize((max(1, int(im.width * k)), max(1, int(im.height * k))))
            if x + 300 > 1800:
                x, y = 0, y + 248
            page.paste(im, (x, y + 14))
            d.text((x, y), name, fill=255)
            x += 300
        page.save(sys.argv[sys.argv.index("--preview") + 1])


main()
