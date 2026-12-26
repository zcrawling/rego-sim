"""Film of a run: the rover on its soil from obliquely above, and a cut through one wheel with the soil's original layers coloured."""
from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path

import numpy as np

from .scene import load

SOIL, BODY, WHEEL = np.array([168, 164, 156.0]), np.array([37, 125, 224.0]), np.array([244, 114, 48.0])
LAYERS = np.array([[120, 113, 104], [205, 199, 187]], float)
LIGHT = np.array([-0.45, 0.35, 0.82])


def surface(pieces, step: float) -> np.ndarray:
    """Points about `step` apart all over a shape."""
    out = []
    for v, t in pieces:
        for a, b, c in v[t]:
            m = max(1, math.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / step))
            i, j = np.array([(i, j) for i in range(m + 1) for j in range(m + 1 - i)]).T
            out.append(a + (i / m)[:, None] * (b - a) + (j / m)[:, None] * (c - a))
    return np.concatenate(out)


class Canvas:
    def __init__(self, lo: np.ndarray, hi: np.ndarray, axes: np.ndarray, width: int):
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]) @ axes.T
        self.axes, self.origin = axes, corners.min(0)
        self.scale = width / np.ptp(corners[:, 0])
        self.shape = (int(np.ptp(corners[:, 1]) * self.scale) // 2 * 2, width)
        self.depth, self.colour = np.full(self.shape, -1e9), np.full((*self.shape, 3), 255.0)

    def balls(self, p: np.ndarray, radius: float, colour: np.ndarray) -> None:
        """Draw points as balls; the nearest wins."""
        q = (p @ self.axes.T - self.origin) * self.scale
        r = max(1.0, radius * self.scale)
        k = int(math.ceil(r))
        col, row = q[:, 0].astype(int), (self.shape[0] - 1 - q[:, 1]).astype(int)
        colour = np.broadcast_to(colour, (len(p), 3))
        order = np.argsort(q[:, 2], kind="stable")
        for a in range(-k, k + 1):
            for b in range(-k, k + 1):
                if a * a + b * b > r * r:
                    continue
                x, y, d = col[order] + a, row[order] + b, q[order, 2] + math.sqrt(max(0.0, r * r - a * a - b * b))
                ok = (x >= 0) & (x < self.shape[1]) & (y >= 0) & (y < self.shape[0])
                x, y, d, c = x[ok], y[ok], d[ok], colour[order][ok]
                last = np.full(self.shape, -1)
                last[y, x] = np.arange(len(x))  # sorted by depth, so the last one written is the nearest
                yy, xx = np.nonzero(last >= 0)
                i = last[yy, xx]
                near = d[i] > self.depth[yy, xx]
                self.depth[yy[near], xx[near]], self.colour[yy[near], xx[near]] = d[i][near], c[i][near]

    def shaded(self, soft: int) -> np.ndarray:
        d = np.where(self.depth < -1e8, np.nan, self.depth)
        for _ in range(soft):
            pad = np.pad(d, 1, mode="edge")
            near = np.stack([pad[1:-1, 1:-1], pad[2:, 1:-1], pad[:-2, 1:-1], pad[1:-1, 2:], pad[1:-1, :-2]])
            near = np.where(np.abs(near - near[0]) < 12, near, near[0])  # not across the outline of a part
            d = near.mean(0)
        gy, gx = np.gradient(d)
        n = np.stack([-gx, gy, np.ones_like(gx)], -1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        light = self.axes @ (LIGHT / np.linalg.norm(LIGHT))
        shade = np.nan_to_num(0.35 + 0.75 * np.clip(n @ light, 0, 1), nan=1.0)
        return np.where((self.depth < -1e8)[..., None], 255, np.clip(self.colour * shade[..., None], 0, 255)).astype(np.uint8)


def film(folder: Path, width: int = 960, fps: int = 10) -> Path:
    from PIL import Image, ImageDraw, ImageFont
    folder = Path(folder)
    result, data = json.loads((folder / "result.json").read_text()), np.load(folder / "frames.npz")
    source = Path(result["file"])
    scene = load(source if source.exists() else Path(__file__).parent / "experiments" / source.name, result["changes"])
    spacing = 1e-3 * result["bed"].get("spacing_mm", result["bed"].get("grain_mm", 3.0))
    solids = [(r, i) for r in scene.rovers for i, p in enumerate(r.pieces) if p]
    skins = [surface(r.pieces[i], 0.35 * spacing) for r, i in solids]
    driven = [k for k, (r, i) in enumerate(solids) if r.mech.parts[i].joint == "motor"]
    soil, top, times = data["soil"], float(data["top"]), data["t"]
    tall = max(float(r.extent()[1][2] - r.extent()[0][2]) for r in scene.rovers)
    a, e = math.radians(-58), math.radians(30)
    look = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])
    right = np.array([-math.sin(a), math.cos(a), 0.0])
    oblique, side = np.stack([right, np.cross(look, right), look]), np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])
    same = np.abs(soil[min(1, len(soil) - 1)] - soil[0]).max(1).mean() < 5 * spacing  # points keep their number
    bands = LAYERS[((soil[0, :, 2] - top) / max(3 * spacing, 0.12 * scene.depth)).astype(int) % 2] if same else LAYERS[0]
    cut = float(data["pos"][0, driven[0] if driven else 0, 1])
    lo, hi = np.array([0, -scene.width / 2, top - 0.3 * scene.depth]), np.array([scene.length, scene.width / 2, top + tall])
    shots = folder / "frames"
    shots.mkdir(exist_ok=True)
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 17)
    except OSError:
        font = ImageFont.load_default()
    for f, t in enumerate(times):
        one, two = Canvas(lo, hi, oblique, width), Canvas(np.array([0, 0, top - scene.depth]), np.array([scene.length, 1e-3, top + tall]), side, width)
        skin = soil[f][soil[f][:, 2] > top - 0.3 * scene.depth]
        one.balls(skin, 0.75 * spacing, SOIL)
        slab = np.abs(soil[f][:, 1] - cut) < 1.2 * spacing
        two.balls(soil[f][slab], 0.6 * spacing, bands[slab] if same else bands)
        for k, s in enumerate(skins):
            p = s @ data["rot"][f, k].T + data["pos"][f, k]
            colour = WHEEL if k in driven else BODY
            one.balls(p, 0.25 * spacing, colour)
            if abs(data["pos"][f, k, 1] - cut) < 1e-3 or k not in driven:
                two.balls(p, 0.25 * spacing, colour)
        picture = np.concatenate([one.shaded(4), np.full((8, width, 3), 255, np.uint8), np.where((two.depth < -1e8)[..., None], 255, two.colour).astype(np.uint8)])
        image = Image.fromarray(picture[: picture.shape[0] // 2 * 2])
        ImageDraw.Draw(image).text((10, 8), "%s | %s, %s soil | %.1f s" % (result["scene"], result["solver"].upper(), result["soil"], t), fill=(25, 25, 25), font=font)
        image.save(shots / ("%04d.png" % f))
    out = folder / "film.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", str(shots / "%04d.png"), "-pix_fmt", "yuv420p", "-crf", "20", str(out)], check=True)
    return out
