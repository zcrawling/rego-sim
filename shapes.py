"""Shapes of rover parts: from an STL/OBJ file or from a few dimensions. Lengths in metres, y = axle of a wheel."""
from __future__ import annotations

import math
import struct
from pathlib import Path

import numpy as np

Piece = tuple[np.ndarray, np.ndarray]  # vertices, triangles; a shape is a list of closed pieces that may overlap


def outward(v: np.ndarray, t: np.ndarray) -> Piece:
    return v, (t if volume([(v, t)]) > 0 else t[:, ::-1])


def volume(pieces: list[Piece]) -> float:
    return float(sum(np.einsum("ij,ij->i", v[t[:, 0]], np.cross(v[t[:, 1]], v[t[:, 2]])).sum() / 6 for v, t in pieces))


def read_mesh(path: str | Path, scale: float = 1.0) -> list[Piece]:
    """STL (binary or text) or OBJ, split into its separate closed shells."""
    path = Path(path)
    if path.suffix.lower() == ".obj":
        v, t = [], []
        for line in path.read_text().splitlines():
            w = line.split()
            if w and w[0] == "v":
                v.append([float(q) for q in w[1:4]])
            elif w and w[0] == "f":
                f = [int(q.split("/")[0]) for q in w[1:]]
                f = [q - 1 if q > 0 else len(v) + q for q in f]
                t += [[f[0], f[k], f[k + 1]] for k in range(1, len(f) - 1)]
        return shells(np.array(v) * scale, np.array(t))
    raw = path.read_bytes()
    n = struct.unpack("<I", raw[80:84])[0] if len(raw) > 84 else -1
    if len(raw) == 84 + 50 * n:
        corners = np.frombuffer(raw[84:], np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))["v"].reshape(-1, 3).astype(float)
    else:
        corners = np.array([line.split()[1:4] for line in raw.decode("ascii", "replace").splitlines() if line.strip().startswith("vertex")], float)
    if not len(corners) or len(corners) % 3:
        raise ValueError(f"{path}: not a mesh")
    key, back = np.unique(np.round(corners * scale, 8), axis=0, return_inverse=True)
    t = back.reshape(-1, 3)
    return shells(key, t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])])


def shells(v: np.ndarray, t: np.ndarray) -> list[Piece]:
    label = np.arange(len(v))
    while True:  # every vertex takes the smallest label among its triangles
        low = label[t].min(1)
        new = label.copy()
        for k in range(3):
            np.minimum.at(new, t[:, k], low)
        if (new == label).all():
            break
        label = new
    v, t = outward(v, t)
    out = []
    for q in np.unique(label[t[:, 0]]):
        used, back = np.unique(t[label[t[:, 0]] == q], return_inverse=True)
        out.append((v[used], back.reshape(-1, 3)))
    return out


def box(size: list[float], centre: list[float] | None = None) -> list[Piece]:
    q = np.array([[x, y, z] for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)]) * np.array(size) + np.array(centre or [0, 0, 0])
    return [outward(q, np.array([[0, 1, 3], [0, 3, 2], [4, 7, 5], [4, 6, 7], [0, 5, 1], [0, 4, 5], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]))]


def drum(outline: list[tuple[float, float]], n: int = 84) -> Piece:
    """Solid of revolution about y through (y, radius) points."""
    a = np.arange(n) * 2 * math.pi / n
    v = [[r * math.sin(q), y, r * math.cos(q)] for y, r in outline for q in a] + [[0, outline[0][0], 0], [0, outline[-1][0], 0]]
    t, last = [], (len(outline) - 1) * n
    for i in range(n):
        j = (i + 1) % n
        for k in range(len(outline) - 1):
            t += [[k * n + i, k * n + j, (k + 1) * n + i], [k * n + j, (k + 1) * n + j, (k + 1) * n + i]]
        t += [[len(v) - 2, j, i], [len(v) - 1, last + i, last + j]]
    return outward(np.array(v, float), np.array(t))


def wheel(radius: float, width: float, cleats: int = 0, cleat_height: float = 0.0, cleat_thickness: float = 0.002, cleat_width: float = 0.0,
          outline: list[tuple[float, float]] | None = None) -> list[Piece]:
    """`radius` is the drum without cleats. `outline` replaces the plain cylinder by (y, radius) points."""
    pieces = [drum(outline or [(-width / 2, radius), (width / 2, radius)])]
    for k in range(cleats if cleat_height > 0 else 0):
        a, root = 2 * math.pi * k / cleats, min(0.003, 0.2 * radius)
        v, t = box([cleat_thickness, cleat_width or width, cleat_height + root], [0, 0, radius + (cleat_height - root) / 2])[0]
        pieces.append((np.stack([v[:, 0] * math.cos(a) + v[:, 2] * math.sin(a), v[:, 1], -v[:, 0] * math.sin(a) + v[:, 2] * math.cos(a)], 1), t))
    return pieces


def sled(length: float, width: float, height: float, rise: float, n: int = 14) -> list[Piece]:
    """A runner whose underside is an arc: both ends are `rise` higher than the middle. Lowest point at the origin, top at `height`."""
    r = (length ** 2 / 4 + rise ** 2) / (2 * rise)
    x = np.linspace(-length / 2, length / 2, n)
    low = r - np.sqrt(r * r - x * x)
    ring = np.array([[a, b] for a, b in zip(x, low)] + [[length / 2, height], [-length / 2, height]])
    k, mid = len(ring), np.array([0.0, height - 1e-6])
    v = np.array([[a, y, b] for y in (-width / 2, width / 2) for a, b in ring] + [[mid[0], y, mid[1]] for y in (-width / 2, width / 2)])
    t = []
    for i in range(k):
        j = (i + 1) % k
        t += [[i, j, k + i], [j, k + j, k + i], [2 * k, j, i], [2 * k + 1, k + i, k + j]]
    return [outward(v, np.array(t))]


def make(spec: dict, folder: Path) -> list[Piece]:
    """{wheel: {...}} | {box: {size, centre}} | {sled: {length, width, height, rise}} | {mesh: file, scale: 0.001}"""
    (kind, value), *_ = spec.items()
    if kind == "wheel":
        return wheel(**value)
    if kind == "box":
        return box(**value)
    if kind == "sled":
        return sled(**value)
    if kind == "mesh":
        pieces = read_mesh(folder / value, float(spec.get("scale", 1.0)))
        shift = np.array(spec.get("shift", [0, 0, 0]), float)
        return [(v + shift, t) for v, t in pieces]
    raise ValueError(f"unknown shape '{kind}'")


def solid_inertia(pieces: list[Piece], mass: float) -> tuple[np.ndarray, np.ndarray]:
    """(mass centre, inertia about it) of a uniform solid of that mass."""
    vol, first, second = 0.0, np.zeros(3), np.zeros((3, 3))
    for v, t in pieces:
        a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
        six = np.einsum("ij,ij->i", a, np.cross(b, c))
        s = a + b + c
        vol += six.sum() / 6
        first += (six[:, None] * s).sum(0) / 24
        second += (np.einsum("i,ij,ik->jk", six, a, a) + np.einsum("i,ij,ik->jk", six, b, b) + np.einsum("i,ij,ik->jk", six, c, c)
                   + np.einsum("i,ij,ik->jk", six, s, s)) / 120
    com = first / vol
    second = second / vol - np.outer(com, com)
    return com, mass * (np.trace(second) * np.eye(3) - second)


def write_obj(path: str | Path, pieces: list[Piece]) -> None:
    base, lines = 1, []
    for v, t in pieces:
        lines += ["v %.8f %.8f %.8f" % tuple(p) for p in v] + ["f %d %d %d" % tuple(q + base) for q in t]
        base += len(v)
    Path(path).write_text("\n".join(lines) + "\n")


def lowest(pieces: list[Piece], rot: np.ndarray) -> float:
    return float(min((v @ rot[2]).min() for v, _ in pieces))


def skin_points(pieces: list[Piece], h: float, layers: int = 3) -> np.ndarray:
    """Points h apart in the outer `layers` of the shape, for the continuum solver. Sheets thinner than h keep one layer."""
    lo = np.min([v.min(0) for v, _ in pieces], 0)
    dims = np.ceil((np.max([v.max(0) for v, _ in pieces], 0) - lo) / h).astype(int).clip(1)
    shift = 0.5 * (np.max([v.max(0) for v, _ in pieces], 0) + lo - (dims - 1) * h)  # grid centred on the shape
    inside, thin = np.zeros(dims, bool), []
    for v, t in pieces:
        area = np.linalg.norm(np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), axis=1).sum() / 2
        if 2 * abs(volume([(v, t)])) / area < 1.2 * h:  # mean thickness
            thin.append((v, t))
            continue
        one, up = np.zeros(dims, bool), {}
        q = (v - shift) / h + np.array([1.3e-6, 2.7e-6, 0.0])  # no column through a vertex
        for a, b, c in q[t]:
            i0, i1 = np.ceil(min(a[0], b[0], c[0])), np.floor(max(a[0], b[0], c[0]))
            j0, j1 = np.ceil(min(a[1], b[1], c[1])), np.floor(max(a[1], b[1], c[1]))
            det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])
            if i1 < i0 or j1 < j0 or abs(det) < 1e-14:
                continue
            i, j = np.meshgrid(np.arange(i0, i1 + 1), np.arange(j0, j1 + 1), indexing="ij")
            s = ((i - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (j - a[1])) / det
            u = ((b[0] - a[0]) * (j - a[1]) - (i - a[0]) * (b[1] - a[1])) / det
            hit = (s >= 0) & (u >= 0) & (s + u <= 1)
            for ii, jj, z in zip(i[hit].astype(int), j[hit].astype(int), (a[2] + s * (b[2] - a[2]) + u * (c[2] - a[2]))[hit]):
                up.setdefault((ii, jj), []).append(z)
        for (ii, jj), z in up.items():
            z.sort()
            if 0 <= ii < dims[0] and 0 <= jj < dims[1]:
                for z0, z1 in zip(z[::2], z[1::2]):
                    one[ii, jj, max(0, math.ceil(z0)):max(0, math.floor(z1) + 1)] = True
        inside |= one
    core = inside.copy()
    for _ in range(layers):
        p = np.pad(core, 1)
        core = core & p[2:, 1:-1, 1:-1] & p[:-2, 1:-1, 1:-1] & p[1:-1, 2:, 1:-1] & p[1:-1, :-2, 1:-1] & p[1:-1, 1:-1, 2:] & p[1:-1, 1:-1, :-2]
    kept: dict[tuple[int, int, int], list[np.ndarray]] = {}

    def add(points: np.ndarray, apart: float) -> None:
        for p in points:
            cell = tuple(int(q) for q in np.floor(p / h))
            near = (q for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) for q in kept.get((cell[0] + a, cell[1] + b, cell[2] + c), ()))
            if all(((p - q) ** 2).sum() > (apart * h) ** 2 for q in near):
                kept.setdefault(cell, []).append(p)

    add(np.argwhere(inside & ~core) * h + shift, 0.0)
    for v, t in thin:  # the middle sheet of a thin piece
        area = np.linalg.norm(np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]]), axis=1).sum() / 2
        add(_below_surface(v, t, h, volume([(v, t)]) / area), 0.75)
    for v, t in pieces:  # thin features of thick pieces, which fall between the grid points
        add(_below_surface(v, t, h, 0.25 * h), 0.95)
    return np.array([p for q in kept.values() for p in q])


def _below_surface(v: np.ndarray, t: np.ndarray, h: float, depth: float) -> np.ndarray:
    out = []
    for a, b, c in v[t]:
        normal = np.cross(b - a, c - a)
        size = np.linalg.norm(normal)
        if size < 1e-15:
            continue
        m = max(1, math.ceil(max(np.linalg.norm(b - a), np.linalg.norm(c - a), np.linalg.norm(c - b)) / (0.5 * h)))
        i, j = np.array([(i, j) for i in range(m) for j in range(m - i)]).T
        out.append(a + ((i + 1 / 3) / m)[:, None] * (b - a) + ((j + 1 / 3) / m)[:, None] * (c - a) - depth * normal / size)
    return np.concatenate(out)


def wheel_skin(radius: float, width: float, h: float, cleats: int = 0, cleat_height: float = 0.0, cleat_width: float = 0.0,
               outline: list[tuple[float, float]] | None = None, **_: float) -> np.ndarray:
    """The same for a wheel given by dimensions, on circles instead of a grid, so that the rim is smooth."""
    prof = np.array(outline or [(-width / 2, radius), (width / 2, radius)])
    wide = prof[-1, 0] - prof[0, 0]
    n = max(2, round(wide / h))
    ys, out = prof[0, 0] + (np.arange(n) + 0.5) / n * wide, []
    for y in ys:
        top = float(np.interp(y, prof[:, 0], prof[:, 1]))
        for r in np.arange(top - h / 2, h if y in (ys[0], ys[-1]) else max(h, top - 3.1 * h), -h):
            a = np.arange(max(6, round(2 * math.pi * r / h)))
            a = a * 2 * math.pi / len(a)
            out.append(np.stack([r * np.sin(a), np.full(len(a), y), r * np.cos(a)], 1))
    if cleats and cleat_height > 0:
        ny, nz, cw = max(2, round((cleat_width or width) / h)), max(1, round(cleat_height / h)), cleat_width or width
        y, z = np.meshgrid((np.arange(ny) + 0.5) / ny * cw - cw / 2, radius + (np.arange(nz) + 0.5) / nz * cleat_height, indexing="ij")
        for k in range(cleats):
            a = 2 * math.pi * k / cleats
            out.append(np.stack([z.ravel() * math.sin(a), y.ravel(), z.ravel() * math.cos(a)], 1))
    return np.concatenate(out)
