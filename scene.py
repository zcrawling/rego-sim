"""Reads a scene file: gravity, soil, one rover (or test rig) and what it does. All sizes that are left out follow from the rover."""
from __future__ import annotations

import copy
import itertools
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from . import shapes as sh
from .mechanism import DOFS, Mechanism, Part, turn

HERE = Path(__file__).resolve().parent
TOP = {"name", "about", "gravity", "slope_deg", "side_slope_deg", "soil", "resolution", "couple_s", "bed", "rover", "motion", "sweep", "seed", "measured", "solver"}
PART = {"name", "parent", "joint", "at", "axis", "mass", "com", "inertia", "shape", "stiffness", "damping", "rest_angle_deg", "torque_max", "speed_factor", "slip_radius"}
MOTION = {"speed", "rim_speed", "slip", "turn", "travel", "seconds", "drawbar", "steady_stop"}


class SceneError(ValueError):
    """The scene file asks for something impossible; the text says what."""


def check(given: dict, known: set[str], where: str) -> None:
    for k in given:
        if k not in known:
            raise SceneError(f"{where}: unknown entry '{k}' (known: {', '.join(sorted(known))})")


@dataclass
class Rover:
    label: dict[str, Any]
    mech: Mechanism
    pieces: list[list[sh.Piece] | None]
    specs: list[dict]
    slip_radius: list[float]
    motor_speed: np.ndarray
    rig_speed: float | None  # forward speed the test rig enforces; None = free
    drawbar: float  # force pulling backwards / weight
    lane_y: float = 0.0

    def lowest(self) -> float:
        return min(self.mech.p[i][2] + sh.lowest(p, self.mech.r[i]) for i, p in enumerate(self.pieces) if p) - self.mech.pos[2]

    def extent(self) -> tuple[np.ndarray, np.ndarray]:
        q = np.concatenate([v @ self.mech.r[i].T + self.mech.p[i] - self.mech.pos for i, p in enumerate(self.pieces) if p for v, _ in p])
        return q.min(0), q.max(0)


@dataclass
class Scene:
    name: str
    gravity: float
    slope: float
    soil: dict[str, dict]
    soil_name: str
    spacing: dict[str, float]  # solver -> size of a soil point [m]
    couple: float
    length: float
    width: float
    depth: float
    rovers: list[Rover]
    start_x: float
    travel: float
    seconds: float
    seed: int
    measured: dict = field(default_factory=dict)
    pressure: float = 1000.0
    side_slope: float = 0.0  # [rad], the ground rises to the left
    ahead: int = 1  # -1: the rover backs up
    steady_stop: bool = False  # end the drive once slip, pull and sinkage have stopped changing (sim.STEADY); travel and seconds stay the upper limits

    @property
    def gravity_vector(self) -> np.ndarray:
        a, b = self.slope, self.side_slope
        return self.gravity * np.array([-math.sin(a), -math.cos(a) * math.sin(b), -math.cos(a) * math.cos(b)])


def set_deep(d: dict, path: str, value: Any) -> None:
    node: Any = d
    *way, last = path.split(".")
    for k in way:
        node = node[int(k)] if isinstance(node, list) else node.setdefault(k, {})
    node[int(last) if isinstance(node, list) else last] = value


def read(path: str | Path, changes: dict[str, Any] | None = None) -> dict:
    path = Path(path)
    text = path.read_text()
    if path.suffix == ".json":
        d = json.loads(text)
    else:
        import yaml
        try:
            d = yaml.safe_load(text)
        except yaml.YAMLError as e:
            raise SceneError(f"not a valid YAML file: {e}") from None
    for k, v in (changes or {}).items():
        if k.startswith("soil.") and isinstance(d.get("soil"), str):
            d["soil"] = {"like": d["soil"]}  # so that --set soil.crm.mu=0.6 also works on a scene that only names its soil
        set_deep(d, k, v)
    return d


def load(path: str | Path, changes: dict[str, Any] | None = None) -> Scene:
    return build(read(path, changes), Path(path).parent)


def build(d: dict, folder: Path) -> Scene:
    check(d, TOP, "scene")
    for k in ("gravity", "soil", "rover", "motion"):
        if k not in d:
            raise SceneError(f"scene: '{k}' is missing")
    presets = soils()
    if isinstance(d["soil"], str):
        if d["soil"] not in presets:
            raise SceneError(f"soil '{d['soil']}' is not in soils.yaml ({', '.join(presets)})")
        name, soil = d["soil"], copy.deepcopy(presets[d["soil"]])
    else:  # {like: medium, dem: {...}, crm: {...}}
        name = d["soil"].get("like", "medium")
        soil = copy.deepcopy(presets[name])
        for k in ("dem", "crm"):
            soil[k].update(d["soil"].get(k, {}))
        name += " (changed)"
    soil = {k: {q: float(v) for q, v in values.items()} for k, values in soil.items()}  # YAML reads 1e6 as text
    lanes = []
    sweep = d.get("sweep") or {}
    for values in itertools.zip_longest(*sweep.values()) if sweep else [()]:
        one = copy.deepcopy({k: v for k, v in d.items() if k not in ("sweep", "measured")})
        for k, v in zip(sweep, values):
            if k.split(".")[0] not in ("rover", "motion"):
                raise SceneError(f"sweep over '{k}': only rover.* and motion.* can differ within one bed")
            set_deep(one, k, v)
        lanes.append(rover(one, dict(zip(sweep, values)), folder))
    g, slope = float(d["gravity"]), math.radians(float(d.get("slope_deg", 0.0)))
    wheels = [p["shape"]["wheel"] for r in lanes for p in r.specs if "wheel" in (p.get("shape") or {})]
    sizes = [w["radius"] / 20 for w in wheels] + [w["cleat_height"] / 2 for w in wheels if w.get("cleats")]
    sizes += [min(np.ptp(np.concatenate([v for v, _ in p]), axis=0)) / 16 for r in lanes for p in r.pieces if p and not wheels]
    fine = d.get("resolution") or float(np.clip(min(sizes), 0.001, 0.01))
    spacing = {k: float(fine[k] if isinstance(fine, dict) else fine) for k in ("dem", "crm")}
    lo, hi = zip(*(r.extent() for r in lanes))
    lo, hi = np.min(lo, 0), np.max(hi, 0)
    big = max([w["radius"] + w.get("cleat_height", 0.0) for w in wheels] or [0.5 * (hi[0] - lo[0])])
    motion, bed = d["motion"], d.get("bed") or {}
    check(bed, {"length", "width", "depth"}, "bed")
    if "travel" not in motion:
        raise SceneError("motion: 'travel' [m] is missing")
    travel, speed = float(motion["travel"]), float(motion.get("speed", motion.get("rim_speed", 0.05)))
    ahead, speed = (-1 if speed < 0 else 1), abs(speed)
    lane = float(bed.get("width") or (hi[1] - lo[1]) + max(0.6 * big, 0.8 * (hi[1] - lo[1]) if len(lanes[0].specs) < 3 else 0.0))
    margin = 1.05 * big
    length = float(bed.get("length") or travel + (hi[0] - lo[0]) + 0.6 * big)
    depth = float(bed.get("depth") or 0.9 * big)
    start = margin - big - lo[0] if -lo[0] >= big else margin
    if start + travel + hi[0] > length + 0.02 * big:
        raise SceneError(f"bed: {length:.2f} m is too short for {travel:.2f} m of travel (needs {start + travel + hi[0]:.2f} m)")
    if ahead < 0:  # starts at the far end
        start = length - 0.05 * big - hi[0]
    if hi[1] - lo[1] > lane:
        raise SceneError("bed: narrower than the rover")
    for k, r in enumerate(lanes):
        r.lane_y = (k + 0.5 - len(lanes) / 2) * lane - 0.5 * (hi[1] + lo[1])
    r = lanes[0]
    foot = sum(w["width"] * 0.5 * w["radius"] for w in wheels) / len(lanes) or 0.3 * (hi[0] - lo[0]) * (hi[1] - lo[1])
    return Scene(d.get("name", "scene"), g, slope, soil, name, spacing, float(d.get("couple_s", 5e-4)), length, lane * len(lanes), depth, lanes, start,
                 travel, float(motion.get("seconds") or 1.6 * travel / max(speed, 1e-3)), int(d.get("seed", 1)), d.get("measured") or {},
                 r.mech.total_mass * g / foot, math.radians(float(d.get("side_slope_deg", 0.0))), ahead, bool(motion.get("steady_stop", False)))


def soils() -> dict[str, dict]:
    import yaml
    return yaml.safe_load((HERE / "soils.yaml").read_text())


def rover(d: dict, label: dict, folder: Path) -> Rover:
    r, motion = d["rover"], d["motion"]
    check(r, {"parts", "hold", "name"}, "rover")
    check(motion, MOTION, "motion")
    names, parts, pieces, specs, radius = [], [], [], [], []
    for spec in r["parts"]:
        who = f"part '{spec.get('name', len(parts))}'"
        check(spec, PART, who)
        names.append(spec.get("name", f"part{len(parts)}"))
        shape = sh.make(spec["shape"], folder) if spec.get("shape") else None
        if float(spec.get("mass", 0)) <= 0:
            raise SceneError(f"{who}: 'mass' [kg] must be given and positive")
        mass = float(spec["mass"])
        com, inertia = sh.solid_inertia(shape, mass) if shape else (np.zeros(3), np.eye(3) * mass * 1e-4)
        if "com" in spec:
            com = np.array(spec["com"], float)
        if "inertia" in spec:
            inertia = np.diag(np.array(spec["inertia"], float)) if np.ndim(spec["inertia"]) == 1 else np.array(spec["inertia"], float)
        kw: dict[str, Any] = {}
        if parts:
            if spec.get("parent", names[0]) not in names[:-1]:
                raise SceneError(f"{who}: parent '{spec.get('parent')}' must be listed before it")
            axis = np.array(spec.get("axis", [0, 1, 0]), float)
            kw = dict(parent=names.index(spec.get("parent", names[0])), joint=spec.get("joint", "motor"), at=np.array(spec.get("at", [0, 0, 0]), float),
                      axis=axis / np.linalg.norm(axis), stiffness=float(spec.get("stiffness", 0)), damping=float(spec.get("damping", 0)),
                      rest_angle=math.radians(float(spec.get("rest_angle_deg", 0))), torque_max=float(spec.get("torque_max", math.inf)))
            if kw["joint"] not in ("motor", "spring", "free"):
                raise SceneError(f"{who}: joint must be motor, spring or free")
        parts.append(Part(names[-1], mass, inertia, com, **kw))
        pieces.append(shape)
        specs.append(spec)
        w = (spec.get("shape") or {}).get("wheel")
        reach = max(float(np.hypot(v[:, 0], v[:, 2]).max()) for v, _ in shape) if shape else 1.0
        radius.append(float(spec.get("slip_radius") or (w["radius"] + w.get("cleat_height", 0.0) if w else reach)))
    if not any(pieces):
        raise SceneError("rover: no part has a shape")
    slip = motion.get("slip")
    if "rim_speed" in motion:  # the wheels turn at this speed and slip slows the rig, as in a drive; `speed` fixes the rig instead, as in most tests
        if slip is None:
            raise SceneError("motion.rim_speed needs motion.slip")
        speed = float(motion["rim_speed"]) * min(1.0, 1.0 - float(slip))
    else:
        speed = float(motion.get("speed", 0.0))
    hold = list(r.get("hold") or [])
    for k in hold:
        if k not in DOFS:
            raise SceneError(f"rover.hold: '{k}' is not one of {', '.join(DOFS)}")
    if slip is not None and "x" not in hold:
        raise SceneError("motion.slip needs a test rig: add x to rover.hold")
    mech = Mechanism(parts, {k: 0.0 for k in hold})
    spins = np.zeros(len(parts) - 1)
    for i, (p, spec) in enumerate(zip(parts[1:], specs[1:]), 1):
        if p.joint == "motor":
            if slip is not None and not -1 <= float(slip) < 1:
                raise SceneError("motion.slip must be at least -1 and below 1")
            rim = speed if slip is None else speed / (1 - slip) if slip >= 0 else speed * (1 + slip)
            rim -= float(motion.get("turn", 0.0)) * mech.p[i][1]
            spins[i - 1] = rim / radius[i] * float(spec.get("speed_factor", 1.0))
    return Rover(label, mech, pieces, specs, radius, spins, speed if "x" in hold else None, float(motion.get("drawbar", 0.0)))


__all__ = ["Scene", "SceneError", "build", "load", "soils", "turn"]
