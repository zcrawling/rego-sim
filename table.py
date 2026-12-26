"""Forces on one wheel over load and slip, written as the table that a drive simulator looks up (loonar_sim/physics/grain_table.py)."""
from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np

from .scene import Scene, SceneError, build, read


def rig(d: dict, part: str | None, loads: list[float] | None, slips: list[float], roll: float | None = None) -> tuple[dict, list[float]]:
    """Scene with one copy of the wheel per load and slip, all side by side in one bed: only the height of each is free.

    roll [m] is how far the rims turn. The default is enough at little slip. A wheel that slips much keeps digging: beyond 0.3 slip use 0.8 m or more.
    """
    parts = d["rover"]["parts"]
    wheels = [p for p in parts[1:] if p.get("joint", "motor") == "motor" and p.get("shape")]
    if part:
        wheels = [p for p in parts if p.get("name") == part]
    if not wheels:
        raise SceneError(f"no wheel '{part or ''}' in this rover")
    wheel, g = copy.deepcopy(wheels[0]), float(d["gravity"])
    if not loads:
        share = sum(float(p["mass"]) for p in parts) * g / max(1, len([p for p in parts[1:] if p.get("joint", "motor") == "motor"]))
        loads = [round(q * share, 4) for q in (0.4, 1.0, 1.8)]
    if sorted(loads) != loads or len(loads) < 2 or sorted(slips) != slips:
        raise SceneError("loads and slips must rise, and at least two loads are needed")
    wheel.update(name="wheel", parent="rig", at=[0, 0, 0], joint="motor", mass=0.2 * loads[0] / g)
    wheel.pop("torque_max", None)
    wheel.pop("inertia", None)
    size = (wheel["shape"].get("wheel") or {}).get("radius", 0.05)
    grid = [(a, b) for a in loads for b in slips]
    m = d["motion"]
    rim = float(m.get("speed", m.get("rim_speed", 0.05)))
    return {**{k: d[k] for k in ("gravity", "soil", "resolution", "seed") if k in d}, "name": "wheel table",
            "rover": {"hold": ["x", "y", "roll", "pitch", "yaw"], "parts": [{"name": "rig", "mass": 1.0}, wheel]},
            "motion": {"rim_speed": rim, "slip": 0.0, **({"travel": roll * (1 - max(0.0, slips[0])) + 0.01, "seconds": roll / rim} if roll else
                                                       {"travel": 3.2 * size, "seconds": 3.4 * size / rim})},
            "sweep": {"rover.parts.0.mass": [a / g - wheel["mass"] for a, _ in grid], "motion.slip": [b for _, b in grid]}}, loads


def make(path: Path, changes: dict, solver: str, part: str | None, loads: list[float] | None, slips: list[float], out: Path) -> None:
    from .sim import Simulation
    d = read(path, changes)
    wish = d.pop("table", {})  # e.g. table.roll=0.8 table.slips=[0.35,0.5,0.65,0.8]
    loads, slips = wish.get("loads", loads), wish.get("slips", slips)
    d, loads = rig(d, part, loads, slips, wish.get("roll"))
    scene: Scene = build(d, path.parent)
    r = Simulation(scene, solver, say=lambda s: print(s, flush=True)).run()
    write(r, scene, loads, slips, out, str(path))


def write(result: dict, scene: Scene, loads: list[float], slips: list[float], out: Path, source: str) -> None:
    q = np.array([[r["pull"], r["torque"] / a, r["tip_sinkage_mm"] / 1e3] for r, a in zip(result["rovers"], np.repeat(loads, len(slips)))])
    q = q.reshape(len(loads), len(slips), 3)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(dict(
        about=dict(made_by=f"regosim table ({solver_name(result['solver'])})", scene=source, soil=result["soil"], values=result["soil_values"], gravity=result["gravity"],
                   wheel=scene.rovers[0].specs[1]["shape"], bed=result["bed"]),
        loads_n=loads, slips=slips, pull=np.round(q[..., 0], 4).tolist(), torque_m=np.round(q[..., 1], 5).tolist(), sink_m=np.round(q[..., 2], 5).tolist()), indent=1))


def solver_name(kind: str) -> str:
    return {"dem": "Project Chrono DEM-Engine", "crm": "Project Chrono CRM"}.get(kind, kind)


def join(short: Path, long: Path, out: Path) -> None:
    """One table: the short runs up to the smallest slip of the long ones, the long runs from there on."""
    a, b = json.loads(short.read_text()), json.loads(long.read_text())
    if a["loads_n"] != b["loads_n"] or a["about"]["soil"] != b["about"]["soil"]:
        raise SceneError("the two tables are for different loads or soils")
    n = sum(s < b["slips"][0] - 1e-9 for s in a["slips"])
    for k in ("pull", "torque_m", "sink_m"):
        a[k] = [p[:n] + q for p, q in zip(a[k], b[k])]
    a["slips"], a["about"]["long_runs"] = a["slips"][:n] + b["slips"], b["about"]
    out.write_text(json.dumps(a, indent=1))
