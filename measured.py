"""Results against the measurements written in the scene file (its `measured` block).

`role` in that block says, for each solver, what the experiment was to the soil setting it is computed with: fitted = the setting was chosen with it,
seen = other values were tried on it and the setting kept, check = the setting was not chosen with it. Only a check tests the setting.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .sim import settled

HERE = Path(__file__).resolve().parent
WORDS = ("at", "doubt", "role")  # entries of a line that are not a (measured, computed) pair


def scene_of(result: dict):
    """The scene a result was computed from: its file with its changes."""
    from .scene import load
    path = Path(result["file"])
    return load(path if path.exists() else HERE / "experiments" / path.name, result.get("changes"))


def complete(result: dict, rows: list | None = None) -> dict:
    """Adds, in place, what results written before sim.py gave both slips, the forces by part and bed.surface_mm lack; `rows` is the run's history.json, if there is one.

    - CRM counted sinkage from height 0 while the top layer of soil points lay at round(depth / spacing) * spacing - depth above it (crm.layers; up to half
      a spacing either way, e.g. +1 mm for 54 mm at 2.5 mm). That height goes into bed.surface_mm and is added to sinkage_mm, part_sinkage_mm, tip_sinkage_mm,
      late.sinkage_mm and to the sinkage of `rows`. sinkage_moving_mm is a difference and stays.
    - slip_rim and slip_tip, converted from slip with the radii of the scene.
    - thrust, drag, drag_load and part_force (sim.forces) from `rows`, over the rows the result was averaged over.
    A result that has bed.surface_mm, slip_rim and thrust is returned as it is.
    """
    rovers, bed = result["rovers"], result.get("bed") or {}
    datum = result.get("solver") == "crm" and "surface_mm" not in bed
    if not datum and all("slip_rim" in r and "thrust" in r for r in rovers):
        return result
    from . import sim
    from .crm import layers
    sc = scene_of(result)
    up = 0.0
    if datum:
        h = sc.spacing["crm"]
        up = round(1e3 * (layers(sc.depth, h) * h - sc.depth), 3)
        result["bed"] = {**bed, "depth_mm": round(1e3 * sc.depth, 3), "surface_mm": up}
        for row in rows or []:
            for one in row:
                one["sinkage_mm"] = one["sinkage_mm"] + up
                for part in one.get("parts", {}).values():
                    part["sinkage_mm"] = round(part["sinkage_mm"] + up, 2)
    for k, r in enumerate(rovers):
        rover = sc.rovers[min(k, len(sc.rovers) - 1)]
        driven = [i for i, b in enumerate(rover.mech.parts) if i and b.joint == "motor"]
        if up:
            for q in ("sinkage_mm", "tip_sinkage_mm"):
                if q in r:
                    r[q] = round(r[q] + up, 4)
            if "part_sinkage_mm" in r:
                r["part_sinkage_mm"] = {n: round(v + up, 2) for n, v in r["part_sinkage_mm"].items()}
            if r.get("late") and "sinkage_mm" in r["late"]:
                r["late"]["sinkage_mm"] = [round(v + up, 4) for v in r["late"]["sinkage_mm"]]
        if "slip_rim" not in r and driven and "slip" in r:
            for j, q in enumerate(("slip_rim", "slip_tip")):
                r[q] = round(float(np.mean([sim.slip_from(r["slip"], rover.slip_radius[i], sim.radii(rover, i)[j]) for i in driven])), 4)
        if "thrust" not in r and rows and "parts" in rows[0][k]:
            n = sim.quarter(float(np.abs(rover.motor_speed).max()) if len(rover.motor_speed) else 0.0, len(rows))
            # the second half of the drive, or its last two quarter turns if it ended by motion.steady_stop: whichever gives the slip the result holds
            used = min((rows[len(rows) // 2:], rows[-2 * n:]), key=lambda part: abs(float(np.mean([row[k]["slip"] for row in part])) - r.get("slip", 0.0)))
            r.update(sim.forces(used, k, [rover.mech.parts[i].name for i in driven], -rover.mech.total_mass * float(sc.gravity_vector[2]), sc.ahead))
    return result


def read(folder: Path, history: bool = False) -> tuple[dict, list | None]:
    """The result of a run, completed (see `complete`), and its recorded rows; the rows are read only if the result needs them or `history` asks for them."""
    f = folder / "result.json" if folder.is_dir() else folder
    result = json.loads(f.read_text())
    old = (result.get("solver") == "crm" and "surface_mm" not in (result.get("bed") or {})) or any("thrust" not in r or "steady" not in r for r in result["rovers"])
    rows = json.loads(f.with_name("history.json").read_text()) if (old or history) and f.with_name("history.json").exists() else None
    return complete(result, rows), rows


def pairs(result: dict) -> list[dict]:
    """One line per computed rover: what was measured (interpolated between the published points) and what came out."""
    import yaml
    path = Path(result["file"])
    m = yaml.safe_load((path if path.exists() else HERE / "experiments" / path.name).read_text()).get("measured")
    if not m:
        raise SystemExit(f"{result['file']}: this scene names no measurements")
    out = []
    for r in result["rovers"]:
        one: dict = {}
        # doubts about the computed value itself, before any comparison: the drive had not settled, or the soil did not carry the weight
        doubt = [f"held {r['held']:.2f}"] * (abs(r["held"] - 1) > 0.02)
        if r.get("steady") is False:  # absent in results written before sim.py judged this
            w = r.get("late")
            doubt.insert(0, "not steady: " + (", ".join(f"{q} {a:.3g} -> {b:.3g}" for q, (a, b) in w.items() if not settled({q: [a, b]})) if w else "too short"))
        if m["kind"] == "wheel_at_slip":
            s = r["motion.slip"]
            one = {"at": f"slip {s:.0%}", "pull / load": (float(np.interp(s, m["slip"], m["pull"])), r["pull"]),
                   "sinkage while moving [mm]": (float(np.interp(s, m["slip"], m["sinkage_moving_mm"])), r["sinkage_moving_mm"])}
        elif m["kind"] == "slip_at_drawbar":
            q = r["motion.drawbar"]
            one = {"at": f"slope {np.degrees(np.arctan(q)):.0f} deg", "slip": (float(np.interp(q, m["drawbar"], m["slip"])), r["slip"])}
        elif m["kind"] == "rover_slip":
            q = result["slope_deg"]
            one = {"at": f"slope {q:.0f} deg", "slip": (float(np.interp(q, m["slope_deg"], m["slip"])), r["slip"])}
        out.append({**one, "doubt": ", ".join(doubt), "role": (m.get("role") or {}).get(result["solver"], "")})
    return out


def compare(files: list[Path]) -> None:
    for f in files:
        result = read(f)[0]
        changed = " ".join(f"{k}={v}" for k, v in result.get("changes", {}).items())
        print(f"\n{result['scene']} | {result['solver'].upper()} {result['soil']} {changed} | {result['wall_s'] / 60:.0f} min")
        rows = pairs(result)
        for row in rows:
            print("  " + row["at"].ljust(12) + " | ".join(f"{k}: measured {a:.3g}, computed {b:.3g}" for k, (a, b) in ((k, v) for k, v in row.items() if k not in WORDS))
                  + (f"   ({row['doubt']})" if row["doubt"] else ""))
        for k in rows[0]:
            if k not in WORDS:
                e = [b - a for a, b in (r[k] for r in rows)]
                print(f"  mean error of {k}: {np.mean(e):+.3g}, typical (rms) {np.sqrt(np.mean(np.square(e))):.3g}")
