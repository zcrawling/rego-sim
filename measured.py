"""Results against the measurements written in the scene file (its `measured` block)."""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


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
        out.append(one)
    return out


def compare(files: list[Path]) -> None:
    for f in files:
        result = json.loads((f / "result.json" if f.is_dir() else f).read_text())
        changed = " ".join(f"{k}={v}" for k, v in result.get("changes", {}).items())
        print(f"\n{result['scene']} | {result['solver'].upper()} {result['soil']} {changed} | {result['wall_s'] / 60:.0f} min")
        rows = pairs(result)
        for row in rows:
            print("  " + row["at"].ljust(12) + " | ".join(f"{k}: measured {a:.3g}, computed {b:.3g}" for k, (a, b) in ((k, v) for k, v in row.items() if k != "at")))
        for k in rows[0]:
            if k != "at":
                e = [b - a for a, b in (r[k] for r in rows)]
                print(f"  mean error of {k}: {np.mean(e):+.3g}, typical (rms) {np.sqrt(np.mean(np.square(e))):.3g}")
