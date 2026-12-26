"""python -m regosim run SCENE.yaml --solver dem|crm [--set motion.speed=0.05 ...] [--out FOLDER] [--frames N]
python -m regosim check SCENE.yaml          read the scene and print what would run, without a graphics card
python -m regosim table SCENE.yaml --solver dem|crm --part WHEEL --loads 0.3,0.65,1.1 --out TABLE.json
                                            forces on one wheel of the scene's rover over load [N] and slip, for a drive simulator
python -m regosim compare RESULT.json ...   results against the measurements named in their scenes
python -m regosim video FOLDER              film of a run made with --frames (needs matplotlib and ffmpeg)

On the server start it with:  bash scripts/run_chrono.sh dem|crm python -m regosim run SCENE.yaml --solver dem|crm
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

from .scene import SceneError, load


def main() -> None:
    ap = argparse.ArgumentParser(prog="regosim", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["run", "check", "table", "compare", "video"])
    ap.add_argument("files", nargs="+", type=Path)
    ap.add_argument("--solver", choices=["dem", "crm"], default="crm")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--frames", type=int, default=0, help="pictures of the soil to keep for a video")
    ap.add_argument("--part", help="table: which wheel (default: the first driven part)")
    ap.add_argument("--loads", help="table: newtons, rising (default: 0.4, 1 and 1.8 times the wheel's share of the weight)")
    ap.add_argument("--slips", default="-0.4,-0.2,0,0.1,0.2,0.35,0.55,0.8")
    a = ap.parse_args()
    if a.what == "video":
        from .video import film
        return [print(film(f)) for f in a.files] and None
    if a.what == "compare":
        from .measured import compare
        return compare(a.files)
    changes = {}
    for item in a.set:
        k, _, v = item.partition("=")
        try:
            changes[k] = json.loads(v)
        except json.JSONDecodeError:
            changes[k] = v
    try:
        if a.what == "table":
            from .table import make
            out = a.out or Path("wheel_table.json")
            make(a.files[0], changes, a.solver, a.part, a.loads and [float(q) for q in a.loads.split(",")], [float(q) for q in a.slips.split(",")], out)
            print("RESULT", out, flush=True)
            os._exit(0)
        scene = load(a.files[0], changes)
    except SceneError as e:
        sys.exit(f"{a.files[0]}: {e}")
    if a.what == "check":
        print(f"{scene.name}: gravity {scene.gravity}, slope {scene.slope:.3f} rad, {scene.soil_name} soil, bed {scene.length:.3f} x {scene.width:.3f} x {scene.depth:.3f} m, "
              + ", ".join(f"{k} {1e3 * h:.2f} mm (about {scene.length * scene.width * scene.depth / h ** 3:.0f} points)" for k, h in scene.spacing.items())
              + f", at most {scene.seconds:.1f} s")
        for r in scene.rovers:
            print("  rover", r.label or "", f"{r.mech.total_mass:.3f} kg, parts:", ", ".join(f"{p.name} ({p.joint})" for p in r.mech.parts), "| wheels [rad/s]", r.motor_speed.round(3).tolist())
        return
    from .sim import Simulation
    sim = Simulation(scene, a.solver, say=lambda s: print(s, flush=True), frames=a.frames)
    result = {**sim.run(), "file": str(a.files[0]), "changes": changes}
    if a.out:
        sim.save(a.out, result)
    for one in result["rovers"]:
        print("ROVER " + json.dumps(one), flush=True)
    print("RESULT " + json.dumps({k: v for k, v in result.items() if k != "rovers"}), flush=True)
    sys.stdout.flush()
    os._exit(0)  # the grain solver's threads can hang on exit


if __name__ == "__main__":
    main()
