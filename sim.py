"""Runs a scene: soil solver and rover motion take turns, exchanging poses and forces every `couple` seconds."""
from __future__ import annotations

import importlib
import json
import math
import time
from pathlib import Path
from typing import Any, Callable

import numpy as np

from . import shapes as sh
from .scene import Rover, Scene

FRAME = 0.01  # [s] between recorded rows
# A drive counts as steady when, from one quarter turn of the wheels to the next, the means change by no more than this (sinkage: this or 5 %, whichever is more).
# The limits are a choice, about the reading error of the published graphs; they are not from a measurement.
STEADY = {"slip": 0.03, "pull": 0.02, "sinkage_mm": 0.3}


def quarter(spin: float, rows: int) -> int:
    """Recorded rows in a quarter turn of a wheel that turns at spin [rad/s]: long enough to average over the cleats. Without a turning wheel, a quarter of the drive."""
    return max(2, int(round(0.5 * math.pi / spin / FRAME))) if spin > 1e-6 else max(2, rows // 4)


def late(rows: list, k: int, n: int) -> dict[str, list[float]] | None:
    """Means of rover k over the last n rows but n, and over the last n; None while there are fewer than 2 n rows."""
    if len(rows) < 2 * n:
        return None
    return {q: [float(np.mean([row[k][q] for row in part])) for part in (rows[-2 * n:-n], rows[-n:])] for q in STEADY}


def settled(w: dict[str, list[float]] | None) -> bool:
    """Whether the two means of `late` differ by no more than STEADY."""
    return w is not None and all(abs(b - a) <= max(STEADY[q], 0.05 * abs(b) if q == "sinkage_mm" else 0.0) for q, (a, b) in w.items())


def slip_of(rim: float, ahead: float) -> float:
    """Slip of a wheel whose rim runs at `rim` while the wheel travels at `ahead` [m/s]."""
    return math.copysign(1.0, rim) * (rim - ahead) / max(abs(rim), abs(ahead), 1e-6)


def slip_from(slip: float, used: float, other: float) -> float:
    """The slip counted from the radius `other`, given the slip counted from the radius `used`."""
    way = ((1.0 - slip) if slip >= 0 else 1.0 / (1.0 + slip)) * used / other  # way travelled / way the rim of radius `other` has rolled
    return 1.0 - way if way <= 1 else 1.0 / way - 1.0


def radii(r: Rover, i: int) -> tuple[float, float]:
    """Drum radius and cleat-tip radius of part i. A published slip is counted from one of them and papers do not always say which, so results give both.
    A part that is not a wheel given by its dimensions has only the radius its scene counts slip from."""
    w = (r.specs[i].get("shape") or {}).get("wheel")
    return (float(w["radius"]), float(w["radius"]) + float(w.get("cleat_height", 0.0))) if w else (r.slip_radius[i],) * 2


def forces(rows: list, k: int, driven: list[str], weight: float, ahead: int = 1) -> dict[str, Any]:
    """Means over `rows` for rover k, each divided by the weight: thrust = force along the way on the driven wheels, drag = force against the way on the other
    parts (a tail, a body that touches the soil), drag_load = what those other parts carry, part_force = [along the way, up] of every part.
    On level ground thrust = drag: a rover that pulls nothing slips as much as its wheels need to make up for the drag of what it trails."""
    f = {n: np.mean([row[k]["parts"][n]["force"] for row in rows], axis=0) / weight for n in rows[0][k]["parts"]}
    rest = [n for n in f if n not in driven]
    return {"thrust": round(float(sum(ahead * f[n][0] for n in f if n in driven)), 4), "drag": round(float(sum(-ahead * f[n][0] for n in rest)), 4),
            "drag_load": round(float(sum(f[n][2] for n in rest)), 4), "part_force": {n: [round(float(ahead * v[0]), 4), round(float(v[2]), 4)] for n, v in f.items()}}


def angles(r: np.ndarray) -> tuple[float, float, float]:
    """roll, pitch (+ = nose down), yaw [rad]"""
    return math.atan2(r[2, 1], r[2, 2]), math.asin(max(-1.0, min(1.0, -r[2, 0]))), math.atan2(r[1, 0], r[0, 0])


class Simulation:
    def __init__(self, scene: Scene, solver: str, say=print, frames: int = 0):
        self.sc, self.say, self.t0, self.frames = scene, say, time.time(), frames
        self.solids = [(r, i) for r in scene.rovers for i, p in enumerate(r.pieces) if p]
        bodies = []
        for r, i in self.solids:
            w = (r.specs[i]["shape"] or {}).get("wheel")
            bodies.append((r.pieces[i], sh.wheel_skin(h=scene.spacing[solver], **w) if w and solver == "crm" else None))
        tall = max(float(r.extent()[1][2] - r.extent()[0][2]) for r in scene.rovers)
        self.bed = importlib.import_module(f"regosim.{solver}").Bed(
            scene.soil[solver], scene.gravity_vector, scene.length, scene.width, scene.depth, scene.spacing[solver], scene.pressure, scene.seed, bodies, tall)
        self.time, self.rows, self.shots, self.ended_steady = 0.0, [], [], False

    def _log(self, text: str) -> None:
        self.say("[%s] %4.0f s  %s" % (self.bed.kind, time.time() - self.t0, text))

    def _place(self, height: float) -> None:
        for r in self.sc.rovers:
            r.mech.pos = np.array([self.sc.start_x, r.lane_y, height - r.lowest()])
            r.mech.place()

    def _exchange(self, dt: float, extra: float = 0.0, held: float = 0.0, drive: bool = False) -> None:
        """One turn: rovers move under the last soil forces, then the soil follows."""
        g = self.sc.gravity_vector
        k = 0
        for r in self.sc.rovers:
            wrenches = [(np.zeros(3), np.zeros(3)) for _ in r.pieces]
            for i, p in enumerate(r.pieces):
                if p:
                    wrenches[i] = self.bed.wrench(k)
                    k += 1
            r.last = wrenches
            weight = r.mech.total_mass * g
            back = np.array([-r.drawbar * abs(weight[2]) if drive else 0.0, 0.0, 0.0])
            r.mech.step(dt, wrenches, g * (1.0 - held) + back / r.mech.total_mass, extra)
        k = 0
        for r in self.sc.rovers:
            speeds = r.mech.velocities()
            for i, p in enumerate(r.pieces):
                if p:
                    self.bed.set(k, r.mech.p[i], r.mech.r[i], *speeds[i])
                    k += 1
        self.bed.advance(dt)
        self.time += dt

    def run(self, control: Callable[[float, Rover], np.ndarray] | None = None) -> dict[str, Any]:
        """`control(seconds, rover)` may return new wheel speeds [rad/s] every FRAME: the hook for a driving algorithm. rover.mech holds the pose."""
        sc, dt = self.sc, self.sc.couple
        self._place(self.bed.park + 0.002)
        poses = [(r.mech.p[i].copy(), r.mech.r[i].copy()) for r, i in self.solids]
        fastest = max([abs(w) * q for r in sc.rovers for w, q in zip(r.motor_speed, r.slip_radius[1:])] + [0.1])
        self.top = self.bed.start(poses, fastest)
        self._log("%d rovers with %d parts on %.2f x %.2f x %.2f m of %s soil: %s" % (len(sc.rovers), len(self.solids), sc.length, sc.width, sc.depth, sc.soil_name,
                                                                                    json.dumps(self.bed.about())))
        self._place(max(self.top, self.bed.peak) + 0.0005)
        slow = math.sqrt(9.81 / sc.gravity)
        n = int(0.5 * slow / dt)
        for k in range(n):  # set down gently: the weight comes on over half a second (longer at low gravity)
            self._exchange(dt, extra=30.0 / slow, held=max(0.0, 1.0 - 1.25 * k / n))
        for k in range(int(0.15 * slow / dt)):
            self._exchange(dt, extra=5.0 / slow)
        self.rest = [r.mech.pos.copy() for r in sc.rovers]
        self._log("standing, sinkage %s mm" % ", ".join("%.1f" % (1e3 * max(self.sinkage(r).values())) for r in sc.rovers))
        begin, frame_n = self.time, max(1, int(round(FRAME / dt)))
        total = int(sc.seconds / (dt * frame_n))
        shot_every = max(1, total // self.frames) if self.frames else 0
        for f in range(total):
            for r in sc.rovers:
                ramp = min(1.0, (self.time - begin) / (0.1 * slow))
                if control is not None:
                    r.motor_speed = np.asarray(control(self.time - begin, r), float)
                r.mech.command[:] = ramp * r.motor_speed
                if r.rig_speed is not None:
                    r.mech.held[0] = ramp * r.rig_speed
            sums = None
            for _ in range(frame_n):
                self._exchange(dt, drive=True)
                now = [np.array([np.concatenate(w) for w in r.last]) for r in sc.rovers]
                sums = now if sums is None else [a + b for a, b in zip(sums, now)]
            self.rows.append([self._row(r, s / frame_n) for r, s in zip(sc.rovers, sums)])
            if shot_every and f % shot_every == 0:
                self.shots.append((self.time - begin, self.bed.points(), [(r.mech.p[i].copy(), r.mech.r[i].copy()) for r, i in self.solids]))
            moved = max(sc.ahead * (r.mech.pos[0] - q[0]) for r, q in zip(sc.rovers, self.rest))
            if (f + 1) % max(1, total // 12) == 0 or moved >= sc.travel:
                self._log("%.2f s, moved %s mm | slip %s | sinkage %s mm" % (self.time - begin, " ".join("%.0f" % (1e3 * (r.mech.pos[0] - q[0])) for r, q in zip(sc.rovers, self.rest)),
                          " ".join("%.2f" % self._mean(k, "slip", 0.25) for k in range(len(sc.rovers))), " ".join("%.1f" % self._mean(k, "sinkage_mm", 0.25) for k in range(len(sc.rovers)))))
            if moved >= sc.travel:
                break
            if sc.steady_stop and f % 10 == 9 and all(len(self.rows) >= 4 * self._quarter(k) and self.steady(k) for k in range(len(sc.rovers))):
                self.ended_steady = True
                self._log("steady after %.2f s: stopped before the end of the way" % (self.time - begin))
                break
            if any(abs(q) > 1.2 for r in sc.rovers for q in angles(r.mech.rot)[:2]):
                self._log("a rover has turned over")
                break
        return self.summary()

    def sinkage(self, r: Rover) -> dict[str, float]:
        """Depth of the lowest point of every part below the untouched surface [m]."""
        return {b.name: self.top - r.mech.p[i][2] - sh.lowest(p, r.mech.r[i]) for i, (b, p) in enumerate(zip(r.mech.parts, r.pieces)) if p}

    def _row(self, r: Rover, forces: np.ndarray) -> dict[str, Any]:
        m, roll_pitch_yaw = r.mech, angles(r.mech.rot)
        v, motors = float(m.speed[:3] @ m.rot[:, 0]), {}
        speeds = m.velocities()
        for i, b in enumerate(m.parts[1:], 1):
            if b.joint == "motor":
                spin, ahead = float(m.speed[5 + i]), float(speeds[i][0] @ m.rot[:, 0])
                motors[b.name] = {"slip": slip_of(spin * r.slip_radius[i], ahead), "torque": float(m.motor_torque[i - 1]),
                                  **{q: slip_of(spin * a, ahead) for q, a in zip(("slip_rim", "slip_tip"), radii(r, i))}}
        depth = self.sinkage(r)
        driven = [depth[k] for k in motors if k in depth] or list(depth.values())
        weight = -m.total_mass * float(self.sc.gravity_vector[2])
        wheels = [i for i, b in enumerate(m.parts) if b.name in motors] or list(range(len(m.parts)))
        return {"t": self.time, "x": float(m.pos[0]), "y": float(m.pos[1]), "z": float(m.pos[2]), "roll": roll_pitch_yaw[0], "pitch": roll_pitch_yaw[1],
                "yaw": roll_pitch_yaw[2], "speed": v, **{s: float(np.mean([q[s] for q in motors.values()])) if motors else 0.0 for s in ("slip", "slip_rim", "slip_tip")},
                "sinkage_mm": 1e3 * float(np.mean(driven)), "pull": float(forces[:, 0].sum() / weight), "held": float(forces[:, 2].sum() / weight),
                "torque": float(np.sum([q["torque"] for q in motors.values()])), "wheel_share": float(forces[wheels, 2].sum() / weight),
                "parts": {b.name: {"force": forces[i, :3].round(5).tolist(), "sinkage_mm": round(1e3 * depth[b.name], 2),
                                     **({"spin": round(float(m.speed[5 + i]), 4)} if b.joint == "free" else {})} for i, b in enumerate(m.parts) if b.name in depth}}

    def _mean(self, rover: int, key: str, share: float = 0.5) -> float:
        use = self.rows[-max(1, int(len(self.rows) * share)):]
        return float(np.mean([q[rover][key] for q in use]))

    def _quarter(self, k: int) -> int:
        """Rows in a quarter turn of the fastest wheel of rover k."""
        r = self.sc.rovers[k]
        return quarter(float(np.abs(r.motor_speed).max()) if len(r.motor_speed) else 0.0, len(self.rows))

    def late(self, k: int) -> dict[str, list[float]] | None:
        """Means over the last quarter turn of rover k's wheels but one, and over the last; None while the drive is shorter than the two."""
        return late(self.rows, k, self._quarter(k))

    def steady(self, k: int) -> bool:
        """Whether slip, pull and sinkage of rover k have stopped changing (limits: STEADY)."""
        return settled(self.late(k))

    def summary(self) -> dict[str, Any]:
        """Averages over the second half of the way, by when the wheels have reached their depth; over the last two quarter turns if the drive ended by motion.steady_stop.

        `steady` says whether the drive had settled by its end and `late` gives the two means it was judged by. A result that is not steady is the state at the end
        of a drive that was too short, not a property of rover and soil: drive farther (motion.travel) before quoting it.
        `slip` is counted from the radius the scene names (slip_radius; the cleat tips if it names none), `slip_rim` from the drum and `slip_tip` from the cleat tips.
        `thrust`, `drag`, `drag_load` and `part_force` say which part makes and which part costs the pull: see `forces`.
        """
        out = []
        for k, r in enumerate(self.sc.rovers):
            if self.ended_steady:
                half = self.rows[-2 * self._quarter(k):]
                mean = lambda q, k=k, half=half: float(np.mean([row[k][q] for row in half]))
            else:
                half = self.rows[len(self.rows) // 2:]
                mean = lambda q, k=k: self._mean(k, q)
            span = half[-1][k]["t"] - half[0][k]["t"]
            one = {**r.label, **{q: round(mean(q), 4) for q in ("slip", "slip_rim", "slip_tip", "pull", "held", "torque", "sinkage_mm", "wheel_share")}}
            one.update(forces(half, k, [b.name for b in r.mech.parts[1:] if b.joint == "motor"], -r.mech.total_mass * float(self.sc.gravity_vector[2]), self.sc.ahead))
            w = self.late(k)
            one["steady"] = settled(w)
            one["late"] = {q: [round(a, 4), round(b, 4)] for q, (a, b) in w.items()} if w else None
            spin = float(np.abs(r.motor_speed).max()) if len(r.motor_speed) else 0.0
            one["wheel_turns"] = round(spin * (self.rows[-1][k]["t"] - self.rows[0][k]["t"] + FRAME) / (2 * math.pi), 2)
            if not one["steady"]:
                self._log("NOT STEADY %s: %s" % (json.dumps(r.label) if r.label else "", "shorter than half a turn of the wheels" if not w else
                          ", ".join("%s %.3g -> %.3g" % (q, a, b) for q, (a, b) in w.items()) + " over the last two quarter turns"))
            one["pull_spread"] = round(float(np.std([np.mean([q[k]["pull"] for q in part]) for part in np.array_split(np.array(half, object), 3)])), 4)
            one["speed_mps"] = round((half[-1][k]["x"] - half[0][k]["x"]) / span, 5) if span > 0 else 0.0
            one["moved_m"] = round(self.rows[-1][k]["x"] - self.rest[k][0], 4)
            one["drift_m"] = round(self.rows[-1][k]["y"] - self.rest[k][1], 4)  # + = to the left
            one["roll_deg"] = round(math.degrees(mean("roll")), 2)
            one["turned_deg"] = round(math.degrees(self.rows[-1][k]["yaw"]), 2)
            one["pitch_deg"] = round(math.degrees(mean("pitch")), 2)
            one["sinkage_moving_mm"] = round(1e3 * float(self.rest[k][2]) - 1e3 * mean("z"), 2)
            reach = max(float(np.hypot(v[:, 0], v[:, 2]).max()) for p in r.pieces if p for v, _ in p)
            if sum(p is not None for p in r.pieces) == 1:  # a single wheel in a rig: depth of the cleat circle
                one["tip_sinkage_mm"] = round(1e3 * (self.top + reach - mean("z")), 2)
            one["part_sinkage_mm"] = {n: round(float(np.mean([q[k]["parts"][n]["sinkage_mm"] for q in half])), 2) for n in half[0][k]["parts"]}
            out.append(one)
        return {"scene": self.sc.name, "solver": self.bed.kind, "soil": self.sc.soil_name, "soil_values": self.bed.c, "gravity": self.sc.gravity,
                "slope_deg": round(math.degrees(self.sc.slope), 2), "side_slope_deg": round(math.degrees(self.sc.side_slope), 2), "bed": self.bed.about(), "wall_s": round(time.time() - self.t0), "rovers": out}

    def save(self, folder: Path, result: dict[str, Any]) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "result.json").write_text(json.dumps(result, indent=1))
        (folder / "history.json").write_text(json.dumps(self.rows))
        if self.shots:
            np.savez_compressed(folder / "frames.npz", t=[q[0] for q in self.shots], soil=np.array([q[1] for q in self.shots], np.float32),
                                pos=np.array([[p for p, _ in q[2]] for q in self.shots]), rot=np.array([[r for _, r in q[2]] for q in self.shots]), top=self.top)
