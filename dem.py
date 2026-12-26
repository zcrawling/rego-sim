"""Soil as grains: Chrono DEM-Engine. Same interface as crm.py."""
from __future__ import annotations

import math
import os
import tempfile

import numpy as np

from . import shapes as sh
from .mechanism import quaternion

ROLLING = """// Elastic-plastic rolling resistance (type C of Ai et al. 2011, the law of the published FJS-1 and Toyoura calibrations):
    // a spring that holds a resting grain and yields at Crr * R * normal force. DEM-Engine's own law only opposes motion, so slopes creep.
    if (Crr_cnt > 0.f) {
        float3 omegaA = ARotVel, omegaB = BRotVel;
        applyOriQToVector3(omegaA, AOriQ);
        applyOriQToVector3(omegaB, BOriQ);
        float3 rolling = omegaA - omegaB;
        rolling -= dot(rolling, B2A) * B2A;
        float3 turn = make_float3(turn_x, turn_y, turn_z);
        turn -= dot(turn, B2A) * B2A;
        turn += ts * rolling;
        const float r_eff = 0.5f * overlapArea / (deme::PI * overlapDepth);
        const float kr = 2.25f * (4.f / 3.f) * E_cnt * cnt_rad * Crr_cnt * Crr_cnt * r_eff * r_eff;
        float3 couple = -kr * turn;
        const float size = length(couple), most = Crr_cnt * r_eff * length(force);
        if (size > most) {
            couple = (most / size) * couple;
            turn = (-1.f / kr) * couple;
        }
        A_only_torque += couple;
        B_only_torque -= couple;
        turn_x = turn.x;
        turn_y = turn.y;
        turn_z = turn.z;
    }

    """


def contact_law() -> str:
    """DEM-Engine's cohesive law with two parts exchanged: rolling resistance (above), and its mass-proportional pull, which would
    change with nothing but the grain density, by coh * d^2."""
    import deme
    text = open(os.path.join(deme.GetDEMEDataFile(""), "..", "kernel", "DEMUserScripts", "ForceModelWithCohesion.cu")).read()
    old, gate = "force += Cohesion_coeff * mass_eff * (-B2A);", "if (overlapDepth > 0) {"
    if text.count(old) != 1 or text.count(gate) != 1:
        raise RuntimeError("DEM-Engine changed its cohesion script; regosim/dem.py was written for 3.2.0")
    text = text.replace(gate, "if (overlapDepth > 0 && overlapArea > 0) {")  # rounding makes the area of a grazing contact negative
    a, b = text.index("// Relative rolling and spin"), text.index("// Tangential force part")
    text = text[:a] + ROLLING + text[b:]
    text = text.replace("    delta_time = 0;\n", "    delta_time = 0;\n    turn_x = 0;\n    turn_y = 0;\n    turn_z = 0;\n")
    return text.replace(old, "if (Cohesion_coeff > 0.f) {\n        const float d_pair = 4.f * ARadius * BRadius / (ARadius + BRadius);\n"
                             "        force += Cohesion_coeff * d_pair * d_pair * (-B2A);\n    }")


class Bed:
    kind = "dem"

    def __init__(self, soil: dict, gravity: np.ndarray, length: float, width: float, depth: float, spacing: float, pressure: float, seed: int,
                 bodies: list[tuple[list[sh.Piece], np.ndarray | None]], tall: float):
        import deme
        c = {"mu_metal": 0.5, "spread": 0.15, "dt_share": 0.2, "d": 0.8 * spacing, "E": float(np.clip(1500 * pressure, 1e6, 1e7)), **soil}
        self.c, self.area, self.width = c, length * width, width
        self.g = float(np.linalg.norm(gravity))
        s = self.s = deme.DEMSolver([0])
        s.SetVerbosity("ERROR")
        s.SetDEME2MeshBehavior(True)
        prop = {"E": c["E"], "nu": c["nu"], "CoR": c["restitution"], "mu": c["mu"], "Crr": c["roll"], "Cohesion": c["coh"]}
        grain, metal = s.LoadMaterial(prop), s.LoadMaterial({**prop, "mu": c["mu_metal"], "Cohesion": 0.0})
        for name, value in (("mu", c["mu_metal"]), ("Crr", c["roll"]), ("CoR", c["restitution"]), ("Cohesion", 0.0)):
            s.SetMaterialPropertyPair(name, grain, metal, value)
        m = s.DefineContactForceModel(contact_law())
        m.SetMustHaveMatProp({"E", "nu", "CoR", "mu", "Crr", "Cohesion"})
        m.SetMustPairwiseMatProp({"CoR", "mu", "Crr", "Cohesion"})
        m.SetPerContactWildcards({"delta_time", "delta_tan_x", "delta_tan_y", "delta_tan_z", "turn_x", "turn_y", "turn_z"})
        rng = np.random.default_rng(seed)
        sizes = c["d"] * np.linspace(1 - c["spread"], 1 + c["spread"], 5)
        kinds = [self._kind(float(d), grain) for d in sizes]
        shear = c["E"] / 2 / (1 + c["nu"])
        self.dt = c["dt_share"] * math.pi * sizes[0] * (0.245 if c["shape"] else 0.5) * math.sqrt(c["rho"] / shear) / (0.163 * c["nu"] + 0.877)
        s.SetTimeStepSize(self.dt)
        s.SetCDUpdateFreq(20)
        s.SetExpandSafetyType("auto")
        s.SetExpandSafetyMultiplier(1.2)
        s.SetErrorOutVelocity(20.0)
        p = 1.03 * sizes[-1] * (1.12 if c["shape"] else 1.0)
        n = int(depth * self.area * 0.58 / np.mean([k[1] for k in kinds]))
        ax = [np.arange(a + p / 2, b - p / 2 + 1e-9, p) for a, b in ((0, length), (-width / 2, width / 2), (0, 5 * depth))]
        x = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
        x = (x[np.argsort(x[:, 2], kind="stable")] + rng.uniform(-0.012 * p, 0.012 * p, x.shape))[:n]
        assert len(x) == n, "lattice too low"
        self.count, self.park = n, float(x[:, 2].max()) + 2 * sizes[-1]  # rovers wait above this height while the grains fall
        s.InstructBoxDomainDimension((0.0, length), (-width / 2, width / 2), (0.0, self.park + 1.3 * tall))
        s.InstructBoxDomainBoundingBC("top_open", grain)
        which = rng.integers(0, len(kinds), n)
        batch = s.AddClumps([kinds[k][0] for k in which], x.tolist())
        batch.SetFamily(0)
        self.volumes = np.array([kinds[k][1] for k in which])
        self.grains = s.Track(batch)
        folder = tempfile.mkdtemp()
        self.bodies = []
        for k, (pieces, _) in enumerate(bodies):
            path = os.path.join(folder, f"part{k}.obj")
            sh.write_obj(path, pieces)
            b = s.AddWavefrontMeshObject(path, metal)
            b.SetMass(1.0)  # only turns the solver's accelerations into forces; the motion comes from mechanism.py
            b.SetMOI([1.0, 1.0, 1.0])
            b.SetFamily(2)
            self.bodies.append(b)
        s.SetFamilyPrescribedLinVel(2)
        s.SetFamilyPrescribedAngVel(2)
        self.tracks = [s.Track(b) for b in self.bodies]
        s.SetGravitationalAcceleration(gravity.tolist())
        self.gravity, self.depth, self.d = gravity, depth, c["d"]

    def _kind(self, d: float, material):
        s, rho = self.s, self.c["rho"]
        if not self.c["shape"]:
            vol = math.pi / 6 * d ** 3
            return s.LoadSphereType(vol * rho, d / 2, material), vol
        # three spheres of 0.7 d on a triangle, about as large as a sphere of diameter d; volume and inertia by sampling
        r, arm = 0.35 * d, 0.28 * d
        ctr = np.array([[arm * math.cos(a), arm * math.sin(a), 0.0] for a in (0, 2 * math.pi / 3, 4 * math.pi / 3)])
        p = np.random.default_rng(0).uniform(-0.65 * d, 0.65 * d, (400000, 3))
        p = p[(((p[:, None] - ctr) ** 2).sum(2) < r * r).any(1)]
        vol = len(p) / 400000 * (1.3 * d) ** 3
        moi = [vol * rho * float(np.mean(p[:, b] ** 2 + p[:, e] ** 2)) for b, e in ((1, 2), (0, 2), (0, 1))]
        return s.LoadClumpType(vol * rho, moi, [r] * 3, ctr.tolist(), material), vol

    def start(self, poses: list[tuple[np.ndarray, np.ndarray]], fastest: float) -> float:
        """Let the grains settle under the waiting rovers; returns the height of the surface."""
        for b, (p, r) in zip(self.bodies, poses):
            w, x, y, z = quaternion(r)
            b.SetInitPos(p.tolist())
            b.SetInitQuat([x, y, z, w])
        self.s.SetExpandSafetyAdder(fastest)
        self.s.Initialize()
        self.s.DoDynamicsThenSync(3.5 * math.sqrt(0.7 * self.depth / self.g))
        z = np.array(self.grains.Positions(), float)[:, 2]
        step = 1.5 * self.d
        solid = np.histogram(z, np.arange(0, z.max() + 2 * step, step), weights=self.volumes)[0] / (self.area * step)
        core = float(np.quantile(z, 0.97))
        inner = (z > 0.2 * core) & (z < 0.75 * core)
        frac = self.volumes[inner].sum() / (self.area * 0.55 * core)
        self.bulk = frac * self.c["rho"]
        k = int(np.nonzero(solid > 0.5 * frac)[0][-1])
        self.peak = float(np.quantile(z, 0.999)) + 0.5 * self.d
        return (k + min(1.0, solid[k] / frac) + (solid[k + 1] / frac if k + 1 < len(solid) else 0.0)) * step

    def set(self, k: int, pos, rot, vel, spin) -> None:
        t = self.tracks[k]
        w, x, y, z = quaternion(rot)
        t.SetPos(pos.tolist())
        t.SetOriQ([x, y, z, w])
        t.SetVel(vel.tolist())
        t.SetAngVel((rot.T @ spin).tolist())  # the solver wants the spin in the body's own axes

    def advance(self, dt: float) -> None:
        self.s.DoDynamics(dt)

    def wrench(self, k: int) -> tuple[np.ndarray, np.ndarray]:
        return np.array(self.tracks[k].ContactAcc(), float), np.array(self.tracks[k].ContactAngAccGlobal(), float)

    def points(self) -> np.ndarray:
        return np.array(self.grains.Positions(), np.float32)

    def about(self) -> dict:
        return {"grains": self.count, "grain_mm": round(1e3 * self.d, 2), "step_s": self.dt, "bulk_kgpm3": round(getattr(self, "bulk", 0.0)), "E": self.c["E"]}
