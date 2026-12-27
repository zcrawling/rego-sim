"""Soil as a continuum carried by moving points (SPH): Chrono's CRM. Same interface as dem.py. The surface (top layer of points) is at height 0."""
from __future__ import annotations

import math

import numpy as np

from . import shapes as sh
from .mechanism import quaternion


def layers(depth: float, h: float) -> int:
    """Spacings between the bottom and the top layer of soil points that Chrono lays in a box `depth` deep: it rounds to whole spacings (ChFsiProblemCartesian::Construct)."""
    return max(1, math.floor(depth / h + 0.5))


class Bed:
    kind = "crm"
    park = 0.0

    def __init__(self, soil: dict, gravity: np.ndarray, length: float, width: float, depth: float, spacing: float, pressure: float, seed: int,
                 bodies: list[tuple[list[sh.Piece], np.ndarray | None]], tall: float):
        import pychrono as ch
        import pychrono.fsi as fsi
        # Numerical settings; a scene can change them like soil values (soil: {like: medium, crm: {surface: 2.2}}) to see how much a result depends on them.
        # viscosity: artificial viscosity. dt_share: time step as a share of spacing / sound speed. search: steps between neighbour searches.
        # surface: free_surface_threshold; points with less neighbourhood than this count as surface and carry no stress.
        c = {"viscosity": 0.2, "dt_share": 0.4, "search": 2, "surface": 2.4, **soil}
        self.ch, self.c, h = ch, c, spacing
        # The bed is as deep as its layers of points: the bottom moves by less than half a spacing so that the top layer lies at height 0, from where sinkage
        # is counted. With the depth as given, a bed of 54 mm at 2.5 mm had its top layer at +1 mm, and every sinkage came out 1 mm too small.
        depth = layers(depth, h) * h
        self.system = ch.ChSystemSMC()
        p = self.problem = fsi.ChFsiProblemCartesian(h, self.system)
        self.dt = c["dt_share"] * h / math.sqrt(c["E"] / c["rho"])
        p.SetVerbose(False)
        g = ch.ChVector3d(*map(float, gravity))
        p.SetGravitationalAcceleration(g)
        self.system.SetGravitationalAcceleration(g)
        p.SetStepSizeCFD(self.dt)
        p.SetStepsizeMBD(self.dt)
        s = fsi.SoilProperties()
        s.density, s.Young_modulus, s.Poisson_ratio = c["rho"], c["E"], c["nu"]
        s.mu_fric_s = s.mu_fric_2 = c["mu"]
        s.mu_I0, s.average_diam, s.cohesion_coeff = 0.03, h, c["coh"]
        p.SetCrmSPH(s)
        q = fsi.SPHParameters()  # as in Chrono's own CRM examples
        q.initial_spacing, q.d0_multiplier = h, 1.2
        q.integration_scheme = fsi.IntegrationScheme_RK2
        q.viscosity_method, q.artificial_viscosity = fsi.ViscosityMethod_ARTIFICIAL_BILATERAL, c["viscosity"]
        q.boundary_method = fsi.BoundaryMethod_ADAMI
        q.free_surface_threshold = c["surface"]
        q.use_delta_sph = False
        q.num_proximity_search_steps = int(c["search"])
        p.SetSPHParameters(q)
        self.bodies, reach = [], np.zeros(3)
        for pieces, skin in bodies:
            b = ch.ChBody()
            b.SetMass(1e6)  # moved by mechanism.py; so heavy that nothing changes its motion within a step
            b.SetInertiaXX(ch.ChVector3d(1e6, 1e6, 1e6))
            b.EnableCollision(False)
            self.system.AddBody(b)
            self.bodies.append((b, skin if skin is not None else sh.skin_points(pieces, h)))
            v = np.concatenate([a for a, _ in pieces])
            reach = np.maximum(reach, np.ptp(v, axis=0))
        self.size, self.h, self.fsi, self.reach = (length, width, depth), h, fsi, reach
        self.tall = tall

    def start(self, poses: list[tuple[np.ndarray, np.ndarray]], fastest: float) -> float:
        ch, p, (length, width, depth), h = self.ch, self.problem, self.size, self.h
        for k, ((b, skin), (x, r)) in enumerate(zip(self.bodies, poses)):
            self.set(k, x, r, np.zeros(3), np.zeros(3))
            p.AddRigidBody(b, ch.vector_ChVector3d([ch.ChVector3d(*map(float, q)) for q in skin]), ch.ChFramed(), False)
        self.initial = self.fsi.DepthPressurePropertiesCallback(depth)
        p.RegisterParticlePropertiesCallback(self.initial)
        p.Construct(ch.ChVector3d(length, width, depth), ch.ChVector3d(length / 2, 0, -depth), self.fsi.BoxSide_ALL & ~self.fsi.BoxSide_Z_POS)
        pad = 6 * h
        p.SetComputationalDomain(ch.ChAABB(ch.ChVector3d(-pad, -width / 2 - pad, -depth - pad), ch.ChVector3d(length + pad, width / 2 + pad, 1.6 * self.tall + 0.1)))
        around = 2.2 * max(self.reach[0], self.reach[2])  # only soil this close to a part is computed
        p.SetActiveDomain(ch.ChVector3d(around, self.reach[1] + 0.6 * around, 1.2 * self.reach[2] + 2 * depth))
        p.Initialize()
        self.system.SetGravitationalAcceleration(ch.ChVector3d(0, 0, 0))
        self.sums = np.zeros((len(self.bodies), 2, 3))
        try:  # where the top layer really lies: 0 by the depth chosen above, unless Chrono lays its points differently one day
            top = float(self.points()[:, 2].max())
        except Exception:
            top = 0.0
        self.top = top if abs(top) < h else 0.0
        return self.top

    peak = 0.0

    def set(self, k: int, pos, rot, vel, spin) -> None:
        ch, b = self.ch, self.bodies[k][0]
        b.SetPos(ch.ChVector3d(*map(float, pos)))
        b.SetRot(ch.ChQuaterniond(*map(float, quaternion(rot))))
        b.SetLinVel(ch.ChVector3d(*map(float, vel)))
        b.SetAngVelParent(ch.ChVector3d(*map(float, spin)))

    def advance(self, dt: float) -> None:
        n = max(1, math.ceil(dt / self.dt - 1e-9))
        self.sums[:] = 0
        for _ in range(n):
            self.problem.DoStepDynamics(dt / n)
            for k, (b, _) in enumerate(self.bodies):
                f, t = self.problem.GetFsiBodyForce(b), self.problem.GetFsiBodyTorque(b)
                self.sums[k] += np.array([[f.x, f.y, f.z], [t.x, t.y, t.z]]) / n

    def wrench(self, k: int) -> tuple[np.ndarray, np.ndarray]:
        return self.sums[k, 0].copy(), self.sums[k, 1].copy()

    def points(self) -> np.ndarray:
        n = self.problem.GetNumSPHParticles()
        return np.asarray(self.problem.GetFluidSystemSPH().GetParticlePositionsNumpy(), np.float32)[:n, :3]

    def about(self) -> dict:
        return {"points": self.problem.GetNumSPHParticles(), "spacing_mm": round(1e3 * self.h, 2), "step_s": self.dt, "depth_mm": round(1e3 * self.size[2], 3),
                "surface_mm": round(1e3 * getattr(self, "top", 0.0), 3)}  # height of the top layer of points; sinkage is counted from it
