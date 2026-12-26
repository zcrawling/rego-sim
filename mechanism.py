"""Motion of any rover: a free base with a tree of wheels and arms. The soil only enters as a force and a torque on each part."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

DOFS = ("x", "y", "z", "roll", "pitch", "yaw")


@dataclass
class Part:
    """One rigid body. `at` and `axis` place its joint in the parent's frame; its own frame starts at the joint."""
    name: str
    mass: float
    inertia: np.ndarray  # 3 x 3 about the mass centre, own axes
    com: np.ndarray = field(default_factory=lambda: np.zeros(3))
    parent: int = -1
    joint: str = "base"  # base | motor | spring | free
    at: np.ndarray = field(default_factory=lambda: np.zeros(3))
    axis: np.ndarray = field(default_factory=lambda: np.array([0.0, 1.0, 0.0]))
    stiffness: float = 0.0  # spring joint [N m/rad]
    damping: float = 0.0  # [N m s/rad]
    rest_angle: float = 0.0
    torque_max: float = math.inf  # motor joint [N m]


def cross_matrix(a: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def turn(axis: np.ndarray, angle: float) -> np.ndarray:
    k = cross_matrix(axis)
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def quaternion(rot: np.ndarray) -> np.ndarray:
    """(w, x, y, z)"""
    w = 0.5 * math.sqrt(max(0.0, 1.0 + rot[0, 0] + rot[1, 1] + rot[2, 2]))
    if w > 0.1:
        return np.array([w, (rot[2, 1] - rot[1, 2]) / (4 * w), (rot[0, 2] - rot[2, 0]) / (4 * w), (rot[1, 0] - rot[0, 1]) / (4 * w)])
    i = int(np.argmax(np.diag(rot)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(max(1e-12, 1.0 + rot[i, i] - rot[j, j] - rot[k, k]))
    q = np.zeros(4)
    q[0], q[1 + i], q[1 + j], q[1 + k] = (rot[k, j] - rot[j, k]) / s, 0.25 * s, (rot[j, i] + rot[i, j]) / s, (rot[k, i] + rot[i, k]) / s
    return q


class Mechanism:
    """Equations of motion in the base's six coordinates and the joint angles, solved directly (small trees only)."""

    def __init__(self, parts: list[Part], hold: dict[str, float] | None = None):
        assert parts[0].joint == "base" and all(0 <= p.parent < i for i, p in enumerate(parts) if i), "list every part after its parent"
        self.parts, self.n = parts, 6 + len(parts) - 1
        self.held = {DOFS.index(k): float(v) for k, v in (hold or {}).items()}  # coordinates that keep a given speed
        self.pos, self.rot = np.zeros(3), np.eye(3)
        self.angle = np.array([p.rest_angle if p.joint == "spring" else 0.0 for p in parts[1:]])
        self.speed = np.zeros(self.n)  # base velocity, base spin (world axes), joint speeds
        self.command = np.zeros(len(parts) - 1)  # motor speeds [rad/s]
        self.motor_torque = np.zeros(len(parts) - 1)
        self.total_mass = sum(p.mass for p in parts)
        self.place()

    def place(self) -> None:
        self.r, self.p, self.ax = [self.rot], [self.pos], [np.zeros(3)]
        for i, b in enumerate(self.parts[1:], 1):
            r = self.r[b.parent]
            self.p.append(self.p[b.parent] + r @ b.at)
            self.ax.append(r @ b.axis)
            self.r.append(r @ turn(b.axis, self.angle[i - 1]))

    def velocities(self) -> list[tuple[np.ndarray, np.ndarray]]:
        """(velocity of the part's origin, spin), world axes."""
        out = [(self.speed[:3], self.speed[3:6])]
        for i, b in enumerate(self.parts[1:], 1):
            v, w = out[b.parent]
            out.append((v + np.cross(w, self.p[i] - self.p[b.parent]), w + self.ax[i] * self.speed[5 + i]))
        return out

    def step(self, dt: float, wrenches: list[tuple[np.ndarray, np.ndarray]], gravity: np.ndarray, extra_damping: float = 0.0) -> None:
        """Advance by dt under (force, torque about the part's origin) on every part. extra_damping [1/s] calms the landing."""
        n, parts = self.n, self.parts
        m, rhs = np.zeros((n, n)), np.zeros(n)
        spin, spin_acc, acc = [self.speed[3:6]], [np.zeros(3)], [np.zeros(3)]
        chain: list[list[int]] = [[]]
        for i, b in enumerate(parts):
            if i:
                j, d = b.parent, self.p[i] - self.p[b.parent]
                rate = self.ax[i] * self.speed[5 + i]
                acc.append(acc[j] + np.cross(spin_acc[j], d) + np.cross(spin[j], np.cross(spin[j], d)))
                spin_acc.append(spin_acc[j] + np.cross(spin[j], rate))
                spin.append(spin[j] + rate)
                chain.append(chain[j] + [i])
            c = self.r[i] @ b.com
            centre = self.p[i] + c
            jv, jw = np.zeros((3, n)), np.zeros((3, n))
            jv[:, :3], jv[:, 3:6], jw[:, 3:6] = np.eye(3), -cross_matrix(centre - self.pos), np.eye(3)
            for k in chain[i]:
                jv[:, 5 + k], jw[:, 5 + k] = np.cross(self.ax[k], centre - self.p[k]), self.ax[k]
            inertia = self.r[i] @ b.inertia @ self.r[i].T
            m += b.mass * jv.T @ jv + jw.T @ inertia @ jw
            drift = acc[i] + np.cross(spin_acc[i], c) + np.cross(spin[i], np.cross(spin[i], c))
            force, torque = wrenches[i]
            rhs += jv.T @ (force + b.mass * (gravity - drift))
            rhs += jw.T @ (torque - np.cross(c, force) - inertia @ spin_acc[i] - np.cross(spin[i], inertia @ spin[i]))
        if extra_damping:
            rhs[:6] -= extra_damping * (m @ np.concatenate([self.speed[:6], np.zeros(n - 6)]))[:6]
            m[:6, :6] *= 1.0 + dt * extra_damping
        gain = np.zeros(n)
        for i, b in enumerate(parts[1:], 1):
            k = 5 + i
            if b.joint == "spring":  # implicit in angle and speed, so stiff springs stay stable
                rhs[k] += -b.stiffness * (self.angle[i - 1] + dt * self.speed[k] - b.rest_angle) - b.damping * self.speed[k]
                m[k, k] += dt * b.damping + dt * dt * b.stiffness
            elif b.joint == "motor":
                gain[k] = 100.0 * m[k, k] / dt
            else:
                rhs[k] -= b.damping * self.speed[k]
                m[k, k] += dt * b.damping
        limit = np.zeros(n)
        for _ in range(len(parts) + 1):
            a = self._solve(m + np.diag(dt * gain), rhs + gain * (np.concatenate([np.zeros(6), self.command]) - self.speed) + limit, dt)
            again = False
            for i, b in enumerate(parts[1:], 1):
                k = 5 + i
                if b.joint == "motor":
                    self.motor_torque[i - 1] = gain[k] * (self.command[i - 1] - self.speed[k] - dt * a[k]) + limit[k]
                    if gain[k] and abs(self.motor_torque[i - 1]) > b.torque_max:  # stalls: constant torque instead of constant speed
                        limit[k], gain[k], again = math.copysign(b.torque_max, self.motor_torque[i - 1]), 0.0, True
            if not again:
                break
        self.speed = self.speed + dt * a
        for k, v in self.held.items():
            self.speed[k] = v
        self.pos = self.pos + dt * self.speed[:3]
        w = self.speed[3:6]
        size = float(np.linalg.norm(w))
        if size > 1e-12:
            self.rot = turn(w / size, dt * size) @ self.rot
            u, _, v = np.linalg.svd(self.rot)
            self.rot = u @ v
        self.angle = self.angle + dt * self.speed[6:]
        self.place()

    def _solve(self, m: np.ndarray, rhs: np.ndarray, dt: float) -> np.ndarray:
        a = np.zeros(self.n)
        for k, v in self.held.items():
            a[k] = (v - self.speed[k]) / dt
        free = [k for k in range(self.n) if k not in self.held]
        a[free] = np.linalg.solve(m[np.ix_(free, free)], rhs[free] - m[np.ix_(free, list(self.held))] @ a[list(self.held)])
        return a

    def energy(self, gravity: np.ndarray) -> float:
        e = 0.0
        for i, (b, (v, w)) in enumerate(zip(self.parts, self.velocities())):
            c = self.r[i] @ b.com
            vc = v + np.cross(w, c)
            wl = self.r[i].T @ w
            e += 0.5 * b.mass * vc @ vc + 0.5 * wl @ b.inertia @ wl - b.mass * gravity @ (self.p[i] + c)
            if b.joint == "spring":
                e += 0.5 * b.stiffness * (self.angle[i - 1] - b.rest_angle) ** 2
        return float(e)
