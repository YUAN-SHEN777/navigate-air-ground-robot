"""Receding-horizon outer loop for airborne approach to rolling touchdown.

World coordinates ENU, radians, seconds and metres. The host owns the
contact/gear/ground controller. See README.md for the model assumptions.
"""
from dataclasses import dataclass
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize


@dataclass(frozen=True)
class Model:
    mass: float = 0.6798608   # sum of 11 link inertials in the repository SDF
    arm: float = 0.0825       # lateral hinge-to-axis offset, m
    wheel_radius: float = 0.040
    wheel_axial_depth: float = 0.042  # 18 + 7 + 17 mm to lower cylinder end
    hinge_height: float = 0.021
    dt: float = 0.10
    steps: int = 12
    block: int = 2           # held inputs in the prediction; still solve every dt
    max_fold_deg: float = 50.0
    fold_rate_deg_s: float = 50.0  # nominal 50 deg / 1 s, tune in SITL
    acceleration_limit: tuple = (1.5, 1.5, 1.5)  # demo tuning, ENU, m/s^2
    normal_speed: float = 0.08    # approach-speed design target at contact, m/s
    contact_band: float = 0.002  # m, prediction tolerance near first contact
    approach_gain: float = 1.5    # 1/s
    thrust_limit_N: float | None = 20.00828  # total available across all rotors


@dataclass
class Command:
    acceleration_enu: np.ndarray
    fold_rate: float
    fold_target: float
    predicted_clearance: np.ndarray
    first_total_thrust_N: float


def wheel_depth(phi, m):
    """Level body: base_link height above floor at first tyre contact."""
    return ((m.arm+m.wheel_radius)*np.sin(phi)
            + m.wheel_axial_depth*np.cos(phi) - m.hinge_height)


def depth_slope(phi, m):
    return (m.arm+m.wheel_radius)*np.cos(phi) - m.wheel_axial_depth*np.sin(phi)


def as_array(value, shape, name):
    arr = np.asarray(value, dtype=float)
    if arr.shape != shape or not np.isfinite(arr).all():
        raise ValueError(f"{name} must be finite with shape {shape}")
    return arr


class ApproachMPC:
    """State [E,N,U,vE,vN,vU,fold]. Reference rows at dt,2dt,...,Ndt."""
    def __init__(self, model=Model()):
        self.m = model
        n, dt = model.steps, model.dt
        if (min(model.mass, model.arm, dt, n, model.block, model.normal_speed,
                model.approach_gain, model.max_fold_deg, model.fold_rate_deg_s,
                *model.acceleration_limit) <= 0 or model.max_fold_deg >= 90
                or model.contact_band < 0 or len(model.acceleration_limit) != 3 or n % model.block
                or (model.thrust_limit_N is not None and model.thrust_limit_N <= 0)):
            raise ValueError("invalid model limits or prediction grid")
        self.count = 4 * (n // model.block)
        # Affine rollout X = F x0 + G U with exact constant-acceleration integration.
        A = np.eye(7)
        A[:3, 3:6] = np.eye(3) * dt
        B = np.zeros((7, 4))
        B[:3, :3] = np.eye(3) * dt**2 / 2
        B[3:6, :3] = np.eye(3) * dt
        B[6, 3] = dt
        self.F = []
        self.G = []
        self.input_maps = []
        f = np.eye(7)
        g = np.zeros((7, self.count))
        for k in range(n):
            select = np.zeros((4, self.count))
            j = 4 * (k // model.block)
            select[:, j:j+4] = np.eye(4)
            f, g = A @ f, A @ g + B @ select
            self.F.append(f)
            self.G.append(g)
            self.input_maps.append(select)
        self.F, self.G, self.input_maps = map(np.stack, (self.F, self.G, self.input_maps))
        state_weights = np.tile([6, 6, 45, 12, 12, 15, 55], n)
        state_weights[-7:] *= 3
        gg = self.G.reshape(-1, self.count)
        self.weighted_map = gg.T * state_weights
        self.H = self.weighted_map @ gg
        size = self.count // 4
        self.D = np.eye(self.count) - np.kron(np.eye(size, k=-1), np.eye(4))
        self.smooth = np.tile([0.08, 0.08, 0.12, 0.35], size)
        self.H += (self.D.T * self.smooth) @ self.D
        self.H += np.diag(np.tile([0.04, 0.04, 0.07, 0.12], size))
        limits = np.tile([*model.acceleration_limit, np.deg2rad(model.fold_rate_deg_s)], size)
        self.bounds = Bounds(-limits, limits)
        self.reset()

    def reset(self):
        self.guess = np.zeros(self.count)
        self.previous = np.zeros(4)

    def step(self, state, wheel_gap, reference, wheel_depth_slope=None, touchdown_in=None):
        """Call only in air. wheel_gap = measured lowest tyre-to-ground gap."""
        x = as_array(state, (7,), "state")
        m = self.m
        ref = as_array(reference, (m.steps, 7), "reference")
        phi_max = np.deg2rad(m.max_fold_deg)
        if not np.isfinite(wheel_gap) or wheel_gap < 0 or not -1e-8 <= x[6] <= phi_max + 1e-8:
            raise ValueError("outside airborne operating domain")
        free = self.F @ x
        b = self.weighted_map @ (free - ref).ravel()
        b[:4] -= self.smooth[:4] * self.previous
        # Linearized change of lowest wheel height, re-anchored to measurement.
        jac = depth_slope(x[6], m) if wheel_depth_slope is None else float(wheel_depth_slope)
        if not np.isfinite(jac):
            raise ValueError("nonfinite wheel geometry")
        gap0 = wheel_gap + free[:, 2] - x[2] - jac * (free[:, 6] - x[6])
        gapmap = self.G[:, 2] - jac * self.G[:, 6]
        gap_rate_map = self.G[:, 5] - jac * self.input_maps[:, 3]
        matrix = np.vstack((self.G[:, 6], gapmap, gap_rate_map + m.approach_gain * gapmap))
        lower = np.r_[-free[:, 6], -gap0-m.contact_band, -m.normal_speed-free[:, 5]-m.approach_gain*gap0]
        upper = np.r_[phi_max-free[:, 6], np.full(2*m.steps, np.inf)]
        constraints = [LinearConstraint(matrix, lower, upper)]
        gravity = np.array([0., 0., 9.80665])
        if m.thrust_limit_N is not None:
            def thrust_margin(u):
                phi = free[:, 6] + self.G[:, 6] @ u
                acceleration = self.input_maps[:, :3] @ u + gravity
                return m.thrust_limit_N*np.cos(phi) - m.mass*np.linalg.norm(acceleration, axis=1)
            def thrust_jac(u):
                phi = free[:, 6] + self.G[:, 6] @ u
                accel = self.input_maps[:, :3] @ u + gravity
                direction = accel / np.maximum(np.linalg.norm(accel, axis=1)[:, None], 1e-9)
                return (-m.thrust_limit_N*np.sin(phi)[:, None]*self.G[:, 6]
                        - m.mass*np.einsum("ij,ijk->ik", direction, self.input_maps[:, :3]))
            constraints.append(dict(type="ineq", fun=thrust_margin, jac=thrust_jac))
        H = self.H
        if touchdown_in is not None:
            if not np.isfinite(touchdown_in):
                raise ValueError("invalid time to touchdown")
            if touchdown_in <= m.steps * m.dt:
                k = int(np.clip(round(touchdown_in / m.dt)-1, 0, m.steps-1))
                # Penalize wheel gap at the scheduled contact knot (soft timing target).
                H = H + 4000*np.outer(gapmap[k], gapmap[k])
                b = b + 4000*gap0[k]*gapmap[k]
        def objective(u):
            return 0.5 * u @ H @ u + b @ u
        answer = minimize(objective, self.guess, jac=lambda u: H @ u + b,
                          method="SLSQP", bounds=self.bounds, constraints=constraints,
                          options=dict(maxiter=80, ftol=1e-8))
        u = answer.x
        vals = matrix @ u
        if (not answer.success or not np.isfinite(u).all() or np.any(vals < lower-1e-6)
                or np.any(vals > upper+1e-6)
                or (m.thrust_limit_N is not None and np.min(thrust_margin(u)) < -1e-6)):
            raise RuntimeError(f"approach MPC infeasible or solver failed: {answer.message}")
        self.previous = u[:4].copy()
        self.guess = u.copy()
        phi_next = float(np.clip(x[6] + m.dt*u[3], 0, phi_max))
        thrust = m.mass * np.linalg.norm(gravity + u[:3]) / np.cos(phi_next)
        return Command(u[:3].copy(), float(u[3]), phi_next, gap0 + gapmap @ u, float(thrust))


def add_fold_reference(position, velocity, future_time, touchdown_time, start_angle=0.,
                       contact_angle=np.deg2rad(30.), rate=np.deg2rad(50.)):
    """Add a smooth fold reference to planner samples. Absolute times in seconds."""
    if rate <= 0:
        raise ValueError("positive fold rate required")
    t = np.asarray(future_time, dtype=float)
    # Quintic smoothstep's maximum slope is 1.875 times its average slope.
    duration = max(1.875*abs(contact_angle-start_angle)/rate, 1e-9)
    s = np.clip((t-touchdown_time+duration)/duration, 0., 1.)
    fold = start_angle + (contact_angle-start_angle)*s**3*(10-15*s+6*s**2)
    return np.column_stack((position, velocity, fold))
