"""Quantify the modelling gaps of the g3 approach MPC. Read-only analysis.

E1 geometric linearisation error over the prediction horizon
E2 plant fold-rate limited to the measured servo rate (16 deg/s)
E3 tilt-induced horizontal thrust that the MPC model does not contain
E4 thrust / acceleration authority margins along the nominal approach
E5 contact angle 30 deg vs the ground-driving angle 34 deg
"""
import numpy as np
from controller import Model, ApproachMPC, wheel_depth, depth_slope
from demo import reference
from repo_adapter import lowest_wheel_offset
from scipy.spatial.transform import Rotation

GRAV = np.array([0., 0., 9.80665])


def simulate(speed=0.5, heading_deg=0.0, plant_rate_deg=None, tilt=False,
             tilt_sign=1, substeps=20, max_steps=60):
    m = Model()
    ctl = ApproachMPC(m)
    axis = np.array([np.cos(np.deg2rad(heading_deg)), np.sin(np.deg2rad(heading_deg))])
    x = reference(np.array([0.]), speed, axis, m)[0].copy()
    x[3:5] *= 0.9                      # same initial speed deficit as demo.py
    trace = {"t": [], "phi": [], "lin_err": [], "thrust_margin": [], "tilt_accel": []}

    for k in range(max_steps):
        t = k * m.dt
        gap = x[2] - wheel_depth(x[6], m)
        ref_h = reference(t + m.dt * np.arange(1, m.steps + 1), speed, axis, m)
        cmd = ctl.step(x, max(0., gap), ref_h, touchdown_in=2.4 - t)

        # E1: error of holding depth_slope(phi_now) constant over the horizon
        jac = depth_slope(x[6], m)
        err = [(wheel_depth(r[6], m) - wheel_depth(x[6], m)) - jac * (r[6] - x[6])
               for r in ref_h]
        trace["lin_err"].append(float(np.max(np.abs(err))))
        trace["t"].append(t)
        trace["phi"].append(float(x[6]))

        # E4: margins
        thrust = m.mass * np.linalg.norm(cmd.acceleration_enu + GRAV) / np.cos(x[6])
        trace["thrust_margin"].append(float(m.thrust_limit_N * np.cos(x[6]) / thrust))
        trace["tilt_accel"].append(float(thrust * np.sin(x[6]) / m.mass))

        accel = cmd.acceleration_enu.copy()
        if tilt:                       # E3: unmodelled horizontal component
            accel = accel + tilt_sign * (thrust / m.mass) * np.sin(x[6]) * np.r_[axis, 0.]

        start = x.copy()
        phi_rate = cmd.fold_rate
        if plant_rate_deg is not None:  # E2: actuator cannot follow the plan
            lim = np.deg2rad(plant_rate_deg)
            phi_rate = float(np.clip(phi_rate, -lim, lim))
        dt = 0.0
        for j in range(1, substeps + 1):
            dt = m.dt * j / substeps
            x[:3] = start[:3] + dt * start[3:6] + 0.5 * dt ** 2 * accel
            x[3:6] = start[3:6] + dt * accel
            x[6] = start[6] + dt * phi_rate
            gap = x[2] - wheel_depth(x[6], m)
            if gap <= 0.0:
                break
        if gap <= 0.0:
            closing = depth_slope(x[6], m) * phi_rate - x[5]
            return dict(t=t + dt, along=float(x[3:5] @ axis), closing=float(closing),
                        fold=float(np.rad2deg(x[6])), gap=float(gap),
                        along_err=float(x[:2] @ axis - (t + dt) * speed),
                        lateral=float(x[:2] @ np.array([-axis[1], axis[0]])),
                        trace=trace)
    raise RuntimeError("no contact")


def e1():
    print("\n=== E1  geometric linearisation error (jac frozen over 1.2 s) ===")
    r = simulate()
    tr = r["trace"]
    print(f"max error over approach : {max(tr['lin_err'])*1000:.1f} mm")
    print(f"error at last 0.4 s     : {max(tr['lin_err'][-4:])*1000:.1f} mm   (contact band 2.0 mm)")
    print("  t[s]   fold[deg]   lin_err[mm]")
    for t, p, e in list(zip(tr["t"], tr["phi"], tr["lin_err"]))[-6:]:
        print(f"  {t:4.2f}   {np.rad2deg(p):8.2f}   {e*1000:9.1f}")


def e2():
    print("\n=== E2  plant fold-rate limited to 16 deg/s (measured servo) ===")
    base = simulate()
    slow = simulate(plant_rate_deg=16.0)
    for name, r in (("plan 50 deg/s", base), ("plant 16 deg/s", slow)):
        print(f"{name:16s} contact t={r['t']:.2f}s  along={r['along']:.3f}  "
              f"closing={r['closing']:+.3f}  fold={r['fold']:.2f}  gap={r['gap']*1000:+.1f} mm")
    print(f"delta: time {slow['t']-base['t']:+.2f} s, speed {slow['along']-base['along']:+.3f} m/s, "
          f"fold {slow['fold']-base['fold']:+.1f} deg")


def e3():
    print("\n=== E3  unmodelled T*sin(phi) horizontal force ===")
    base = simulate()
    for sign, name in ((+1, "thrust tilts forward"), (-1, "thrust tilts backward")):
        r = simulate(tilt=True, tilt_sign=sign)
        print(f"{name:22s} contact t={r['t']:.2f}s  along={r['along']:.3f} "
              f"({r['along']-base['along']:+.3f})  along_err={r['along_err']:+.3f} m  "
              f"lateral={r['lateral']:+.3f} m  fold={r['fold']:.2f}")
    tr = base["trace"]
    print(f"peak tilt acceleration : {max(tr['tilt_accel']):.2f} m/s^2   "
          f"(MPC accel limit 1.5)")


def e4():
    print("\n=== E4  authority margins ===")
    r = simulate()
    tr = r["trace"]
    print(f"min thrust margin  Tmax*cos(phi) / T_required = {min(tr['thrust_margin']):.2f}")
    print(f"max tilt accel T*sin(phi)/m = {max(tr['tilt_accel']):.2f} m/s^2")
    print(f"ratio to accel bound 1.5    = {max(tr['tilt_accel'])/1.5:.1f}x")


def reference_no_fold_height(t, speed, axis, m):
    """Planner that ignores the body rise caused by folding (height as at phi=0)."""
    touchdown, a = 2.4, np.deg2rad(30.)
    tau = touchdown - t
    gap = 0.055 * tau + 0.035 * np.maximum(tau, 0) ** 2
    gap_rate = -0.055 - 0.070 * np.maximum(tau, 0)
    pv = reference(t, speed, axis, m).copy()
    pv[:, 2] = gap + wheel_depth(0., m)      # fold contribution dropped
    pv[:, 5] = gap_rate                       # and its rate
    return pv


def e6():
    print("\n=== E6  planner that ignores the 79 mm fold-induced body rise ===")
    m = Model()
    axis = np.array([1., 0.])

    class FoldBlind(ApproachMPC):
        pass

    def run(fold_blind):
        ctl = ApproachMPC(m)
        x = reference(np.array([0.]), 0.5, axis, m)[0].copy()
        x[3:5] *= 0.9
        ref_fn = reference_no_fold_height if fold_blind else reference
        for k in range(60):
            t = k * m.dt
            gap = x[2] - wheel_depth(x[6], m)
            cmd = ctl.step(x, max(0., gap), ref_fn(t + m.dt * np.arange(1, m.steps + 1), 0.5, axis, m),
                           touchdown_in=2.4 - t)
            start, dt = x.copy(), 0.
            for j in range(1, 21):
                dt = m.dt * j / 20
                x[:3] = start[:3] + dt * start[3:6] + 0.5 * dt ** 2 * cmd.acceleration_enu
                x[3:6] = start[3:6] + dt * cmd.acceleration_enu
                x[6] = start[6] + dt * cmd.fold_rate
                gap = x[2] - wheel_depth(x[6], m)
                if gap <= 0.:
                    break
            if gap <= 0.:
                return t + dt, np.rad2deg(x[6])
        raise RuntimeError("no contact")

    tc, fc = run(False)
    tb, fb = run(True)
    print(f"planner with fold height   : contact t={tc:.2f}s  fold={fc:.2f} deg")
    print(f"planner without fold height: contact t={tb:.2f}s  fold={fb:.2f} deg")
    print(f"delta: {tb-tc:+.2f} s, {fb-fc:+.2f} deg fold at contact")


def e7():
    print("\n=== E7  is the 0.16 s contact-time error a tuning or a structural limit? ===")
    import types
    src = open("controller.py").read()
    m = Model()
    axis = np.array([1., 0.])
    for weight in (4000., 4e4, 4e5, 4e6):
        mod = types.ModuleType("ctl_w")
        exec(compile(src.replace("4000*", f"{weight}*"), "controller.py", "exec"), mod.__dict__)
        ctl = mod.ApproachMPC(m)
        x = reference(np.array([0.]), 0.5, axis, m)[0].copy()
        x[3:5] *= 0.9
        hit = None
        try:
            for k in range(60):
                t = k * m.dt
                gap = x[2] - wheel_depth(x[6], m)
                cmd = ctl.step(x, max(0., gap),
                               reference(t + m.dt * np.arange(1, m.steps + 1), 0.5, axis, m),
                               touchdown_in=2.4 - t)
                start, dt = x.copy(), 0.
                for j in range(1, 21):
                    dt = m.dt * j / 20
                    x[:3] = start[:3] + dt * start[3:6] + 0.5 * dt ** 2 * cmd.acceleration_enu
                    x[3:6] = start[3:6] + dt * cmd.acceleration_enu
                    x[6] = start[6] + dt * cmd.fold_rate
                    gap = x[2] - wheel_depth(x[6], m)
                    if gap <= 0.:
                        break
                if gap <= 0.:
                    hit = t + dt
                    break
        except RuntimeError as exc:
            print(f"timing weight {weight:9.0e}: solver failed ({exc})")
            continue
        print(f"timing weight {weight:9.0e}: contact {hit:.2f} s  "
              f"(planned 2.40, error {hit-2.4:+.2f} s)")


def e5():
    print("\n=== E5  contact angle 30 deg vs ground angle 34 deg ===")
    m = Model()
    print("  phi[deg]  body height at wheel contact [mm]")
    for d in (0, 10, 20, 30, 34, 40, 50):
        print(f"  {d:8d}  {wheel_depth(np.deg2rad(d), m)*1000:10.1f}")
    print(f"  fold needed after contact 30->34 deg: height change "
          f"{(wheel_depth(np.deg2rad(34), m)-wheel_depth(np.deg2rad(30), m))*1000:+.1f} mm")

    print("\n  if PX4 pitches the body by -phi to keep thrust vertical,")
    print("  the wheel-contact height is no longer wheel_depth(phi):")
    print("  phi[deg]  level-body[mm]  pitched-body[mm]   error[mm]")
    for d in (0, 10, 20, 30, 34):
        phi = np.deg2rad(d)
        q = Rotation.from_euler("y", -phi).as_quat()
        pitched = -lowest_wheel_offset([phi, phi], q)
        level = wheel_depth(phi, m)
        print(f"  {d:8d}  {level*1000:12.1f}  {pitched*1000:14.1f}   "
              f"{(pitched-level)*1000:+8.1f}")


if __name__ == "__main__":
    e1()
    e2()
    e3()
    e4()
    e5()
    e6()
    e7()
