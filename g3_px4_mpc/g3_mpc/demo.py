"""Offline moving touchdown with a kinematic plant. Run: python demo.py"""
import argparse
import csv
import numpy as np
from controller import ApproachMPC, Model, add_fold_reference, wheel_depth, depth_slope


def reference(t, speed, axis, m):
    touchdown = 2.4
    a = np.deg2rad(30.)
    # Demonstration trajectory for the body reference point above a flat surface.
    # Continue gently through the nominal surface to capture contact in closed loop.
    tau = touchdown-t
    gap = 0.055*tau + 0.035*np.maximum(tau, 0)**2
    gap_rate = -0.055-0.070*np.maximum(tau, 0)
    pv = add_fold_reference(np.zeros((len(t), 3)), np.zeros((len(t), 3)),
                            t, touchdown, contact_angle=a, rate=np.deg2rad(m.fold_rate_deg_s))
    phi = pv[:, 6]
    duration = 1.875*a/np.deg2rad(m.fold_rate_deg_s)
    s = np.clip(1-tau/duration, 0, 1)
    phi_rate = a/duration * 30*s**2*(1-s)**2
    pv[:, :2] = t[:, None]*speed*axis
    pv[:, 2] = gap + wheel_depth(phi, m)
    pv[:, 3:5] = speed*axis
    pv[:, 5] = gap_rate+depth_slope(phi, m)*phi_rate
    return pv


def run(speed, heading_deg, csv_path=None):
    m = Model()
    ctl = ApproachMPC(m)
    heading = np.deg2rad(heading_deg)
    axis = np.array([np.cos(heading), np.sin(heading)])
    x = reference(np.array([0.]), speed, axis, m)[0]
    x[3:5] *= 0.9
    rows = []
    for k in range(60):
        t = k*m.dt
        gap = x[2] - wheel_depth(x[6], m)
        cmd = ctl.step(x, max(0., gap), reference(t+m.dt*np.arange(1,m.steps+1), speed, axis, m), touchdown_in=2.4-t)
        accel = cmd.acceleration_enu
        # Use the continuous kinematic plant and check contact inside this interval.
        start = x.copy()
        for j in range(1, 21):
            dt = m.dt*j/20
            x[:3] = start[:3] + dt*start[3:6] + 0.5*dt**2*accel
            x[3:6] = start[3:6]+dt*accel
            x[6] = start[6]+dt*cmd.fold_rate
            gap = x[2]-wheel_depth(x[6], m)
            if gap <= 0.0:
                break
        closing = depth_slope(x[6], m)*cmd.fold_rate-x[5]
        rows.append([t+dt, gap, float(x[3:5]@axis), closing, np.rad2deg(x[6]), cmd.first_total_thrust_N])
        if gap <= 0.0:
            break
    else:
        raise RuntimeError("reference ground contact was never reached")
    if csv_path:
        with open(csv_path, "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["time_s","wheel_gap_m","along_speed_m_s","closing_speed_m_s",
                             "fold_deg","estimated_thrust_N"])
            writer.writerows(rows)
    event = rows[-1]
    print(f"contact t={event[0]:.2f}s, along={event[2]:.3f} m/s (ref {speed:.3f}), "
          f"closing={event[3]:.3f} m/s, fold={event[4]:.2f} deg")
    return event


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--speed", type=float, default=0.5)
    parser.add_argument("--heading", type=float, default=0.0, help="ENU degrees from East")
    parser.add_argument("--csv")
    args = parser.parse_args()
    run(args.speed, args.heading, args.csv)
