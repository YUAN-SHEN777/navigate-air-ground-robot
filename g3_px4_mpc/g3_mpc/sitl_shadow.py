"""Compute MPC commands from an already running gz_airground simulation; read-only."""
import argparse
import time
from threading import Lock
import numpy as np
from controller import add_fold_reference
from repo_adapter import RepoApproach, POSE_TOPIC, JOINT_TOPIC, MODEL_NAME, read_arm_joints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", help="CSV columns t,e,n,u,ve,vn,vu (seconds / world ENU)")
    parser.add_argument("--touchdown", required=True, type=float, help="seconds on plan clock")
    parser.add_argument("--ground-z", type=float, default=0.)
    args = parser.parse_args()
    route = np.genfromtxt(args.plan, delimiter=",", names=True)
    cols = ["t","e","n","u","ve","vn","vu"]
    if (route.ndim != 1 or len(route)<2 or list(route.dtype.names) != cols
            or not np.isfinite(np.column_stack([route[k] for k in cols])).all()
            or not np.all(np.diff(route["t"])>0)):
        parser.error("expected finite, increasing samples with header "+",".join(cols))
    from gz.transport13 import Node
    from gz.msgs10.model_pb2 import Model as JointState
    from gz.msgs10.pose_v_pb2 import Pose_V
    ctl = RepoApproach()
    lock = Lock()
    telemetry = {}
    def joints(msg):
        try:
            arms = read_arm_joints(msg)
        except (ValueError, KeyError):
            return
        with lock:
            telemetry.update(arms=arms, arm_wall=time.monotonic())
    def poses(msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
        for pose in msg.pose:
            if pose.name != MODEL_NAME:
                continue
            p, q = pose.position, pose.orientation
            position = np.array([p.x, p.y, p.z])
            with lock:
                if "time" in telemetry:
                    delta = stamp-telemetry["time"]
                    if delta <= 0:
                        return
                    telemetry["velocity"] = (position-telemetry["position"])/delta
                telemetry.update(time=stamp, position=position, q=[q.x,q.y,q.z,q.w], pose_wall=time.monotonic())
            break
    node = Node()
    if not (node.subscribe(JointState, JOINT_TOPIC, joints) and node.subscribe(Pose_V, POSE_TOPIC, poses)):
        raise RuntimeError("Gazebo subscription failed")
    start_wait = time.monotonic()
    origin = last = None
    m = ctl.mpc.m
    while True:
        with lock:
            s = telemetry.copy()
        wall = time.monotonic()
        if wall-start_wait>5 and (wall-s.get("arm_wall",0)>2 or wall-s.get("pose_wall",0)>2):
            raise RuntimeError("stale Gazebo telemetry; check topics and simulation clock")
        if "velocity" not in s or "arms" not in s or (last is not None and s["time"]-last<m.dt-1e-6):
            time.sleep(.002)
            continue
        if origin is None:
            origin = s["time"]
        t = s["time"]-origin+route["t"][0]
        last = s["time"]
        future = t+m.dt*np.arange(1,m.steps+1)
        if future[-1]>route["t"][-1]+1e-9:
            print("END_OF_PLAN")
            break
        data = np.column_stack([np.interp(future,route["t"],route[k]) for k in cols[1:]])
        ref = add_fold_reference(data[:,:3],data[:,3:],future,args.touchdown)
        cmd = ctl.evaluate(s["position"],s["velocity"],s["q"],s["arms"],ref,args.ground_z,args.touchdown-t)
        if cmd is None:
            print("GEOMETRIC_CONTACT: transfer to support controller")
            break
        print(f"{t:.2f}s  accel_ENU={cmd.acceleration_enu.round(3)}  fold_deg={np.rad2deg(cmd.fold_target):.2f}",flush=True)


if __name__ == "__main__":
    main()
