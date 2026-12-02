"""Adapter for YUAN-SHEN777/-air-ground-robot @ 4a79e1b (Gazebo Harmonic / MAVLink)."""
import numpy as np
from scipy.spatial.transform import Rotation
from controller import ApproachMPC, as_array

JOINT_TOPIC = "/airground/joint_state"
POSE_TOPIC = "/world/airground/pose/info"
MODEL_NAME = "airground_0"


def read_arm_joints(msg):
    pos = {j.name: j.axis1.position for j in msg.joint}
    return as_array([pos["servo_0"], pos["servo_1"]], (2,), "fold angles")


def lowest_wheel_offset(angles, quaternion_xyzw):
    """Lowest of four SDF wheel cylinders, height relative to base_link, metres."""
    vertical = Rotation.from_quat(quaternion_xyzw).as_matrix()[2]
    heights = []
    for side, angle in zip((-1, 1), angles):
        sine, cosine = np.sin(angle), np.cos(angle)
        # Side s hinge axis is -s*X. Centre is 25 mm axially below hinge.
        y = side*(0.0275 + 0.0825*cosine - 0.025*sine)
        z = 0.021 - 0.0825*sine - 0.025*cosine
        axial = np.clip(vertical @ [0, side*sine, cosine], -1., 1.)
        support = 0.017*abs(axial) + 0.04*np.sqrt(max(0., 1-axial**2))
        for x in (0.043, -0.167):
            heights.append(vertical @ [x, y, z] - support)
    return min(heights)


class RepoApproach:
    def __init__(self):
        self.mpc = ApproachMPC()

    def reset(self):
        self.mpc.reset()

    def evaluate(self, position, velocity, quaternion_xyzw, angles, preview, ground_z=0.0, touchdown_in=None):
        """One airborne tick. None = predicted first geometric contact, never a shift grant."""
        p = as_array(position, (3,), "world position")
        v = as_array(velocity, (3,), "world velocity")
        angles = as_array(angles, (2,), "left and right wing angles")
        phi_max = np.deg2rad(self.mpc.m.max_fold_deg)
        if np.min(angles) < -0.002 or np.max(angles) > phi_max + 0.002:
            raise ValueError("fold outside this approach profile")
        q = as_array(quaternion_xyzw, (4,), "body quaternion")
        height = lowest_wheel_offset(angles, q)
        gap = p[2]+height-ground_z
        if gap <= 0:
            return None
        # One-sided derivative for synchronized downward fold, also valid at 0 degrees.
        epsilon = 1.e-5
        slope = (height-lowest_wheel_offset(angles+epsilon, q))/epsilon
        state = np.r_[p, v, np.clip(np.mean(angles), 0., phi_max)]
        return self.mpc.step(state, gap, preview, slope, touchdown_in)


def messages(command, velocity_enu, heading_enu, dt, boot_ms, sysid=1, compid=1):
    """Return two v2.common messages; caller owns the Offboard lifecycle and transport."""
    from pymavlink.dialects.v20 import common as mav
    vel = as_array(velocity_enu, (3,), "velocity")+dt*command.acceleration_enu
    east, north, up = vel
    ae, an, au = command.acceleration_enu
    yaw = (np.pi/2-heading_enu+np.pi)%(2*np.pi)-np.pi
    # Ignore position and yaw rate. Keep velocity, acceleration feedforward and yaw.
    sp = mav.MAVLink_set_position_target_local_ned_message(
        int(boot_ms) % (2**32), sysid, compid, mav.MAV_FRAME_LOCAL_NED, 7 | 2048,
        0., 0., 0., north, east, -up, an, ae, -au, yaw, 0.)
    # The pinned FunctionActuatorSet.hpp implements param7=1 for channel 9 only.
    fold = mav.MAVLink_command_long_message(
        sysid, compid, 187, 0, np.rad2deg(command.fold_target)/26.-1.,
        np.nan, np.nan, np.nan, np.nan, np.nan, 1.)
    return sp, fold


class PlannerLoop:
    """Call at 10 Hz during a single approach, from an existing SITL Offboard owner.

    send accepts a pymavlink message (e.g. link.mav.send). on_handoff must
    synchronously transfer setpoint ownership before returning.
    """
    def __init__(self, send, on_handoff):
        self.control = RepoApproach()
        self.send = send
        self.handoff = on_handoff
        self.running = False

    def start(self):
        self.control.reset()
        self.running = True

    def tick(self, position, velocity, q, angles, preview, yaw_enu, boot_ms,
             *, telemetry_fresh, owns_airborne_offboard, wheel_contact=False, ground_z=0.0, touchdown_in=None):
        if not self.running:
            return "INACTIVE"
        reason = None
        if not telemetry_fresh or not owns_airborne_offboard:
            reason = "LOST_INPUT_OR_AUTHORITY"
        elif wheel_contact:
            reason = "FIRST_CONTACT"
        else:
            try:
                command = self.control.evaluate(position, velocity, q, angles, preview, ground_z, touchdown_in)
                if command is None:
                    reason = "GEOMETRIC_CONTACT"
                else:
                    for packet in messages(command, velocity, yaw_enu, self.control.mpc.m.dt, boot_ms):
                        self.send(packet)
                    return "APPROACH"
            except (RuntimeError, ValueError, OSError) as exc:
                reason = "CONTROL_ERROR: " + str(exc)
        self.running = False
        self.handoff(reason)
        return reason
