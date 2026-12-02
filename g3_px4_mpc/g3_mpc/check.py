"""Local numerical and project-adapter regression checks; no flight stack needed."""
import numpy as np
from controller import Model, ApproachMPC, wheel_depth
from demo import run, reference
from repo_adapter import lowest_wheel_offset, RepoApproach, PlannerLoop, messages


def main():
    m = Model()
    q = [0,0,0,1]
    for degrees in (0,5,30,50):
        a = np.deg2rad(degrees)
        assert np.isclose(wheel_depth(a,m),-lowest_wheel_offset([a,a],q))
    for speed, heading in [(0.35,30),(0.5,0),(0.65,90)]:
        e = run(speed, heading)
        assert abs(e[2]-speed)<0.02 and 0<=e[3]<m.normal_speed and 29<e[4]<31
    preview = reference(m.dt*np.arange(1,m.steps+1),.5,np.array([1.,0]),m)
    state = reference(np.array([0.]),.5,np.array([1.,0]),m)[0]
    def act(ctl):
        return ctl.evaluate(state[:3],state[3:6],q,[0.,0.],preview)
    assert act(RepoApproach()).first_total_thrust_N < m.thrust_limit_N
    try:
        ApproachMPC(Model(thrust_limit_N=1.)).step(state,.3,preview)
    except RuntimeError:
        pass
    else:
        raise AssertionError("infeasible thrust cap accepted")
    events = []
    packets = []
    loop = PlannerLoop(packets.append,events.append)
    loop.start()
    common = (state[:3],state[3:6],q,[0.,0.],preview,0.,1000)
    assert loop.tick(*common,telemetry_fresh=True,owns_airborne_offboard=True,wheel_contact=True) == "FIRST_CONTACT"
    assert events == ["FIRST_CONTACT"] and not packets
    try:
        from pymavlink.dialects.v20 import common as mav
    except ImportError:
        print("MAVLink encoding check skipped (optional dependency)")
        return
    loop.start()
    assert loop.tick(*common,telemetry_fresh=True,owns_airborne_offboard=True) == "APPROACH"
    codec=mav.MAVLink(None)
    sp, fold = [codec.parse_char(msg.pack(codec)) for msg in packets]
    assert sp.type_mask==2055 and sp.coordinate_frame==1 and np.isclose(sp.yaw,np.pi/2)
    assert np.isclose(sp.vy,state[3]+m.dt*sp.afy)
    assert fold.command==187 and fold.param7==1 and np.isnan(fold.param2)
    print("geometry, infeasibility, handoff, MAVLink encode/decode: OK")


if __name__=="__main__":
    main()
