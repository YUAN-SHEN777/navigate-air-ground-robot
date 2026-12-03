#!/usr/bin/env python3
"""
trajectory.py —— SRP `HybridTrajectory` 的解析与求值（阶段 2 桥接的地基）

数据从哪来
----------
`ros2 topic echo --once /navigation/minco_trajectory > traj.yaml` 存下来的 YAML。
消息定义（`air_ground_navigation/interfaces/msg/`）：

    HybridTrajectory { header, plan_id, selection_reason, goal_yaw, land_at_goal,
                       MincoPiece[] pieces }
    MincoPiece      { mode(GROUND=0/AIR=1), dimensions(2|3), duration,
                      fixed_z, coefficients[] }

多项式怎么读
------------
`coefficients` 是**轴优先、升幂**：每轴 6 个系数 c0…c5，对应

    p(t) = c0 + c1·t + c2·t² + c3·t³ + c4·t⁴ + c5·t⁵
    v(t) =      c1 + 2c2·t + 3c3·t² + 4c4·t³ + 5c5·t⁴

`dimensions == 2` 表示地面段（只有 x/y），z 用 `fixed_z` 补上；
`dimensions == 3` 是空中段，z 也在多项式里。

⚠️ 时间轴是**段内相对时间**（每段从 0 开始），全轨迹时间要按累计时长换算。

坐标系
------
规划输出是 **ENU**（x=东, y=北, z=上），PX4 要 **NED**（x=北, y=东, z=下）：

    n =  y_enu      e =  x_enu      d = −z_enu

符号只在这里换一次，控制侧一律用 NED（与 P3 任务一致）。

用法
----
    from trajectory import Trajectory
    traj = Trajectory.from_yaml("/tmp/traj.yaml")
    print(traj.summary())
    p_enu = traj.position(1.5)          # 全轨迹时间 1.5 s
    v_enu = traj.velocity(1.5)
    p_ned = Trajectory.enu_to_ned(p_enu)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import yaml

GROUND = 0
AIR = 1
MODE_NAME = {GROUND: "地面", AIR: "空中"}


@dataclass
class Piece:
    """一段五次多项式轨迹"""

    mode: int
    dimensions: int            # 2 = 地面(固定 z) / 3 = 空中
    duration: float
    fixed_z: float
    coeffs: list

    def _axis(self, i: int):
        return self.coeffs[i * 6:(i + 1) * 6]

    def _check(self):
        need = self.dimensions * 6
        if len(self.coeffs) < need:
            raise ValueError(
                f"coefficients 长度 {len(self.coeffs)} < dimensions×6={need}"
                f"（mode={self.mode}, dimensions={self.dimensions}）")

    def position(self, t: float) -> np.ndarray:
        """段内时间 t 的位置（ENU，长度 3）"""
        self._check()
        t = min(max(t, 0.0), self.duration)
        out = [sum(c * t ** k for k, c in enumerate(self._axis(i)))
               for i in range(self.dimensions)]
        if self.dimensions == 2:
            out.append(self.fixed_z)          # 地面段：z 恒定
        return np.array(out, dtype=float)

    def velocity(self, t: float) -> np.ndarray:
        """段内时间 t 的速度（ENU，长度 3）"""
        self._check()
        t = min(max(t, 0.0), self.duration)
        out = [sum(k * c * t ** (k - 1) for k, c in enumerate(self._axis(i))
                   if k >= 1)
               for i in range(self.dimensions)]
        if self.dimensions == 2:
            out.append(0.0)
        return np.array(out, dtype=float)

    def acceleration(self, t: float) -> np.ndarray:
        self._check()
        t = min(max(t, 0.0), self.duration)
        out = [sum(k * (k - 1) * c * t ** (k - 2)
                   for k, c in enumerate(self._axis(i)) if k >= 2)
               for i in range(self.dimensions)]
        if self.dimensions == 2:
            out.append(0.0)
        return np.array(out, dtype=float)


@dataclass
class Trajectory:
    plan_id: int = 0
    frame_id: str = "odom"
    goal_yaw: float = 0.0
    land_at_goal: bool = False
    selection_reason: str = ""
    stamp_sec: float = 0.0
    pieces: list = field(default_factory=list)

    # ---------------- 解析 ----------------
    @classmethod
    def from_yaml(cls, path: str) -> "Trajectory":
        with open(path, "r", encoding="utf-8") as f:
            docs = [d for d in yaml.safe_load_all(f) if d]
        if not docs:
            raise ValueError(f"{path} 里没有 YAML 文档")
        return cls.from_dict(docs[0])

    @classmethod
    def from_dict(cls, d: dict) -> "Trajectory":
        hdr = d.get("header") or {}
        stamp = hdr.get("stamp") or {}
        pieces = []
        for i, pd in enumerate(d.get("pieces") or []):
            coeffs = pd.get("coefficients") or []
            if isinstance(coeffs, str):       # 有时 ros2 echo 会把数组写成字符串
                raise ValueError(f"第 {i} 段的 coefficients 是字符串，"
                                 f"请用 --no-arr 以外的默认参数重新录制")
            p = Piece(mode=int(pd.get("mode", AIR)),
                      dimensions=int(pd.get("dimensions", 3)),
                      duration=float(pd.get("duration", 0.0)),
                      fixed_z=float(pd.get("fixed_z", 0.0) or 0.0),
                      coeffs=[float(c) for c in coeffs])
            pieces.append(p)
        return cls(plan_id=int(d.get("plan_id", 0)),
                   frame_id=str(hdr.get("frame_id") or "odom"),
                   goal_yaw=float(d.get("goal_yaw", 0.0) or 0.0),
                   land_at_goal=bool(d.get("land_at_goal", False)),
                   selection_reason=str(d.get("selection_reason") or ""),
                   stamp_sec=float(stamp.get("sec", 0) or 0)
                   + float(stamp.get("nanosec", 0) or 0) * 1e-9,
                   pieces=pieces)

    # ---------------- 时间定位 ----------------
    @property
    def total_duration(self) -> float:
        return sum(p.duration for p in self.pieces)

    def boundaries(self):
        """→ [t0, t1, ..., tN] 累计时间边界"""
        out = [0.0]
        for p in self.pieces:
            out.append(out[-1] + p.duration)
        return out

    def locate(self, t: float):
        """全轨迹时间 t → (段序号, 段内时间)；越界则夹到首/末段端点"""
        if not self.pieces:
            raise ValueError("轨迹为空")
        if t <= 0.0:
            return 0, 0.0
        acc = 0.0
        for i, p in enumerate(self.pieces):
            if t <= acc + p.duration:
                return i, t - acc
            acc += p.duration
        last = len(self.pieces) - 1
        return last, self.pieces[last].duration

    def position(self, t: float) -> np.ndarray:
        i, lt = self.locate(t)
        return self.pieces[i].position(lt)

    def velocity(self, t: float) -> np.ndarray:
        i, lt = self.locate(t)
        return self.pieces[i].velocity(lt)

    def acceleration(self, t: float) -> np.ndarray:
        i, lt = self.locate(t)
        return self.pieces[i].acceleration(lt)

    # ---------------- 坐标系 ----------------
    enu_to_ned = staticmethod(lambda v: np.array([v[1], v[0], -v[2]], dtype=float))

    def position_ned(self, t: float) -> np.ndarray:
        return self.enu_to_ned(self.position(t))

    def velocity_ned(self, t: float) -> np.ndarray:
        return self.enu_to_ned(self.velocity(t))

    # ---------------- 采样 ----------------
    def sample(self, dt: float = 0.02):
        """等间隔采样 → dict(numpy 数组)，含 ENU 与 NED 两套（位置/速度/加速度）"""
        n = max(1, int(round(self.total_duration / dt)))
        ts = np.linspace(0.0, self.total_duration, n + 1)
        pe = np.array([self.position(t) for t in ts])
        ve = np.array([self.velocity(t) for t in ts])
        ae = np.array([self.acceleration(t) for t in ts])
        return dict(t=ts, p_enu=pe, v_enu=ve, acc_enu=ae,
                    p_ned=np.stack([pe[:, 1], pe[:, 0], -pe[:, 2]], axis=1),
                    v_ned=np.stack([ve[:, 1], ve[:, 0], -ve[:, 2]], axis=1),
                    a_ned=np.stack([ae[:, 1], ae[:, 0], -ae[:, 2]], axis=1))

    # ---------------- 人读摘要 ----------------
    def summary(self) -> str:
        lines = [f"轨迹 plan_id={self.plan_id}  frame={self.frame_id}  "
                 f"段数={len(self.pieces)}  总时长={self.total_duration:.3f} s  "
                 f"goal_yaw={math.degrees(self.goal_yaw):+.1f}°  "
                 f"land_at_goal={self.land_at_goal}"]
        if self.selection_reason:
            lines.append(f"选择理由: {self.selection_reason}")
        lines.append(f"{'段':>3}{'模式':>6}{'维数':>5}{'时长':>9}"
                     f"{'起点(ENU)':>26}{'终点(ENU)':>26}{'最大速度':>10}")
        acc = 0.0
        for i, p in enumerate(self.pieces):
            p0, p1 = p.position(0.0), p.position(p.duration)
            # 段内最大速度（细采样）
            tt = np.linspace(0.0, p.duration, 21)
            vmax = max(float(np.linalg.norm(p.velocity(x))) for x in tt)
            lines.append(
                f"{i:>3}{MODE_NAME.get(p.mode, p.mode):>6}{p.dimensions:>5}"
                f"{p.duration:>8.2f}s"
                f"  ({p0[0]:+7.2f},{p0[1]:+7.2f},{p0[2]:+6.2f})"
                f"  ({p1[0]:+7.2f},{p1[1]:+7.2f},{p1[2]:+6.2f})"
                f"{vmax:>9.2f}m/s")
            acc += p.duration
        p0, p1 = self.position(0.0), self.position(self.total_duration)
        lines.append(f"整体：起点 ({p0[0]:+.2f},{p0[1]:+.2f},{p0[2]:+.2f}) → "
                     f"终点 ({p1[0]:+.2f},{p1[1]:+.2f},{p1[2]:+.2f})  ENU")
        return "\n".join(lines)


# ------------------------------------------------------------------ 自测
def _demo():
    """合成一条「先地面后空中」的轨迹，验证求值链路（不需要 SRP）"""
    def const_axis(v):
        return [v, 0, 0, 0, 0, 0]

    ground = Piece(mode=GROUND, dimensions=2, duration=2.0, fixed_z=0.0,
                   coeffs=const_axis(0.0) + const_axis(0.0))
    air = Piece(mode=AIR, dimensions=3, duration=3.0, fixed_z=0.0,
                coeffs=const_axis(1.0) + const_axis(2.0) + const_axis(1.5))
    traj = Trajectory(plan_id=42, pieces=[ground, air])
    print(traj.summary())
    for t in (0.0, 1.0, 2.0, 2.5, 5.0):
        print(f"  t={t:4.1f}s  ENU={traj.position(t)}  "
              f"NED={traj.position_ned(t)}")


if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1:
        print(Trajectory.from_yaml(sys.argv[1]).summary())
    else:
        _demo()
