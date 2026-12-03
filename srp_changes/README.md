# SRP 源码改动存档

与 `px4_changes/` 同一套约定：改动直接打在第三方源码上，但**补丁必须存档**，
以便上游更新后重新应用、以及审阅改了什么。

## 应用方式

```bash
cd ~/srp_work/srp          # SRP 仓库（upstream 89fc05e）
git apply /path/to/01-minco-ground-yaw-rate-constraint.patch
# 重新编译
docker exec srp-jazzy bash -lc "source /opt/ros/jazzy/setup.bash && cd /work/srp && \
  colcon build --symlink-install --packages-select air_ground_navigation \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release"
```

## 补丁清单

| 补丁 | 内容 | 行数 | 生效条件 |
|---|---|---|---|
| `01-minco-ground-yaw-rate-constraint.patch` | 给 MINCO 优化器加**地面段转向可行性约束** | 32 | `navigation.yaml` 里 `ground_max_yaw_rate > 0` |

### 01 补丁说明

**问题**：SRP 的地面规划是为**全向（holonomic）车**做的——它的运动由机体速度 PID 驱动，
轮子只是视觉表现（`air_ground_motion.cpp` 注释原文："this is a navigation simulation,
not a calibrated tire/slip drivetrain model"）。所以它能规划出转弯半径 **8.2 cm** 的路径，
而真实差速底盘（轮距 16.5 cm）连绕自身轮距以内的点转都做不到。

**做法**：不直接用曲率 κ，而是约束

    ω = |v|·κ = |v × a| / |v|²  ≤  ground_max_yaw_rate

这在物理上就是"航向跟随路径切向时需要的偏航角速度"，与底盘 `W_TRUE_MAX`（0.6 rad/s）
同一量纲。**只在地面段生效**（`p.mode==Mode::Ground`）；空中多旋翼是全向飞行器，
空中运动学里没有 ω=v·κ 这个关系。

**实测效果**（G1 地面轨迹，同起点）：

| 指标 | 约束前 | 约束后 |
|---|---|---|
| ω_max | 3.102 rad/s | **0.613 rad/s** |
| R_min | 0.082 m | **0.168 m** |
| 弧长 | 3.12 m | 3.12 m（不变） |
| 时长 | 7.05 s | 10.95 s（×1.55） |

**许可**：SRP 的 navigation 包为 GPL-3.0-only，本补丁同样受 GPL-3.0 约束。
