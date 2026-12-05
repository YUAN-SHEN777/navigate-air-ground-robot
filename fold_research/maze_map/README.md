# maze_map —— 迷宫建图与规划验证（2026-12-06）

在 SRP 容器（`srp-jazzy`）里运行，配套世界 `px4_changes/gz/airground_obstacles.sdf`。

## 坐标系（最容易踩的坑）

`player.py` 里 **`org = 迷宫入口 (6.00, −1.70, 0.12)`**，`odom` 原点就是入口：

```
odom <- site_k : poses[k] - org      # 静态 TF，兼作点云射线原点
/odom 报 (0, 0, ODOM_Z)              # z 必须 > ground_z-0.01=0.085
```

所以 **轨迹和 goal 全部在「相对入口」的 odom 系**，不是世界系：

| 世界坐标 | odom 坐标 | 含义 |
|---|---|---|
| (6.00, −1.70) | (0.00, 0.00) | 迷宫入口（规划起点） |
| (18.00, 2.50) | (12.00, 4.20) | 直道末端（规划终点） |

**传 `17.8 2.5` 会被当成世界 (23.8, 0.8)** —— 世界之外，`insideLocalMap` 返回 false，
planner 报 `no safe takeoff/landing column`。历史跑通的 `11.8 4.2` 就是这个原因。

## 四个真实 bug（都有实测证据）

### 1. `takeoff_height` 的 yaml 值永远无效

`navigation.launch.py` 用 `RewrittenYaml(param_rewrites={... 'takeoff_height': ...})`，
**无条件把 yaml 的值改写成 launch 参数**（`DeclareLaunchArgument` 默认 `0.6`）。
必须命令行传：`takeoff_height:=0.12`。

### 2. 跨站点数据污染（影响所有历史地图）

原写法：

```python
ok = teleport(x, y, yaw_deg=yaw)
time.sleep(SETTLE_S)        # ← 这 3 s 不 spin，DDS 队列堆满上一站点的点云
tp = true_pose()
node.frames.clear()         # ← 只清内存，队列里的旧消息还在
while ...: rclpy.spin_once(...)   # ← 立刻消费旧消息 → 混入
```

每个站点的点云都掺入**上一站位**的数据（相对上一站点的局部坐标，却按当前站点位姿变换）。
症状：世界 `(5.60, −1.70, z 1.2~1.9)` 出现 SDF 里不存在的竖直面；偏移量
`±10.9 = ±5.9 + 5.0`（站点5↔6 的 y 差）。A/B/C 墙的 y 范围统计会跑到 ±10.9。

**修法**：settle 期间持续 `spin_once` 把队列排空，**再** clear：

```python
_t = time.time()
while time.time() - _t < SETTLE_S:
    rclpy.spin_once(node, timeout_sec=0.1)
node.frames.clear()
rclpy.spin_once(node, timeout_sec=0.1)
node.frames.clear()
```

### 3. 激光穿透半透明墙

所有边界墙/迷宫墙原来都是 `<transparency>0.65</transparency>`。
**Gazebo 的 GPU lidar 会穿透半透明物体** —— 墙在 3.5 m 处本该挡住，却飞到 8 m 量程外，
把世界外的幽灵点记进地图（越界率 5~7%）。

**修法**：全部改 `<transparency>0.0</transparency>`（只影响 visual，碰撞不变）。
修完越界率 **0 / 11813 = 0.0%**，世界范围正好 `x[−5.95,18.61] y[−5.95,5.96] z[−0.03,3.97]`。

### 4. 点云 z 少加 6 cm

点云原点在 **sensor**（base_link + `SENSOR_Z 0.06`），不是 base_link。
证据：直道中部天花板底面世界 0.45、base_link 0.021 → 若相对 base_link 峰值应在
local z=0.429；**实测密集峰 0.369 = 0.45−0.021−0.06**。

```python
g[:, 2] += tp[2] + SENSOR_Z     # 之前漏了 SENSOR_Z，整图偏低 6 cm
```

## 天花板（强制走迷宫）

原设计只有 0.1 m 薄板（z 0.45~0.55），无人机从 0.6 m 以上就绕过去了。
现为 **13.0 × 11.8 × 3.40 m 实心块**：底面 **0.60**、顶面 **4.00**（> `max_flight_z 3.0`），
横向铺满到边界内表面 `x=19.9 / y=±5.9`，唯一入口是 `x=6.9` 处 0.60 m 的地面缝隙。

## 两种规划模式（关键区别）

`search.cpp:planHybrid` 的模式是一刀切的：

```cpp
if (ground_goal && |start.z - ground_z| <= ground_tolerance) {
    ... return {ground, Mode::Ground, "ground_preferred"};   // dimensions: 2
} else { reason = "airborne_start"; }                        // → Mode::Air, dimensions: 3
```

| 起点高度 | selection_reason | 段数 | mode | dimensions | 时长 |
|---|---|---|---|---|---|
| `ODOM_Z=1.5`（空中） | `airborne_start` | 52 | **1 (AIR)** | 3 | 23.08 s |
| `ODOM_Z=0.12`（地面） | `ground_preferred` | 92 | **0 (Ground)** | 2 | 37.83 s |

**天花板只解决了「不能从墙顶绕过」，改不了模式判定。** 空中起点即使 z 剖面贴到
0.10~0.12 m，仍然是 `mode:1` —— 螺旋桨悬停在离地 10 cm 飞，不是走。

## 用法

```bash
# 1) 建图（先起世界 + lidar bridge）
python3 scan_maze.py                 # → map_points_enu.csv + stations.npz

# 2) 规划（容器内）
ODOM_Z=0.12 ./run_once.sh 12.0 4.2 0.0     # 地面起点 → GROUND 轨迹
ODOM_Z=1.5  ./run_once.sh 12.0 4.2 0.0     # 空中起点 → AIR 轨迹
# 轨迹输出 /work/maze_map/plan_new.yaml
```

目标 `12.0 4.2`（odom）= 世界 `(18.00, 2.50)` 直道末端。**goal z 必须是 0.0 或 0.095**，
否则 `rviz_goal_bridge` 拒收。

## 已知未解决

- `planning_clearance` 目前临时降到 **0.04** / `seed_clearance` **0.02**，为了绕开
  ROG-Map 在 z=0.44 的概率累积伪影（天花板 0.60 的点被判到 0.44）。这个值偏小，
  MINCO 跟踪时可能真的贴到天花板，需恢复到 0.12/0.08 后重新验证。
- 地面平均速度只有 0.407 m/s（`ground_speed` 设的是 2.5），瓶颈是
  `ground_max_yaw_rate 0.5` 与多个 90° 弯，不是能效。
