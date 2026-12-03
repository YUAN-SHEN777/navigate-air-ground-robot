# 009 MINCO 终端速度 —— 让"带速触地"成为轨迹的边界条件

> 执行入口：`experiments/007-srp-bridge/run.py`（`capture` / `land`）
> 算法改动：`~/srp_work/srp/air_ground_navigation`（容器内 `/work/srp`）
> 日期：2026-12-04
>
> ⚠️ 本目录只有 README，没有独立的 `run.py` / `config.json`：本次改动横跨
> **SRP 源码**与 **007 的执行器**，可执行部分全部落在 `007-srp-bridge`
> （`capture` / `land` 两个子命令），参数在 `007-srp-bridge/config.json`。
> 单测在 `~/srp_work/srp/air_ground_navigation/navigation/test/test_navigation.cpp`。

## 0. 一句话

把带速触地从"MINCO 跑完后另拼一段五次多项式"改成"MINCO 自己的终端边界条件"，
消除"跟着 MINCO 飞"与"带速触地"之间的概念矛盾。

## 1. 问题（可被数据推翻）

**Q**：能不能让 SRP 的 MINCO 直接规划出一条**终点速度为 (0.36, 0, −0.08) m/s**、
终点落在地面的轨迹？

**可被否证的方式**：如果 SRP 的 MINCO 求解器在结构上就要求终端速度为零，
或者放开后优化器必然违反加速度/碰撞约束，则答案为"不能"。

## 2. 矛盾的来龙去脉

007 原来这么干：

```
MINCO 轨迹 ──10.9 s──→ 悬停在 (4.7, −1.7, 1.5)，v = 0
                              │  ← 断开
touchdown.py ──6.4 s──→ 从 v=0 加速到 0.36，降到 (6.57, −1.7, 0.095)
```

三处硬伤：

| 硬伤 | 说明 |
|---|---|
| 能量白扔 | MINCO 把速度收到 0，再重新加速到 0.36 |
| 多 6.4 s | 悬停 + 重新加速的纯开销 |
| 落点偏 1.87 m | MINCO 终点 = 目标航点，触地段又往前飞 1.87 m，实际落点超出目标 |

**根因不在 MINCO 算法，而在 SRP 的实现**：

```cpp
// navigation/src/optimizer.cpp:164-167（改动前）
Eigen::Matrix3d head = Eigen::Matrix3d::Zero(), tail = head;
head.col(0) = p.knots.front();
tail.col(0) = p.knots.back();      // 只给终点位置
head.col(1) = initial_velocity;    // 起点速度是参数化的
if (p.dims==2) { head(2,1)=0; }
p.minco.setConditions(head, tail, p.n);   // tail.col(1)/(2) 一直是 0
```

对比很明显：**起点速度是参数，终点速度却直接留 0**。而 GCOPTER 的
`MINCO_S3NU::setConditions(headPVA, tailPVA, N)` 本来就接收 3×3 的
（位置/速度/加速度）—— **算法原生支持非零终端速度，只是 SRP 没做**。

## 3. 方法

### 3.1 SRP 侧（4 个源文件 + 2 个 launch + 1 个 yaml）

| 文件 | 改动 |
|---|---|
| `algorithms.hpp` | `OptimizerSettings.final_velocity`（默认 0 = 原行为）；`Settings.touchdown_h_speed` / `touchdown_runway` |
| `optimizer.cpp` | `tail.col(1) = settings.final_velocity`；`boundary_speed` 把 `final_velocity.norm()` 计入 |
| `search.cpp` | 地面目标 + 带速触地时：①跳过 `landing_column` ②最后进近点沿来向反推 `runway` 米 |
| `plugins.cpp` | 新增 `touchdown_h_speed` / `touchdown_v_speed` / `touchdown_runway` 三个 ROS 参数；按 `goal_yaw` 算终端速度方向 |
| `navigation.yaml` | 三个参数默认值 |
| `navigation.launch.py` | `param_rewrites` + `DeclareLaunchArgument` |
| `hybrid_test.launch.py` | 透传（另加 `spawn_z`，便于构造空中起点做调试） |

**为什么要改 `search.cpp`**：A\* 原本的最后一段是**纯垂直下降线**
（水平行程 ≈ 0）。终端速度非零但水平位移为零，五次多项式只能
"先倒退再前进"——不物理。所以带速触地时必须拉出一条水平进近跑道。

### 3.2 007 侧

| 文件 | 改动 |
|---|---|
| `config.json` | `launch.extra_args` 传三个 touchdown 参数；`capture.goals` 加 `land` 目标 (6.0, −1.7, 0) |
| `run.py` | `capture()` 支持 `extra_args`；`extract_longest()` 支持 `expect_land_at_goal` 过滤；`do_land()` 重写为"一条 MINCO 直接执行" |
| `px4_track.py` | `track()` 新增 `alt_mode` / `alt_origin` / `switch_lead_s` / 触地检测 / 保持段，取代 `track_touchdown` |

### 3.3 参数

| 参数 | 值 | 说明 |
|---|---|---|
| `touchdown_h_speed` | 0.36 m/s | P4 验收口径：轮子接手时已有前进动量 |
| `touchdown_v_speed` | 0.08 m/s | 轮缘法向接近速度上限（轻触地） |
| `touchdown_runway` | 1.5 m | 最后进近段留出的水平行程 |
| `switch_lead_s` | 0.25 s | 触地前多久发 `187 param7=2` 切地面档 |
| `px4_ground_alt_m` | 0.03 m | PX4 EKF 下的站立高度（**不是** SRP 的 `ground_z=0.095`） |

## 4. 判据（先写，再跑）

| # | 判据 | 阈值 |
|---|---|---|
| A1 | MINCO 轨迹终点速度 = 目标 | \|v − (0.36,0,−0.08)\| < 1e-3 |
| A2 | 轨迹终点位置 = 目标点 | < 1e-6 |
| A3 | 水平速度不倒退 | min(vx) ≥ 0 |
| A4 | 加速度在上限内 | max\|a\| ≤ 0.8×1.02 |
| A5 | SRP 判定为降落轨迹 | `land_at_goal == true` |
| B1 | PX4 触地水平速度 | 0.36 ± 0.05 m/s |
| B2 | PX4 触地法向速度 | −0.08 ≤ v ≤ 0 |
| B3 | 触地前已切地面档 | `switched == true` |
| B4 | 检测到触地 | `touched == true` |

## 5. 过程与踩坑（按发生顺序）

| # | 现象 | 根因 | 修正 |
|---|---|---|---|
| 1 | 单测先验证机制 | — | `TerminalVelocityHonoredOnLongApproach` 一次通过，证明 `tail.col(1)` 确实生效 |
| 2 | 第一次端到端发地面目标，`reason=ground_preferred` | 机器人在地面 + 目标在地面 → SRP 正确选 2D 地面 A\*，带速触地要求 `Mode::Air`，没触发 | 测试用例选错，不是 bug |
| 3 | 发 (3.5, 0, 0) 报 `no safe takeoff/landing column` | 超出已建图范围 | 换 (2.0, 0, 0) |
| 4 | 起 `rviz:=false` 后机器人不动，报 `map/odom/mode feedback stale` | **不是死锁** —— 启动初期地图还没 `ready`，发点太早 | 等一会儿再发；之后正常飞到 1.437 m |
| 5 | 落点 (3.0, −1.7) 报 `free=0` | 落点距 `flight_barrier`（x∈[2.4,2.8], z≤0.7）只有 0.2 m，包络 0.4 m 擦墙 | 换到墙东侧 (6.0, −1.7) |
| 6 | 落点 (6.0, −1.7) 报 `a=0.872 > 0.816` | 机器人离落点只有 0.96 m，却要从 1.47 m 降下来；终端速度 (0.36,0,−0.08) 只对应 12.5° 下滑角，MINCO 被迫在末端急转弯 | 让机器人从更远处进近（本次是重规划触发的，正式流程中机器人从 4.64 m 处一次规划成功） |
| 7 | `extract_longest` 选到 1.2 s 的 `elevated_goal` 片段 | raw 文件里混着上一条空中目标的尾巴，两条起点差 0.32 m 分成两簇，按"最早"选错 | 加 `expect_land_at_goal` 过滤 |
| 8 | PX4 执行时 1 s 内高度从 1.19 掉到 0.23，触地法向 −0.323 | `track()` 的 `absolute` 模式把 `rows` 的**相对坐标**当绝对高度：`rows` 首帧恒为 0、末帧 z=+1.397（下降量），被当成"高度 1.397" → 实际指令是"地下 1.4 m" | 加 `alt_origin` 基准：`cmd_z = row_z − base` |
| 9 | 落地时误触发水平误差中止 | 触地段位置误差被地面接触放大 | 加 `alt > 0.30` 才判中止 |
| 10 | `w.writerow([...*[...])` 语法错 | 外层列表未闭合（最后一个是解包而非普通值） | 补 `]` |

**踩坑 2 的方法论价值**：SRP 的 `planHybrid` 对"地面→地面"和"空中→地面"
给出完全不同的规划路径。要测带速触地，**必须先让机器人在空中**——这只能用
真实流程（先发空中目标让它起飞），或者 `spawn_z` 直接构造空中起点。

## 6. 结果

### 6.1 单元测试

```
21 tests from 3 test suites — PASSED
  Minco.TerminalVelocityHonoredOnLongApproach   ← 新增
  HybridSearch.TouchdownRunwayGivesHorizontalTravel  ← 新增
```

新测试覆盖：终端速度精确命中、位置仍落目标、全程不爬升、水平速度不倒退；
以及"带速触地时末段水平行程 >1 m 且在下降，关掉后退化为纯垂直下降"。

### 6.2 SRP 规划结果

`raw_land.yaml` 里带速触地轨迹：

```
4.932 s   5 段   reason=airborne_start   land_at_goal=True
起点 (4.636, -1.696, 1.493)   v=(0, 0, 0)          ← 悬停出发
终点 (6.000, -1.700, 0.095)   v=(0.36, 0, -0.08)   ← 带速触地

高度单调下降   True
水平 x 不倒退  min = 0.0
最大速度       0.4905 m/s
最大加速度     0.7293 m/s²      （< 0.8 限值）
末端水平速度   0.3598 m/s
末端法向速度  −0.0804 m/s
```

### 6.3 PX4 执行结果

```
垂直对齐：absolute（基准高度 1.493 m，末帧 0.096 m）

t=0.00  水平误差 0.001 m   高度 1.22 m
t=1.00  水平误差 0.081 m   高度 1.21 m
t=2.00  水平误差 0.059 m   高度 0.99 m
t=3.00  水平误差 0.061 m   高度 0.69 m
t=4.00  水平误差 0.018 m   高度 0.36 m
t=4.68  ✔ 已切地面档 187→param7=2（alt=0.14，仍保持 Offboard）
        ✔ 触地（alt=0.064）水平=0.360 m/s  法向=−0.080 m/s
          已切 AUTO.EXTERNAL1（地面驱动接管）

✅ ① 检测到触地        ✅ ② 触地前已切地面档
✅ ③ 触地水平速度 0.360 m/s（目标 0.36 ± 0.05）
✅ ④ 触地法向速度 −0.080 m/s（要求 −0.08 ≤ v ≤ 0）
```

**判据 A1–A5、B1–B4 全部通过。**

## 7. 新发现的设计约束

带速触地不是"把终端速度改一改"这么简单，它比悬停降落苛刻得多：

1. **落点必须在 `goal_yaw` 方向**
   终端速度方向由 `goal_yaw` 决定，与 A\* 进近方向不一致时 MINCO 会被迫倒退。
   `rviz_goal_bridge` 发的 yaw 恒为 0（朝东），所以落点应放在机器人东侧。

2. **末段斜向进近要扫过的空间比垂直降落大**
   垂直降落只扫一个柱体；带速触地要扫一条 `runway` 长的斜走廊。
   落点周围 `runway` 半径内不能有障碍——本次 (3.0, −1.7) 距矮墙 0.2 m 就失败了。

3. **机器人离落点不能太近**
   太近（<1 m）意味着"从巡航高度陡降 + 末端急转弯"，加速度必然超限。
   实际流程中机器人应当从远处进近。

4. **`land_at_goal` 是 SRP 判断"这是降落轨迹"的唯一标志**
   它由 `|traj(end).z − ground_z| < ground_tolerance` 算出，下游用它决定
   是否切换地面模式。抓轨迹时必须保留这个字段，否则分不清"空中巡航"和"降落"。

## 8. 与既有实验的关系

| 编号 | 主题 | 与本次的关系 |
|---|---|---|
| 001 | 带速触地（0.36 m/s 预旋） | 本次是它的算法化重做：从 `touchdown.py` 拼接 → MINCO 边界条件 |
| 007 | SRP → PX4 桥接 | 本次的执行载体；`do_land` 重写，`track_touchdown` 被 `track()` 吸收 |
| 008 | P4 任务决策（T1–T4） | 下次要接的是"决策 → 一条 MINCO 到地面"的完整链路 |

**整个 007 链路现在是**：

```
SRP MINCO（终端速度写进边界条件）
   → plan_land.yaml（4.932 s / 5 段 / v_end 精确 0.36,−0.08）
   → srp_bridge（50 Hz 指令流，pos+vel+acc+yaw，mask=2048）
   → PX4 Offboard（高度单调降 1.22→0.064，水平误差 ≤0.081 m）
   → 触地前 0.25 s 切地面档 → 触地 → AUTO.EXTERNAL1 接管
```

## 9. 遗留

| # | 事项 | 状态 |
|---|---|---|
| 1 | 重跑一次 `capture`，确认 `extract_longest` 的 `land_at_goal` 过滤真的工作（本次 `plan_land.yaml` 是手动从 raw 里挑的） | 未做 |
| 2 | `touchdown.py` / `track_touchdown` 已不是主路径，标记废弃或删除 | 待定 |
| 3 | 008 的 T_all 决策 + 混合轨迹执行 | 未做 |
| 4 | 斜坡 10°/15° 测试（20° 卡在 x=21.88） | 未做 |
| 5 | 触地后地面行驶验证（`AUTO.EXTERNAL1` 下已切档，但还没发过 `mc_fwd`） | 未做 |
