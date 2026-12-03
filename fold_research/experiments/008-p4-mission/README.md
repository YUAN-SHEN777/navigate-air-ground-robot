# 008 P4 任务世界：空地决策验证

> 在自建的四段关卡世界里，验证 SRP 的 `planHybrid()` 是否会按预期做「飞 / 绕」决策。

## 1. 问题

**在几何上分别设计「地面无解」「必须转弯」「可绕可飞」「地面不可爬」四种关卡后，SRP 的 `planHybrid()`
会不会给出与几何预期一致的 `Mode` 选择？**

可被推翻的形式：只要有一个任务的 `selection_reason` 与几何算出的 `detour_ratio`（阈值 1.8）
矛盾，就说明 SRP 的决策逻辑与我们的世界建模对不上。

## 2. 方法

| 组件 | 用途 |
|---|---|
| `run.py world` | 从 config 生成两份 SDF（PX4 版 / SRP 版） |
| SRP `planHybrid()` | 决策者。**不自己写 A\***，直接用它现成的 `SearchResult{mode, reason}` |
| `simulation.launch.py` + `navigation.launch.py` | 分两段启动，因为前者支持 `world:=` 而后者的上游入口 `hybrid_test.launch.py` 把 world 硬编码了 |
| `ros2 topic pub /navigation/goal_pose` | 下发任务点 |

**关键改动**：给 SRP 的 `simulation.launch.py` 增加 `spawn_x/y/z` 参数
（见 `srp_changes/02-srp-spawn-position.patch`）。

**为什么不接 PX4**：本实验只验证「决策」，不验证「执行」。把世界和决策单独拎出来，
可以排除 PX4 侧的推力/姿态问题。

## 3. 判据（先写，后跑）

| # | 判据 | 阈值 |
|---|---|---|
| ① | 每个任务的直线路径必须被自己的关卡挡住 | 否则任务没有挑战 |
| ② | 关卡1 覆盖全走廊宽度 | 地面绕不过去 |
| ③ | 关卡2 墙顶 > SRP `max_z`(3.0) | 空中也飞不过去 |
| ④ | 关卡3 两侧地面通道 > 2×机身半径 | 决策点成立 |
| ⑤ | 关卡之间 x 区间间隔 > 0.5 m | 任务互不干扰 |
| ⑥ | **决策一致性**：`mode` 与几何 `detour_ratio` 阈值 1.8 的预期相符 | 核心判据 |

①②③④⑤ 由 `run.py world` 的几何自检实现；⑥ 由人工比对下表。

## 4. 结论

### 4.1 世界与决策链路都跑通了

几何自检 5 项全绿；四个任务全部拿到 `Hybrid A*` 决策。

### 4.2 四任务决策数据

| 任务 | 起点 → 目标 | `selection_reason` | 模式 | 段数 | 时长 |
|---|---|---|---|---|---|
| **T1_must_fly** | (0,0) → (7, 0, 0) | `ground_excessive_detour` | **Air**（MINCO 3D） | 12 | 12.34 s |
| **T2_must_turn** | (7,0) → (14.5, 0, 0) | `ground_preferred` | **Ground**（MINCO 2D） | 18 | 17.23 s |
| **T3_choice** | (14.5,0) → (21, 0, 0) | `ground_preferred` | **Ground**（MINCO 2D） | 18 | — |
| **T4_slope** | (21,0) → (28.5, 0, 2.4) | `elevated_goal` | **Air**（MINCO 3D） | 7 | 7.32 s |

### 4.3 几何验算 vs 实测

| 任务 | 直线距离 | 地面最优路径 | `ratio` | 阈值 1.8 的预期 | 实测 | 一致 |
|---|---|---|---|---|---|---|
| T1 | 7.00 m | **无解**（全宽墙） | ∞ | Air | **Air** | ✅ |
| T2 | 7.50 m | **10.47 m** | 1.40 | Ground | **Ground** | ✅ |
| T3 | 6.50 m | **10.04 m** | 1.54 | Ground | **Ground** | ✅ |
| T4 | 7.50 m | 17.61 m | 2.35 | Air | **Air**（但理由不同，见下） | ⚠️ |

**T2 的交叉验证**：实测 17.23 s × 0.6 m/s ≈ **10.3 m**，与几何算出的地面绕行
**10.47 m** 相差 1.6%。这证明它真的绕了墙，而不是穿过未建图区域。

### 4.4 不符合预期的地方（必须记）

**T4 的 `reason` 是 `elevated_goal` 而不是 `ground_excessive_detour`。**

- 目标必须抬到 `z=2.4` 才能规划：`z=1.915` 时机身下沿 (1.835) 离平台顶 (1.804)
  只剩 **0.031 m**，A\* 直接报 `ground and air A* failed`
- 而 `z=2.4` 已高于 SRP 的 `ground_tolerance`，于是它把目标判为「空中目标」，
  **绕过了 `detour_ratio` 的判断**
- 所以 T4 验证的是「目标在高处 ⇒ 必飞」，**不是**「ratio 2.35 ⇒ 飞」
- 要真正测 `detour_ratio` 翻转，应改 **`gate3` 的宽度**且目标保持地面高度 −– **已补齐，见 §4.5**

### 4.5 detour_ratio 翻转实验（补上 T4 的缺口）

固定起点 (14.5, 0) → 目标 (21, 0, **0**)，直线 6.5 m，**只改 gate3 的 y 向宽度 W**：

| W (m) | 理论 `ratio` | 实测 `selection_reason` | 模式 | 段数 | 时长 |
|---|---|---|---|---|---|
| 6 | 1.55 | `ground_preferred` | **Ground**（2D） | 23 | 27.73 s |
| 7 | 1.68 | `ground_preferred` | **Ground**（2D） | 24 | 30.65 s |
| **8** | **1.81** | **`ground_excessive_detour`** | **Air**（3D） | 20 | **19.86 s** |
| 10 | 2.09 | `ground_excessive_detour` | **Air**（3D） | 20 | 19.87 s |

**翻转点落在 W=7→8 之间，而几何算出的理论临界正是 8 m（ratio 1.81 刚跨过 1.8）** ——
实测与理论吻合到 1 m 的宽度区间内。这是 `detour_ratio=1.8` 生效的直接证据。

另一个值得记的现象：翻转后**时长反而变短**（30.65 s → 19.86 s），
说明“绕行太远就改飞”这个决策在时间上确实划算 —— 这正是空地决策的意义。

复现：`bash probe_ratio.sh`（自动改宽度、重建世界、重启仿真、发点、抓 reason）。

⚠️ **本节实验先前失败过一轮**：第一版把 `spawn_z` 设成 0.3，四个宽度全部返回
`airborne_start`（全选 Air），与理论完全不符。根因是
`search.cpp` 用 `start.z() ≤ ground_z + ground_tolerance = 0.095+0.15 = 0.245`
判定起点是否在地面 —— **0.3 > 0.245，起点被当成空中，直接走空中规划**。
改成 `spawn_z=0.1` 后理论预期全部兑现。


## 5. 世界设计

```
 y ↑
   │ ▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓   走廊侧墙 y=±12（限制可通行区）
   │
   │      ████████                  关卡1  x=4.5   0.4 m 全宽矮墙
   │
   │            ██████              关卡2a x=10   y∈[-12,+1.5]  高 3.5
   │                 ██████         关卡2b x=13   y∈[-1.5,+12]  高 3.5
   │
   │                    ██████      关卡3  x=17   1.0 m 台子 y∈[-3.5,3.5]
   │
   │                          ╱▔▔▔   关卡4  x=22   20° 斜坡 → 1.80 m 平台
   └─────────────────────────────────────────→ x
     0     4.5     10  13   17    22   27   30
```

### 三段关卡的「必须」是怎么保证的

| 关卡 | 保证手段 | 关键约束 |
|---|---|---|
| 关卡1 必须起飞 | 墙高 0.4 m（机身 0.25 m 无爬坡能力）+ 覆盖整个走廊宽度 | **墙高不能超过 SRP `takeoff_height`(1.2)**，否则空中也飞不过，任务变无解 |
| 关卡2 必须转弯 | 墙高 3.5 m（> `max_z` 3.0，飞不过）+ 两道错位墙（只能 S 形横摆，约 50°） | 墙高必须 > `max_z` |
| 关卡3 二选一 | 台子 1.0 m 高、y 向 ±3.5 m（可绕可飞）+ 两侧各留 8.5 m | 两侧通道必须 > 2×机身半径 |
| 关卡4 斜坡 | 20° 斜坡，升 1.80 m 到平台 | 见 §6 的地面模型限制 |

### 斜坡几何（验算过）

斜坡下端外角精确落在 **(22.034, 0.000)**，与地面齐平无台阶；上端 (26.7, 1.76)；
平台顶面 1.80 m。

## 6. SRP 的三个架构限制（比结果本身更重要）

### 6.1 地面是纯 2D 模型，任何坡都是墙

```cpp
// search.cpp:12   点必须在 z ∈ [ground_z-0.01, max_z]
// search.cpp:35   地面层以下直接跳过：if (q.z() <= floor_z + floor_voxel_top) continue;
```

`ground_z` 固定 `0.095`，`floor_voxel_top=0.10` 以下的体素被忽略。
**任何超过 0.10 m 的地面起伏都会被当成墙** —— 缓坡陡坡一视同仁。

→ 斜坡的验证价值在 **PX4/P3 侧**（真实爬坡能力、斜坡起降），不在 SRP 侧。

### 6.2 `allow_unknown=false` 在本仿真里不可用

用 007 用过的旧世界 `hybrid_navigation_test.sdf` 做对照，**同样报**
`no safe takeoff/landing column`。

原因：起飞要求一条从地面到 `takeoff_height` 的垂直「安全柱」整段已知，
而 lidar 对**上方空间**覆盖有限，那片区域始终 unknown。

→ **007 能跑通是因为它默认 `allow_unknown=true`**。这是必要设置，不是可选优化。
代价是：**A\* 可能在尚未建图的区域里「穿过」真实障碍**。所以规划前必须让地图覆盖到目标区域。

### 6.3 goal 高度校验很严

`rviz_goal_bridge` 的判据：

```
ground: z 必须 = 0
air   : z ∈ [0.35, 3.0]
```

`z=0.095` 会被直接拒绝（`Rejected: invalid pose or height`）。

## 7. 踩坑清单

| # | 现象 | 根因 | 修复 |
|---|---|---|---|
| 1 | `WORLD=p4_mission` 不生效，加载的仍是 airground | `config.env` 里硬编码 `WORLD="airground"`，且在 `WORLD="${WORLD:-...}"` **之前**被 source | 改成 `WORLD="${WORLD:-airground}"`（`GZ_PARTITION` 同样处理） |
| 2 | 验证时 corridor/slope 4 个模型不加载 | `verify_world.sh` 漏了重新 `--install`，PX4 里一直是旧版（6028 字节 vs 8917） | 脚本加「生成并安装」步骤 |
| 3 | SRP 加载世界后卡在 `Waiting for service [/world/default/create]` | ① world name 必须叫 `default`（`simulation.launch.py` 有明文要求）② SDF 必须声明 5 个 gz 系统插件 | 生成双版本世界；SRP 版加 Physics/UserCommands/SceneBroadcaster/Sensors/Imu 插件 |
| 4 | PX4 版加了插件会冲突 | 方向相反：PX4 的 `gz_bridge` 自己初始化系统 | 插件只在 SRP 版声明 |
| 5 | `ros2 node list` 全空 | ros2 daemon 坏了 | `ros2 daemon stop && start` |
| 6 | goal 被拒 `invalid pose or height` | 见 §6.3 | 地面 z=0，空中 z∈[0.35,3] |
| 7 | 规划「穿过」未建图的墙 | `allow_unknown=true` | 规划前确保地图已覆盖（机器人靠近关卡） |
| 8 | 改为 `allow_unknown=false` 后全部 `no safe takeoff/landing column` | 见 §6.2，旧世界同样失败 | 只能退回 `true` |
| 9 | `set_pose` 返回 `true`、Gazebo 里模型也动了，但 `/odom` 不跟随 | `/odom` 来自点云配准类节点（非 Gazebo 真值广播），瞬移不重置它 | 改 `spawn_x/y/z` launch 参数，直接指定生成位置 |
| 10 | 日志刷 `Detected jump back in time. Clearing TF buffer` | **3 个 gz sim 实例**同时发 `/clock`（旧的 pkill 没杀干净 gz 本体） | `ps -ef \| grep '[g]z sim -r' \| awk '{print $2}' \| xargs kill -9` |
| 11 | 目标 `z=1.915` 报 `ground and air A* failed` | 机身下沿离平台顶只有 0.031 m | 抬到 `z=2.4` |
| 12 | 地面平面 ±12 m 盖不到 x=17 的关卡3 | `ground_size=24`（早期为「关卡1 全宽」设的） | 地面改 90×90，另加走廊侧墙限制可通行区 |
| 13 | `pkill -f` 把容器打成 `Exit 137` | 匹配范围过大 | 用 `ps \| grep '[g]z sim -r' \| awk \| xargs kill` 精确杀；或 `docker start` 恢复 |

## 8. 局限

1. **只验证了「决策」，没验证「执行」**：MPC 会真的驱动车跑，但本实验没评估轨迹质量。
2. **T4 未测到 `detour_ratio` 翻转**（见 §4.4），但已用 §4.5 的宽度扫描独立补齐。
3. **`allow_unknown=true` 下地图覆盖度决定结论可信度**：远处的关卡如果没被 lidar 扫到，
   A\* 会当可通行 —— 本实验靠「把机器人 spawn 到关卡附近」来规避，但这不是严格保证。
4. **一次只跑一个任务**，`T_all`（三段连续决策）未测。
5. 未接 PX4 执行，未做带速触地。
6. **§4.5 的翻转点分辨率只有 1 m**（测了 6/7/8/10）；要精确定位可再扫 7.2/7.5/7.8。

## 9. 复现

```bash
cd "fold_research/experiments/008-p4-mission"

# 1) 生成世界（同时装到 PX4 与 SRP）
python3 run.py world --install

# 2) 起 SRP 仿真（注意 world name 与插件，见 §6）
docker exec -d srp-jazzy bash -lc "
  source /opt/ros/jazzy/setup.bash; source /work/srp/install/setup.bash
  export GZ_PARTITION=p4 GZ_IP=127.0.0.1
  exec ros2 launch air_ground_robot_bringup simulation.launch.py \
    gui:=false rviz:=false spawn_x:=21.0 spawn_z:=0.3 \
    world:=/work/srp/air_ground_robot_simulation/bringup/worlds/p4_mission.sdf"

# 3) 起导航（allow_unknown 必须 true，见 §6.2）
docker exec -d srp-jazzy bash -lc "
  source /opt/ros/jazzy/setup.bash; source /work/srp/install/setup.bash
  export GZ_PARTITION=p4 GZ_IP=127.0.0.1
  exec ros2 launch air_ground_navigation navigation.launch.py \
    allow_unknown:=true search_timeout:=1.2 takeoff_height:=1.2"

# 4) 发点并看决策
docker exec srp-jazzy bash -lc "
  source /opt/ros/jazzy/setup.bash; source /work/srp/install/setup.bash
  ros2 topic pub --once /navigation/goal_pose geometry_msgs/msg/PoseStamped \
    '{header: {frame_id: odom}, pose: {position: {x: 7.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}'"
# 决策打印在 navigation.launch.py 的日志里：grep 'Hybrid A\*'
```

## 10. 下一步

| 项 | 内容 | 状态 |
|---|---|---|
| **B** | `detour_ratio` 翻转实验：gate3 宽度扫描 6/7/8/10 m，目标保持地面高度 | ✅ 完成（翻转点 W=7→8） |
| **C** | 斜坡爬坡测试（PX4/P3 侧，独立于 SRP） | ⏳ 待做 |
| D | `T_all` 三段连续决策 | ⏳ 待做 |
| E | 接 PX4 执行轨迹（含带速触地） | ⏳ 待做 |
| F | 精扫翻转点（7.2 / 7.5 / 7.8）把分辨率收到 0.3 m | 可选 |
