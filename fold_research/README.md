# 折展研究（fold research）

面向"摆臂折展 / 带速着陆 / 模态切换"的独立研究目录。

**核心约束：不修改 PX4 任何既有文件，不影响现有 `px4_sitl_default` 构建。**

---

## 为什么不复制 PX4 源码

| 方案 | 代价 | 问题 |
|---|---|---|
| 完整 clone | **+10 GB**（当前 `build/px4_sitl_default` 就 9.7 GB） | 两份真相必然漂移 |
| git worktree | +1.5 GB 工作树，另需 build 目录 | 只有必须改共享文件时才值得 |
| **本方案：只增不改 + 独立 board** | **≈0 GB 额外源码** | 需要自律 + 校验脚本 |

依据（已核实）：

```
src/modules/Kconfig      →  rsource "*/Kconfig"        # 新模块目录自动可见
CMakeLists.txt:480       →  foreach(module ${config_module_list})   # 只编译 board 里启用的
boards/px4/sitl/default.px4board  →  不含 CONFIG_MODULES_FOLD_*  ⇒ 默认构建完全看不到
```

---

## 三层隔离

| 级别 | 手段 | 用于 | 影响默认构建？ |
|---|---|---|---|
| **L1（默认）** | 新增 `src/modules/<name>/`、新 board config、新 airframe、新 gz 模型 | 90% 的实验 | **否**（未启用的 Kconfig 不编译） |
| **L2** | `git worktree add ../PX4-fold -b fold` | 必须改 PX4 共享代码时 | 否（另一棵树） |
| **L3** | 完整 clone | 同时跑两套不同 PX4 版本 | 不推荐 |

**绝大多数折展实验只需要 L1。**

---

## 目录

```
fold_research/
├── config.env.example        # 复制成 config.env 后按需改
├── px4/
│   ├── modules.txt           # 研究模块清单（install.sh 读取）
│   ├── modules/<name>/       # 新 PX4 模块（CMakeLists + Kconfig + module.yaml + 源码）
│   └── airframes/            # 研究 airframe（如 4031_gz_airground_fold）
├── gz/
│   ├── models/<name>/        # 模型变体（含 contact sensor 等）
│   └── plugins/<name>/       # gz 插件（mux / transition 等）
├── scripts/
│   ├── install.sh            # 只增不改地装进 PX4
│   ├── uninstall.sh          # 完全撤除
│   ├── check_isolation.sh    # 校验：PX4 既有文件未被改动
│   └── run_sitl.sh           # 独立 build dir + 独立 GZ_PARTITION
├── experiments/<编号>-<题目>/ # 每个实验一个目录（README + run.py + 结果）
└── docs/研究日志.md
```

---

## 快速开始

```bash
cd "/home/yuan/robot air-ground/robot_urdf (4)/fold_research"

cp config.env.example config.env     # 按需修改 PX4 路径 / 模型名 / 机架号

./scripts/check_isolation.sh          # 第一次会记录 PX4 现状作为基线
./scripts/install.sh                  # 安装（DRY_RUN=1 ./scripts/install.sh 可预演）
./scripts/run_sitl.sh                 # make px4_sitl_fold（独立构建目录）

./scripts/uninstall.sh                # 撤除
./scripts/check_isolation.sh          # 确认 PX4 回到基线
```

---

## 红线（`check_isolation.sh` 会检查）

1. **不修改** `src/`、`platforms/`、`msg/`、`cmake/`、`boards/` 下的既有文件。
2. **不修改** `boards/px4/sitl/default.px4board`。
3. **只有一个例外**：`ROMFS/.../init.d-posix/airframes/CMakeLists.txt` 需要为每个新 airframe 加 1 行（该文件是显式清单，非 glob）。`install.sh` 会自动插入，`uninstall.sh` 会删掉。
4. 新模块**只**写进 `fold.px4board`，绝不写进 `default.px4board`。

---

## 与前几轮实验的落点

| 待办 | 放哪里 | 是否碰 PX4 源码 |
|---|---|---|
| **ext2 过渡模式**（空中即可接管电机） | `px4/modules/airground_transition/` | 否（新模块 + fold board 启用） |
| 轮 link 的 `<sensor type="contact">` | `gz/models/airground_fold/model.sdf` | 否（新模型目录） |
| `<mode_delay_s>` 换挡死区 | `gz/plugins/airground_mux/`（本目录副本） | 否（插件独立编译，模型里用绝对路径引用） |
| 桨档下轮子自由 / 反拖阻尼 | 同上（mux 副本） | 否 |
| 摆臂 50 °/s（三代机） | `px4/airframes/` 里的参数 + 模型 PID | 否 |
| 带速着陆 MPC 的 SITL 闭环 | `experiments/001-moving-touchdown/` | 否（走 Offboard + 187） |

---

## 切回原来的 PX4：只换启动命令

因为源码树是**共享且只增不改**的，旧构建根本不受影响，**不需要 uninstall 就能切回去**。
真正决定“跑哪一套”的只有四个量：

| 决定什么 | 由谁决定 | 旧 | 新 |
|---|---|---|---|
| 用哪个 build 目录 | `make px4_sitl_<配置>` | `build/px4_sitl_default` | `build/px4_sitl_fold` |
| 用哪个 airframe | 第二个 make 参数 / `PX4_SIM_MODEL`，rcS 按 `<编号>_<模型名>` **自动匹配** | `gz_airground` → 4030 | `gz_airground_fold` → 4031 |
| 用哪个世界 | `PX4_GZ_WORLD` | `airground` | `airground_fold` |
| 不与另一套串台 | `GZ_PARTITION` | 不设（default） | `fold` |

```bash
# 旧的（原样，不需要任何清理）
cd /home/yuan/PX4-Autopilot && make px4_sitl_default gz_airground

# 新的
./scripts/run_sitl.sh
```

补充两点：

- **参数不会互相污染**：`parameters.bson` 在每个 build 目录的 `rootfs/` 下，两套各自独立。
- **任务名与 airframe 必须同名**：`PX4_SIM_MODEL=gz_airground_fold` 只有当 airframe 文件叫
  `4031_gz_airground_fold` 时才能自动匹配（`rcS:56` 那段 `sed` 逻辑）。这也是 `run_sitl.sh`
  先查一遍 airframe 的原因。

> ⚠️ **唯一的例外**：如果哪天真去改了 PX4 的共享代码（L2），
> “只换启动命令”就不再成立——那必须先 `uninstall.sh` 或改用 `git worktree`。

---

## 同时跑两套仿真

```bash
# 终端 A（现有研究）
cd /home/yuan/PX4-Autopilot && make px4_sitl_default

# 终端 B（折展研究）——独立分区，话题不会串
GZ_PARTITION=fold make px4_sitl_fold
```

`GZ_PARTITION` 是 gz-transport 的分区机制，能避免"幽灵世界 / 话题串台"那个坑。
