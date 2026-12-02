# airground_transition（过渡模式）

空中 → 地面过渡外部模式。**不要求 `landed` 即可进入**，所以能在触地前 0.25 s 先接管 4 个电机通道。

## 与 ground_drive 的唯一本质区别

| | `ground_drive` | `airground_transition` |
|---|---|---|
| `can_arm_and_run` | `mode_ok && (!armed \|\| landed)` | **`true`** |
| 用途 | 手动地面驾驶 | 自动过渡 + 自动地面跟踪 |
| 进入时机 | 落地后 | **触地前 0.25 s** |

## 时间线

```
t=0        进入 EXT2；桥接同时发 187 param7=2（档位 → 地面）
t∈[0,0.15) 桨单独      → 原样重放锁存的电机指令（推力冻结）
t∈[0.15,0.25) 桨+轮重叠 → 仍然原样重放
t≥0.25     轮单独      → 摇杆 → 差速 → 4 路电机
```

> 重叠段必须跑在悬停油门（≈0.36 m/s 轮速）。因为同一台电机 $T=51.2v^2$，预旋到 0.5 m/s 就是 1.9 倍体重。

## 安装与启动

```bash
cd ".../fold_research"
./scripts/install.sh          # 复制模块 + fold.px4board 追加 CONFIG_MODULES_AIRGROUND_TRANSITION=y
```

还需要在 **fold 用的 airframe** 里加一行：

```
airground_transition start
```

（放在 `ground_drive start` 之后，这样 EXT2 的 `mode_id` 就是 EXTERNAL2。）

构建：

```bash
make px4_sitl_fold
```

## 使用

```
airground_transition status  # 先确认 mode_id
commander mode ext1          # fold 机架里它是唯一的 EXT，固定 EXTERNAL1
airground_transition status  # 看 phase / latch / t
```

**为什么是 ext1 而不是 ext2**：外部模式编号按注册先后分配，而两个模块同时启动会抢同一个
`register_ext_component_request` 话题 → 编号会随调度顺序互换（实测出现过 transition=23、
ground_drive=24）。因此 fold 机架 **只启动本模块**，它就是唯一的 EXT。

旧的 `4030_gz_airground` 仍然只启动 `ground_drive`，两者互不影响。
**始终以 `status` 打印的 `mode_id` 为准。**

桥接侧的时序：

```
t=-0.25 s   DO_SET_MODE ext2    +   187 param7=2（档位切地面）
t= 0        触地
t=+0     开始发 RC 覆写（前进/转向）
```

## 还没做的（刻意留给下一步）

- **接触触发**：现在是纯定时器。拿到可靠接触信号后，应允许它提前/延后进入 `PHASE_WHEEL`。
- **`vehicle_command` 退出**：目前只能靠 `commander mode` 切走；如需自动交接再加入。
- **地面闭环**：phase 2 现在只把摇杆映射成差速；还没有 `(v, ω)` 话题入口（桥接侧先用 RC 覆写）。
