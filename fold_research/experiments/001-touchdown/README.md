# 001 带速触地时序

## 目的

验证「空中 0.5 m/s 前飞 → 触地前 0.25 s 切过渡模式 → 轮子接管」这条时序在 SITL 里能否走通，
并量化：

- 切换时刻的高度 / 前飞速度
- 实际触地相对切换的延迟
- 触地掉速（切换前 vn − 触地时 vn）

## 前置

```bash
# 终端 A
cd ".../fold_research" && ./scripts/run_sitl.sh

# 终端 B（等 PX4 出现 `Ready for takeoff!` 后）
cd ".../fold_research/experiments/001-touchdown"
python3 fold_touchdown_test.py --speed 0.5 --descent 0.15
```

## 期望时序

```
t=0.000  DO_SET_MODE EXTERNAL1 + 187 param7=2（档位→地面）
t=0.150  模块 phase 0 → 1（重叠开始）
t=0.250  模块 phase 1 → 2（轮驱接管）
t≈0.25   触地（脚本按 lead=0.25 s 触发）
```

PX4 控制台会打印：

```
airground_transition: phase -1 -> 0 at t=0.000 s
airground_transition: phase  0 -> 1 at t=0.150 s
airground_transition: phase  1 -> 2 at t=0.250 s
```

## ⚠️ 当前仿真会出现的已知偏差

`AirGroundMux` 在**收到 10 路指令的下一拍**就切换输出，没有建模 0.15 s 的离合行程。
因此：

- 桨推力在切换瞬间就归零；
- 机器人从约 **3.75 cm** 高度自由落体，约 **0.09 s** 触地；
- 也就是说 **触地会发生在 phase 1 期间**，而不是 phase 2 之后。

这不是 bug，而是「仿真缺换挡死区」的直接证据。跑出来的 `Δt` 应该明显小于 0.25 s。
要让它符合真机，需要在 mux 里加 `<mode_delay_s>`（见 `experiments/000_template/README.md` 的 002/003）。

## 判据

| 指标 | 期望 |
|---|---|
| 切换时高度 | ≈ `lead × descent` = 3.75 cm（可调） |
| 切换时 vn | 0.45 ~ 0.55 m/s |
| 触地 vd | ≤ 0.2 m/s（自由落体 0.09 s 会到 ~0.9 m/s，说明缺死区） |
| 触地 vn | 与切换时差 ≤ 0.1 m/s |
| 模式是否真的切进 EXTERNAL1 | PX4 日志出现 `mode ACTIVE` |

## 失败排查

| 现象 | 可能原因 |
|---|---|
| `armed=False` | 健康检查未过；先跑一次 `yaw_test.py` 确认解锁链路 |
| 一直停在 Position | `DO_SET_MODE` 的 sub 不是 11；确认 `commander mode ext1` 手动能进 |
| 切进去但不动 | `setpoint_config` 被拒；`airground_transition status` 看 `active/sp_confirmed` |
| 触地后轮子不转 | 10 路没到 135°；`187 param7=2` 的 param1 要 +1.0 |
