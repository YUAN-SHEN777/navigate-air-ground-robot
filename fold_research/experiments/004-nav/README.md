# 004-nav —— 空地统一任务（P3）

`air_ground_mission.py`：**一个脚本、一套 NED 坐标、全程无人工**。

```
起飞 → AIR_NAV → FOLD(34°) → DESCEND → TOUCHDOWN → GROUND_NAV → DONE
```

## 为什么叫「统一」

空中和地面用**同一个 NED 地图**，不需要中间换算：

| 阶段 | 接口 | 坐标系 |
|---|---|---|
| AIR_NAV | `SET_POSITION_TARGET_LOCAL_NED`（速度 + 偏航率） | NED |
| GROUND_NAV | `DriveController.drive_to(n, e, ψ)` | NED（同一个） |

所以「着陆点误差 + 地面终点误差」可以直接相加，不用做任何坐标系变换。
真值（ENU）↔ NED 的换算只在**读真值时**做一次（`enu_to_ned`），控制侧永远是 NED。

## 用法

```bash
# 计划（不连仿真）
python3 air_ground_mission.py --plan

# 飞到正北 3 m 落地，再向东开 2 m 并朝东
GZ_PARTITION=fold python3 air_ground_mission.py \
    --air-target 3,0 --ground-target 3,2 --psi 90
```

`--air-target` / `--ground-target` 都是 **NED**（n=北，e=东），
`--psi` 是地面终点航向（度，0=北，+90=东）。

## 实测（2026-12-02，最新，回归 rc=0）

| 项目 | 目标 | 实测（真值） |
|---|---|---|
| 着陆点误差 | < 0.50 m | **0.058 m** |
| 触地时水平速度 | 保持前飞（带速触地） | **0.36 m/s** |
| 地面终点误差 | < 0.30 m | **0.197 m** |
| 地面终点航向误差 | < 10° | **−3.2°** |

## 关键设计：带速触地，不是垂直砸地

001 验证过的触地方式是**带速下降**（前飞 0.5 + 下降 0.15 m/s）。要落到指定点，
靠的是「先退到释放点」，而不是改成垂直下降：

$$\text{释放点}=\text{落点}-v_{app}\cdot\frac{h-h_{cut}}{\dot h_{\text{有效}}}$$

- `--descent-eff`（默认 **0.22** m/s）是**有效**下降率，不是指令值 0.15：
  折展后 PX4 失去高度控制（`CA_ROTOR*` 写死，不知道摆臂转了），实际下降快 1.5 倍。
  拿 0.15 算会多退 2 m，落点短 **0.37 m**。
- `--v-along-min`（默认 **0.35** m/s）给沿程速度兜底：纯 ZEM 预测器在快到位时会把
  速度压到 **0.13 m/s**，等于变回垂直砸地；加下限后触地一定还在前飞，
  代价只是轻微过冲（0.045 → 0.058 m）。

## 四个踩到的坑（都已修）

| 现象 | 原因 | 修复 |
|---|---|---|
| 起飞超时、高度恒为 0 | `s_takeoff` 里忘了 `poll()`，`mav.d` 一直是初值 | 每拍 `poll()` |
| 地面段跑飞 17.8 m | 触地后 **0.6 s** 就发地面指令，被断桨/接轮过渡态吃掉 | 落地后先 `pump(1.5)` 再发 |
| `Arming denied` 偶发 | commander 健康检查晚于 `wait_ready` | ARM 重试 12 次（同 `enter_ground_mode`） |
| 落地后自己开跑 60 m | 发过 `MANUAL_CONTROL`，模块 `AT_SPD_SRC=1` 在轨迹设定值不新鲜时回退摇杆，摇杆记住了下降段的 0.504 | **默认全程不发摇杆**（`--mc-fwd` 才发送） |

## 依赖

- `../002-ground-drive/drive_controller.py` —— `MavBackend`（含 `set_vel_ned` / `mc_fwd`）、`DriveController`
- `../001-touchdown/fold_touchdown_test.py` —— `Recorder`（真值离地间隙）、`fold_profile`（梯形摆臂）

> 空中下降段**必须用 Gazebo 真值的离地间隙**做门限：折展后 PX4 失去高度控制
> （`CA_ROTOR*` 是写死常量，不知道摆臂转了），EKF 的 `above` 会跳。
