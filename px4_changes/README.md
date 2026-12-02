# airground PX4 改动包

本目录是"空-地两栖机器人"项目对 PX4 仓库的**全部改动**。
可以直接应用到一份干净的 PX4-Autopilot 源码上。

## 改动清单（共 6 处）

| # | 类型 | 路径 | 说明 |
|---|---|---|---|
| 1 | **修改** | `ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt` | **仅 +1 行**，登记机架名 |
| 2 | **新增** | `ROMFS/px4fmu_common/init.d-posix/airframes/4030_gz_airground` | airframe 脚本 |
| 3 | **新增** | `Tools/simulation/gz/models/airground/` | 模型（model.sdf + model.config + meshes/） |
| 4 | **新增** | `Tools/simulation/gz/worlds/airground.sdf` | 自定义世界（地面摩擦 0.4 + 1 ms 步长） |
| 5 | **新增** | `src/modules/ground_drive/`（5 个文件） | **首个 `src/` 新模块**：地面驱动外部模式（P0 骨架） |
| 6 | **修改** | `boards/px4/sitl/default.px4board` | **仅 +1 行** `CONFIG_MODULES_GROUND_DRIVE=y` |

> ⚠️ 第 5、6 项是本目录**第一次**进入 `src/` 与 `boards/`（在此之前这两处确为零改动）。
> 但它们仍然只是「新增一个目录 + 一行 board 配置」：
> **没有修改 PX4 任何既有 `.c` / `.cpp` / `.h` 文件** —— `control_allocator`、`commander`、
> `rover_differential`、`flight_mode_manager`、`gz_bridge` 全部保持原样。
>
> 模块登记是自动的：`src/modules/Kconfig` 只有一行 `rsource "*/Kconfig"`（通配），
> 新模块的 `Kconfig` 会被自动收录；`cmake/kconfig.cmake` 看到 board 里的
> `CONFIG_MODULES_GROUND_DRIVE=y` 后会按 `EXISTS src/modules/ground_drive`
> 把它加入 `config_module_list`，再由根 `CMakeLists.txt` `add_subdirectory()`。
> 所以**不需要**改任何模块登记表（该版本也**没有** `src/modules/CMakeLists.txt`）。
>
> `.vscode/settings.json` 的改动与本项目无关（是使用者自己的 ROS2 配置）

## 应用方法

```bash
PX4=/path/to/PX4-Autopilot

# ① 应用 patch（唯一一处修改）
cd $PX4
git apply /path/to/px4_changes/01-CMakeLists.patch

# ② 拷贝 airframe
cp /path/to/px4_changes/4030_gz_airground \
   $PX4/ROMFS/px4fmu_common/init.d-posix/airframes/

# ③ 拷贝模型 + 世界
cp -r /path/to/px4_changes/gz/airground $PX4/Tools/simulation/gz/models/
cp    /path/to/px4_changes/gz/airground.sdf $PX4/Tools/simulation/gz/worlds/

# ④ 安装 ground_drive 模块（幂等：复制 5 个文件 + 补 board 那 1 行 + 检查 airframe）
PX4_DIR=$PX4 /path/to/px4_changes/install_ground_drive.sh

# ⑤ 编译运行
cd $PX4 && make px4_sitl gz_airground
```

> 第 ④ 步必须在第 ② 步之后——它会检查 airframe 里有没有 `ground_drive start`。
> 脚本可以重复跑，不会重复插入配置行。

## 更简单的方式：用生成器

这三个产物**全部由 `build_px4_model.py` 自动生成**（从工作区的 `robot.urdf`）：

```bash
cd "/path/to/robot_urdf (4)"
python3 build_px4_model.py     # 一键生成模型 + 世界 + airframe（含校验）
```

所以如果同时有那个生成器，**不需要手工拷贝本目录**。

> 生成器也会把 `ground_drive start` 写进 airframe（见 `airframe_script()` 末尾）。
> 但它**不负责**安装 `src/modules/ground_drive/` 模块本身 —— 那一步始终要用
> `install_ground_drive.sh`（或手工复制 + 补 board 行）。

## 注意

- `Tools/simulation/gz` 在 PX4 里是 **git 子模块**，
  我们的模型/世界是子模块内的未跟踪内容（不会污染子模块的提交）。
- 编译运行一次之后，`build/px4_sitl_default/rootfs/` 下会生成
  `parameters.bson` 和 `log/`，那是**构建产物，不属于源码改动**。
