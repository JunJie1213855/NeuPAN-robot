# TurtleBot3 Burger + Python NeuPAN 快速开始

本示例在 WSL Ubuntu 22.04 和 ROS 2 Humble 上运行。Gazebo 提供 Burger 的激光和里程计，SLAM Toolbox 建图并发布定位 TF，仓库自带的 A* 生成全局路径，Python NeuPAN 计算局部轨迹和底盘速度。RViz 用于发目标与观察结果。

```text
Gazebo ── /scan、里程计 TF ──→ SLAM Toolbox ── /map、定位 TF ──┐
RViz ──── /goal_pose ───────────────────────────────────────→ A*
                                                              │
                                                        /initial_path
                                                              ↓
Gazebo ── /scan ───────────────────────────────────────→ Python NeuPAN
                                                              ├─ /neupan_plan → RViz
                                                              ├─ /neupan_arrive
                                                              └─ /cmd_vel → Gazebo 底盘
```

本流程使用 Python 版 NeuPAN、CPU 和原生 `.pth` 权重。A* 单独构建，编译依赖只有 ROS 2，因而可以沿用系统原有的 OSQP 和 OsqpEigen。本示例的目标入口是 `/goal_pose`，启动组件里只需要 Gazebo、SLAM Toolbox、A*、Python NeuPAN 和 RViz。

## 1. 检查依赖和项目目录

以下所有命令都在 **WSL Ubuntu 22.04 的 Bash** 中执行。三个源码目录 `NeuPAN/`、`NeuPANCPP/`、`neupan_python_ros/` 位于同一仓库根目录，下文用仓库自带的 `setup_env.sh` 或 `$NEUPAN_ROOT` 自适应定位，无需填写绝对路径。

```bash
source /opt/ros/humble/setup.bash
export NEUPAN_ROOT=/任意路径/NeuPAN-robot    # 换成你的仓库根目录

ls -d "$NEUPAN_ROOT"/{NeuPAN,NeuPANCPP,neupan_python_ros}
command -v cmake colcon python3
ros2 pkg prefix turtlebot3_gazebo
ros2 pkg prefix slam_toolbox
ros2 pkg prefix rviz2
ros2 pkg prefix rmw_cyclonedds_cpp

python3 - <<'PY'
import cvxpy as cp
import numpy as np
import rclpy
import torch
from neupan import neupan

assert "ECOS" in cp.installed_solvers(), "缺少 ECOS"
print("ROS Python、NeuPAN、NumPy、PyTorch 与 ECOS 可用")
print("NumPy", np.__version__, "PyTorch", torch.__version__)
PY
```

如果系统工具或 ROS 包缺失，并且已配置 ROS 2 Humble 的 apt 源，可安装缺失项后重跑检查。这台 WSL 已有上述依赖，可直接进入下一节。

```bash
sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions python3-pip \
  ros-humble-ament-cmake ros-humble-rclpy ros-humble-rclcpp \
  ros-humble-tf2-ros ros-humble-tf2-ros-py \
  ros-humble-geometry-msgs ros-humble-nav-msgs ros-humble-sensor-msgs ros-humble-std-msgs \
  ros-humble-turtlebot3-gazebo ros-humble-slam-toolbox ros-humble-rviz2 \
  ros-humble-rmw-cyclonedds-cpp

# 只有 Python 检查失败时才需要安装对应依赖
python3 -m pip install --user 'numpy<2' 'cvxpylayers==0.1.9' \
  -e "$NEUPAN_ROOT/NeuPAN"
```

## 2. 配置机器人和公共环境

新建独立目录 `~/neupan_burger_ws/quickstart`。以下操作会写入该目录，之前验证用的 `~/neupan_burger_ws/python` 可继续使用。

```bash
mkdir -p "$HOME/neupan_burger_ws/quickstart"
cd "$HOME/neupan_burger_ws/quickstart"

cat > env.bash <<'BASH'
source /opt/ros/humble/setup.bash
export NEUPAN_ROOT=/任意路径/NeuPAN-robot    # 换成你的仓库根目录
export NEUPAN_WORK="$HOME/neupan_burger_ws/quickstart"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><MaxMessageSize>1024B</MaxMessageSize><FragmentSize>512B</FragmentSize></General></Domain></CycloneDDS>'
BASH

source ./env.bash

cat > "$NEUPAN_WORK/burger.yaml" <<'YAML'
device: cpu
receding: 15
step_time: 0.1
ref_speed: 0.15
collision_threshold: 0.025

robot:
  kinematics: diff
  length: 0.22
  width: 0.20
  max_speed: [0.22, 1.5]
  max_acce: [0.5, 2.0]

ipath:
  curve_style: line
  arrive_threshold: 0.10
  close_threshold: 0.04
  ind_range: 30

pan:
  iter_num: 2
  dune_max_num: 100
  nrmp_max_num: 10

adjust:
  d_min: 0.03
  d_max: 0.18
  ro_obs: 10.0
YAML
```

- **车体外形**。参考 Gazebo 的 Burger 主体和轮子碰撞体，选用以 `base_footprint` 为原点的 `0.22 × 0.20 m` 外包矩形。车体 X 方向是前后，范围 `[-0.11, 0.11] m`。Y 方向是左右，范围 `[-0.10, 0.10] m`。这是便于仿真验证的近似外形。
- **底盘运动学**。`diff` 表示差速车。速度上限分别是 `0.22 m/s` 和 `1.5 rad/s`。配置的参考速度为 `0.15 m/s`。预测步长 `0.1 s`，共 15 步。
- **坐标系**。SLAM 提供 `map → odom`，Gazebo 差速插件提供 `odom → base_footprint`，机器人描述提供通往雷达帧 `base_scan` 的 TF。Python 节点按 `LaserScan.header.frame_id` 取雷达帧，直接使用扫描消息的角度范围。
- **全局地图膨胀**。后面给 A* 的 `robot_radius=0.18 m` 独立于 NeuPAN 的局部避障矩形。
- **WSL 通信**。所有终端都加载同一份 `env.bash`。这组 Cyclone DDS 分片参数已在本机验证过，可传输 Gazebo 雷达和地图。如果另有相同 ROS 域的仿真，先停止旧实例，或统一更改这次仿真的 `ROS_DOMAIN_ID`。

## 3. 用配置里的外形训练 DUNE

训练和导出由 `NeuPAN/tools/train_dune.py` 执行，参数位于 `NeuPAN/config/dune_burger.yaml`。默认的 `robot_config` 指向已归档的 Burger 车体配置，矩形为 `0.22 × 0.20 m`。如果第 2 节修改了机器人外形，请同时把训练 YAML 的 `robot_config` 指向修改后的 `burger.yaml`。

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"

python3 "$NEUPAN_ROOT/NeuPAN/tools/train_dune.py" \
  --config "$NEUPAN_ROOT/NeuPAN/config/dune_burger.yaml" \
  --output-dir "$NEUPAN_WORK/weights"
```

YAML 的 `training` 段控制采样范围、样本数、轮数和学习率。默认使用 10,000 个样本和 500 轮训练，完成后自动生成 `weights/model_500.pth` 与 `weights/burger.bin`。车体配置和训练参数随输出保存，导出使用此次车体快照。若输出目录已有训练产物，换一个新的 `--output-dir`。

每次运行可重复使用同一个脚本。路径解析、采样、线程数和保存策略集中在 YAML 中：

| 字段 | 默认值 |
| --- | --- |
| `robot_config` | 指向 Burger 车体与规划器配置 |
| `output_dir` | `~/neupan_burger_ws/training/burger`，上述命令用 `--output-dir` 覆盖 |
| `seed`、`num_threads` | `42`、`1` |
| `training.data_size` | `10000`，取 5 的倍数 |
| `training.epoch`、`training.save_freq` | `500`、`100` |
| `export.filename` | `burger.bin` |

YAML 相对路径以 YAML 所在目录为基准。更换轮数后同步更新下面启动命令的 checkpoint 文件名。`weights/training_config.yaml` 保存车体和规划器配置，`weights/run_config.yaml` 保存训练参数快照。

Python 节点使用 `weights/model_500.pth`，C++ 使用对应的 `weights/burger.bin`。车体外形变化后，更新配置并重新执行该脚本。Python 节点使用的车体几何应与快照一致。

## 4. 构建 Python ROS 2 包和独立 A*

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
cd "$NEUPAN_WORK"

colcon build --base-paths "$NEUPAN_ROOT/neupan_python_ros"
source "$NEUPAN_WORK/install/setup.bash"
ros2 pkg executables neupan_python_ros
```

从 C++ 仓库只编译 `astar_global_node.cc`。以下临时 CMake 工程会复用仓库里的 A* 源码。

```bash
mkdir -p "$NEUPAN_WORK/astar_src"

cat > "$NEUPAN_WORK/astar_src/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.16)
project(neupan_standalone_astar LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(astar_global_node "${ASTAR_SOURCE}")
ament_target_dependencies(astar_global_node rclcpp geometry_msgs nav_msgs tf2 tf2_ros)
CMAKE

cmake -S "$NEUPAN_WORK/astar_src" -B "$NEUPAN_WORK/astar_build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DASTAR_SOURCE="$NEUPAN_ROOT/NeuPANCPP/ros/astar_global_node.cc"
cmake --build "$NEUPAN_WORK/astar_build" -j 2
test -x "$NEUPAN_WORK/astar_build/astar_global_node"
```

## 5. 启动仿真

分别打开五个 WSL 终端。下面的出生点和验收目标对应已跑通的开阔区域短距离测试。

### 终端 1 · Gazebo

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py \
  x_pose:=-0.55 y_pose:=-0.55
```

### 终端 2 · SLAM Toolbox

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

### 终端 3 · A*

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
"$NEUPAN_WORK/astar_build/astar_global_node" --ros-args \
  -p use_sim_time:=true \
  -p map_frame:=map \
  -p base_frame:=base_footprint \
  -p robot_radius:=0.18 \
  -p allow_unknown:=false \
  -p simplify_tolerance:=0.05 \
  -p goal_tolerance:=0.10
```

### 终端 4 · Python NeuPAN

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
source "$NEUPAN_WORK/install/setup.bash"

ros2 run neupan_python_ros neupan_node --ros-args \
  -p use_sim_time:=true \
  -p config_file:="$NEUPAN_WORK/burger.yaml" \
  -p dune_checkpoint:="$NEUPAN_WORK/weights/model_500.pth" \
  -p map_frame:=map \
  -p base_frame:=base_footprint \
  -p control_rate:=10.0 \
  -p scan_timeout:=0.6 \
  -r /neupan_cmd_vel:=/cmd_vel
```

节点默认在 10 Hz 下选取近期具有时间戳 TF 的扫描，输出速度、局部轨迹和到达状态。未收到可用雷达、扫描超时、缺少所需 TF、判定距离过近或到达时，节点输出零速度。

### 终端 5 · RViz

先写入本示例的 RViz 配置。工具栏里的 **2D Goal Pose** 发 `/goal_pose`，蓝线是 A* 全局路径，橙线是 NeuPAN 局部轨迹。

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"

cat > "$NEUPAN_WORK/neupan_burger.rviz" <<'YAML'
Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: map
  Displays:
    - Class: rviz_default_plugins/Grid
      Enabled: true
      Name: Grid
      Value: true
    - Class: rviz_default_plugins/Map
      Enabled: true
      Name: Map
      Value: true
      Draw Behind: true
      Topic:
        Value: /map
        Reliability Policy: Reliable
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/RobotModel
      Enabled: true
      Name: Burger
      Value: true
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Reliability Policy: Reliable
        Durability Policy: Transient Local
    - Class: rviz_default_plugins/LaserScan
      Enabled: true
      Name: LaserScan
      Value: true
      Style: Points
      Topic:
        Value: /scan
        Reliability Policy: Best Effort
        Durability Policy: Volatile
    - Class: rviz_default_plugins/Path
      Enabled: true
      Name: A* Global Path
      Value: true
      Color: "60; 180; 255"
      Line Style: Billboards
      Line Width: 0.025
      Offset: {X: 0, Y: 0, Z: 0.02}
      Topic:
        Value: /initial_path
        Reliability Policy: Reliable
    - Class: rviz_default_plugins/Path
      Enabled: true
      Name: NeuPAN Local Path
      Value: true
      Color: "255; 130; 45"
      Line Style: Billboards
      Line Width: 0.025
      Offset: {X: 0, Y: 0, Z: 0.04}
      Topic:
        Value: /neupan_plan
        Reliability Policy: Reliable
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/SetGoal
      Topic:
        Value: /goal_pose
        Reliability Policy: Reliable
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Scale: 105
      Angle: -1.5708
      X: 0
      Y: 0
YAML

rviz2 -d "$NEUPAN_WORK/neupan_burger.rviz" --ros-args -p use_sim_time:=true
```

如果 RViz 的地图区域黑屏，可先关闭该 RViz 进程，再只给 RViz 启用软件渲染。单次地图着色器警告且地图仍正常显示时，继续用当前窗口即可。

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
LIBGL_ALWAYS_SOFTWARE=1 rviz2 -d "$NEUPAN_WORK/neupan_burger.rviz" \
  --ros-args -p use_sim_time:=true
```

## 6. 发目标并验收

先等 A* 日志显示 `map received`，NeuPAN 日志显示 `First scan: 360 beams in base_scan`。在另一个终端可以检查连接。

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
ros2 topic info /goal_pose -v
ros2 topic info /cmd_vel -v
ros2 topic echo /map --once --qos-durability transient_local --field info
timeout 5s ros2 run tf2_ros tf2_echo map base_footprint
```

**用 RViz 发目标**时，单击工具栏 **2D Goal Pose**，在已建图的空闲区域按住左键拖出方向，松开发送。第一次可选机器人正前方约 `0.55 m` 的位置，即 `map` 坐标系下的 `(0.0, -0.55)`。

**用命令发同一个目标**时，在另一个 WSL 终端执行以下命令。两种发目标方式任选一种。

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"
ros2 topic pub --once --wait-matching-subscriptions 1 \
  /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.0, y: -0.55, z: 0.0}, orientation: {w: 1.0}}}'
```

按以下顺序检查结果：

1. **A* 找到路径**。A* 终端出现 `published global path`，RViz 出现蓝线。`/initial_path` 是普通的实时话题，若用 `ros2 topic echo --once` 抓路径，先启动监听，再发目标。
2. **NeuPAN 开始控制**。节点日志出现 `Accepted reference path`，RViz 出现橙色路径，Gazebo 中 Burger 开始移动。实跑时峰值指令线速度约为 `0.152 m/s`。
3. **到达后停车**。`/neupan_arrive` 变为 `true`，`/cmd_vel` 归零，局部路径清空。已通过的一次测试中，A* 输出 2 个路径点，NeuPAN 输出 16 个局部轨迹点，Burger 移动 `0.527 m`，报告到达时距目标 `0.031 m`。

下列监控命令可以分别在新终端运行。先加载环境。`/neupan_arrive` 在行驶期间持续输出 `false`，因此要持续监听，等它变为 `true`。

```bash
source "$HOME/neupan_burger_ws/quickstart/env.bash"

# 任选一个命令运行
ros2 topic echo /initial_path --once
ros2 topic echo /neupan_plan
ros2 topic echo /cmd_vel
ros2 topic echo /neupan_arrive --field data
```

### 无界面复现方式

本机的端到端验证使用了无界面 Gazebo。若要复现这种启动方式，用下面三条命令分别启动仿真服务器、机器人状态发布器和 Burger 生成器，代替第 5 节的 Gazebo 组合启动命令。SLAM、A*、NeuPAN 的启动命令保持相同，发目标可使用第 6 节的 CLI 命令。

```bash
# Gazebo 服务器终端
source "$HOME/neupan_burger_ws/quickstart/env.bash"
tb3_share="$(ros2 pkg prefix --share turtlebot3_gazebo)"
export GAZEBO_MODEL_PATH="$tb3_share/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_MODEL_DATABASE_URI=
ros2 launch gazebo_ros gzserver.launch.py world:="$tb3_share/worlds/turtlebot3_world.world"
```

```bash
# 机器人状态发布终端
source "$HOME/neupan_burger_ws/quickstart/env.bash"
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py use_sim_time:=true
```

```bash
# 机器人生成终端，生成成功后命令会退出
source "$HOME/neupan_burger_ws/quickstart/env.bash"
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo spawn_turtlebot3.launch.py \
  x_pose:=-0.55 y_pose:=-0.55
```

### 常见现象

| 现象 | 检查 |
|---|---|
| 点击后报 `navigate_to_pose action server is not available` | 当前流程的入口是 `/goal_pose`。用本页的 RViz 配置或 CLI 发目标。 |
| A* 没有 `map received` | 检查所有终端是否加载同一份 `env.bash`，再检查 `/scan`、`/map` 和定位 TF。 |
| A* 收到地图但没有发布路径 | 确认目标位于已建图的空闲区域，附近有足够空间供膨胀后的地图通行。可以先用本页给出的短距离目标。 |
| 有全局路径但没有局部轨迹 | 检查 NeuPAN 是否接受了路径、是否收到雷达，以及 `map → base_footprint` 和 `map → base_scan` 是否连通。 |
| 权重加载失败或改了外形 | 核对 `dune_checkpoint` 读到 `model_500.pth`，并确认该权重由当前 `burger.yaml` 的车体外形训练。 |

结束时在各运行终端按 `Ctrl+C`，可先关闭 NeuPAN，再关闭 A*、SLAM、Gazebo 和 RViz。

此前的合成测试还验证了首帧雷达前停车、近障碍停车、雷达超时停车和到达发布。完整 Gazebo 测试覆盖的是开阔区域短距离导航，复杂绕障需要另外验收。

本机已通过的记录见 [Gazebo 验证日志](/home/ros/neupan_burger_ws/python/gazebo-straight-check.log)、[ROS 2 合成测试日志](/home/ros/neupan_burger_ws/python/smoke-queue-check.log)和 [DUNE 训练日志](/home/ros/neupan_burger_ws/python/train.log)。
