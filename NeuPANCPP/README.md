# NeuPANCPP

NeuPAN 的 C++20 版本，包含小型 DUNE 推理器、NRMP 规划器，以及 ROS 2 Humble 适配。离线训练和权重导出使用 Python。规划进程直接加载 NPTF `.bin` 权重，依赖 Eigen、OsqpEigen、Abseil 和 yaml-cpp。

## 目录与 review 入口

```text
NeuPANCPP/
├── CMakeLists.txt
├── package.xml
├── .clang-format
├── LICENSE
├── README.md
├── include/           # 规划器、推理器、车体几何与求解器的接口
├── src/               # 对应的 .cc 实现
├── models/            # 已导出的 Burger NPTF 权重
├── config/
│   └── burger.yaml     # 机器人外形、运动学与规划参数
└── ros/
    ├── neupan_node.cc
    ├── launch/
    │   └── neupan.launch.py
    └── rviz/
        └── neupan.rviz
```

| 模块 | 推荐先看 |
| --- | --- |
| 权重读取 | [model_io.cc](src/model_io.cc) 检查文件大小、字节序、张量尺寸、重复记录和非有限值。 |
| 小型推理器 | [mlp.cc](src/mlp.cc) 校验 ObsPointNet 的层序与形状，按列批量执行 float32 前向。 |
| 障碍物建模 | [dune.cc](src/dune.cc) 核对权重里的 `G、h`，将网络系数转换成距离并对障碍点排序。 |
| 规划与求解 | [planner.cc](src/planner.cc) 管理一轮规划，[pan.cc](src/pan.cc) 交替执行 DUNE 和 NRMP，[nrmp.cc](src/nrmp.cc) 组装稀疏 QP。 |
| ROS 接入 | [neupan_node.cc](ros/neupan_node.cc) 按激光采集时间查 TF，选择最近的可用扫描，发布速度和局部轨迹。 |

```text
路径与当前位姿 → ReferencePath → 参考状态与标称控制
障碍点与预测位姿 → Dune → Mlp → 距离和约束
参考状态与约束 → Nrmp / OSQP → 轨迹和控制序列
第一步控制 → ROS 2 Twist → 底盘
```

DUNE 的四种算子是 `Linear`、`LayerNorm`、`Tanh` 和 `ReLU`。输入是一批车体系二维点，输出每个点对应的多边形边系数，Burger 的矩形对应四个系数。LayerNorm 按样本归一化，使用 PyTorch 默认的 `epsilon=1e-5` 和有偏方差。NRMP 使用 OsqpEigen 公共矩阵更新接口，在稀疏结构固定时沿用求解器工作区及热启动解。每周期的首个控制输入按上一条命令和实际经过时间限制变化幅度。

代码采用 Google 风格的 `.h/.cc`、头文件保护和 `clang-format`。加载与配置错误通过 `absl::StatusOr` 返回，yaml-cpp 的解析异常在入口转换成状态。C++20 的 `std::span` 和 `std::bit_cast` 用在权重读取，`std::numbers::pi` 用在角度归一化。

## 构建及导出 Burger 权重

在 WSL Ubuntu 22.04 的 Bash 中运行。当前环境使用系统已装的 Eigen 3.4、Abseil、yaml-cpp、OSQP 和 OsqpEigen 0.8.1。OsqpEigen 需要带 CMake 配置，并与它链接的 OSQP 版本匹配。WSL 上的 Python 训练与整套 Gazebo 前置环境见 [Python 快速开始](../neupan_python_ros/quickstart.md)。

```bash
source /opt/ros/humble/setup.bash
export NEUPAN_ROOT=/home/ros/lib/NeuPANWS
export NEUPAN_CPP_WORK="$HOME/neupan_burger_ws/cpp"
mkdir -p "$NEUPAN_CPP_WORK"

colcon --log-base "$NEUPAN_CPP_WORK/log" build \
  --base-paths "$NEUPAN_ROOT/NeuPANCPP" \
  --build-base "$NEUPAN_CPP_WORK/build" \
  --install-base "$NEUPAN_CPP_WORK/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

source "$NEUPAN_CPP_WORK/install/setup.bash"
ros2 pkg executables neupan_cpp

python3 "$NEUPAN_ROOT/NeuPAN/tools/export_dune_weights.py" \
  "$NEUPAN_ROOT/NeuPAN/models/burger/model_500.pth" \
  "$NEUPAN_CPP_WORK/burger.bin" \
  "$NEUPAN_ROOT/NeuPAN/models/burger/training_config.yaml"
```

训练权重路径可以改为你自己训练出的 `model_500.pth`。同一份车体几何应贯穿训练、导出和运行。`config/burger.yaml` 的矩形为 `0.22 × 0.20 m`，参考速度为 `0.15 m/s`。导出的 `.bin` 含训练几何，加载时会校验边系数与当前配置。改变外形后要按新几何重新训练和导出。

## 使用新训练的权重部署

训练入口和参数位于 Python 工程，默认执行后会同时得到 `.pth` 和 `.bin`：

```bash
cd /home/ros/lib/NeuPANWS/NeuPAN
python3 tools/train_dune.py --config config/dune_burger.yaml
```

默认输出为 `~/neupan_burger_ws/training/burger/`。已有模型的导出命令可用于历史 checkpoint，训练脚本本身会自动导出最终模型。

加载新生成的 C++ 权重时使用对应运行配置：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/neupan_burger_ws/cpp/install/setup.bash"

ros2 launch neupan_cpp neupan.launch.py \
  dune_checkpoint:="$HOME/neupan_burger_ws/training/burger/burger.bin" \
  config_file:="$HOME/neupan_burger_ws/training/burger/training_config.yaml" \
  use_sim_time:=true rviz:=true
```

这里的 `training_config.yaml` 保存完整的车体和规划器配置；`run_config.yaml` 保存训练入口参数。更换机器人时，先准备包含 `robot` 段的规划器 YAML，并让训练配置的 `robot_config` 指向该文件。部署时确认规划器 YAML 中的运动学、速度和优化参数适用于机器人。实机设置 `use_sim_time:=false`。完整参数解释见 [训练配置](../NeuPAN/config/dune_burger.yaml) 和 [工作空间 README](../README.md)。

独立构建核心库可以关闭 ROS 适配。CMake 目标是 `neupan_cpp::planner`，入口见 [planner.h](include/planner.h)。障碍点与路径坐标需和传入位姿处在同一平面坐标系。规划器的参考路径进度和热启动属于单个实例，由调用方串行更新。

```bash
cmake -S /home/ros/lib/NeuPANWS/NeuPANCPP \
  -B "$HOME/neupan_burger_ws/cpp/core-build" \
  -DNEUPAN_BUILD_ROS2=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build "$HOME/neupan_burger_ws/cpp/core-build" -j 2
```

## ROS 2 接口

| 方向 | 话题或接口 | 用途 |
| --- | --- | --- |
| 输入 | `/scan` · `sensor_msgs/msg/LaserScan` | 使用扫描消息中的雷达帧、时间戳和角度范围。 |
| 输入 | `/initial_path` · `nav_msgs/msg/Path` | 至少两个不同位置的二维参考点，坐标采用 `map_frame`。空路径清除当前参考。 |
| 输入 | TF | 默认查 `map → base_footprint`，并按扫描时间查 `map → 雷达帧`。 |
| 输出 | `/neupan_cmd_vel` · `geometry_msgs/msg/Twist` | Burger 使用 `linear.x` 和 `angular.z`。仿真中重映射到 `/cmd_vel`。 |
| 输出 | `/neupan_plan` · `nav_msgs/msg/Path` | 优化轨迹，按预测步长标记时间，停车时为空。 |
| 输出 | `/neupan_arrive` · `std_msgs/msg/Bool` | 到达后锁存到新路径。到达判定基于 XY 和路径进度。 |

默认控制频率 `10 Hz`，扫描超时 `0.6 s`。首帧可用扫描前、扫描超时、所需 TF 不可用、未得到可用的优化解、障碍距离过小或到达时，节点发布零速度。节点支持差速和全向模型，这份配置及联调记录对应差速 Burger。

## Gazebo 单目标验证

各终端先加载 Python 快速开始里的公共 ROS 环境。第一次可在同一套配置下从 `(-0.55, -0.55)` 出发，发目标 `(0.0, -0.55)`。

**Gazebo 终端**

```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py \
  x_pose:=-0.55 y_pose:=-0.55
```

**SLAM 终端**

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

**A* 终端**

A* 已包含在当前 ROS 2 包中，构建后直接运行。

```bash
ros2 run neupan_cpp astar_global_node --ros-args \
  -p use_sim_time:=true -p base_frame:=base_footprint \
  -p robot_radius:=0.18 -p allow_unknown:=false \
  -p simplify_tolerance:=0.05 -p goal_tolerance:=0.10
```

**C++ NeuPAN 和 RViz 终端**

```bash
export NEUPAN_CPP_WORK="$HOME/neupan_burger_ws/cpp"
source "$NEUPAN_CPP_WORK/install/setup.bash"

ros2 launch neupan_cpp neupan.launch.py \
  dune_checkpoint:="$NEUPAN_CPP_WORK/burger.bin" rviz:=true
```

launch 默认使用安装后的 `config/burger.yaml`，开启仿真时间，并把速度重映射到 `/cmd_vel`。传入 `rviz:=true` 会同时打开预置的 RViz 视图。该 launch 启动控制器和可选的 RViz，Gazebo、SLAM Toolbox 和 A* 由前面的终端启动。切换控制器时先停止原控制节点。

| Launch 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `dune_checkpoint` | 必填 | 与车体外形匹配的 NPTF `.bin` 权重路径 |
| `config_file` | 包内 `config/burger.yaml` | 覆盖规划器配置 |
| `use_sim_time` | `true` | 控制器和 RViz 使用仿真时钟 |
| `cmd_vel_topic` | `/cmd_vel` | 底盘速度话题 |
| `rviz` | `false` | 随节点启动 RViz |
| `rviz_config` | 包内 `rviz/neupan.rviz` | 覆盖 RViz 视图 |

只打开 RViz 时，在相同的 ROS 环境中执行：

```bash
rviz2 -d "$(ros2 pkg prefix --share neupan_cpp)/rviz/neupan.rviz" \
  --ros-args -p use_sim_time:=true
```

**RViz 或命令行发目标**

预置视图使用 `map` 坐标系，包含地图、激光、车体和两条路径。等 A* 收到地图、C++ NeuPAN 收到首帧雷达后，用 **2D Goal Pose** 向 `/goal_pose` 发送目标，或在终端发布同样的消息。

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.0, y: -0.55, z: 0.0}, orientation: {w: 1.0}}}'
```

在 RViz 查看 `/initial_path` 与 `/neupan_plan`。到达后确认 `/neupan_arrive` 为 `true`、`/cmd_vel` 为零。若需要逐个核对，可在独立终端运行：

```bash
ros2 topic info /cmd_vel -v
ros2 topic echo /neupan_arrive --field data
ros2 topic echo /cmd_vel
```

## 本机验证记录

- 使用同一份 Burger 权重和 125 个样本，对照 PyTorch 的全部 15 层。最大绝对差为 `1.43e-5`，最终输出的最大绝对差为 `1.03e-5`。权重截断和同边数的错误车体外形均被拒绝。核心规划回放验证了加速度约束、到达与近障碍停车。 [数值对照日志](/home/ros/neupan_burger_ws/cpp/numerical-check.log)
- ROS 2 合成测试覆盖首帧激光前停车、收到输入后的速度和轨迹、近障碍停车、扫描超时停车与到达。 [ROS 2 测试日志](/home/ros/neupan_burger_ws/cpp/smoke-check.log)
- Gazebo、SLAM Toolbox、A* 和 C++ NeuPAN 从 `(-0.55, -0.55)` 开始联调。Burger 移动 `0.476 m` 后报到达，终点误差 `0.089 m`。本次 Gazebo 联调覆盖开阔区域短距离目标。 [Gazebo 测试日志](/home/ros/neupan_burger_ws/cpp/gazebo-check.log)

## 来源与许可

本实现以 [zhangkaiyuan007/neupan_cpp](https://github.com/zhangkaiyuan007/neupan_cpp) 为算法基线，并使用 [NeuPAN Python 原版](../NeuPAN/) 训练和生成数值对照。源码保留原有归属声明，项目依照 GPL-3.0-or-later 分发，见 [LICENSE](LICENSE)。

已归档权重位于 `models/burger.bin`，安装后为包内 `models/burger.bin`。训练、导出与两版仿真对照的统一流程见 [工作空间 README](../README.md)。
