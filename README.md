# NeuPAN 工作空间

工作空间采用 Python 训练和验证、C++ 机器人部署的流程。先用实际车体几何训练 DUNE，再把同一模型导出为 NPTF 权重，用相同路径和激光数据核对 Python 与 C++ 的行为。

## 保留目录

```text
NeuPANWS/
├── README.md
├── NeuPAN/                     # Python 原版、仿真示例、训练与导出工具
│   ├── neupan/
│   ├── example/
│   ├── tools/
│   │   ├── export_dune_weights.py
│   │   └── nptf.py
│   └── models/burger/           # 已训练的 Burger .pth、几何配置与训练记录
├── neupan_python_ros/           # Python 推理的 ROS 2 仿真验证入口
│   ├── README.md
│   └── quickstart.md
└── NeuPANCPP/                   # C++20 规划器和 ROS 2 部署入口
    ├── README.md
    ├── include/
    ├── src/
    ├── config/burger.yaml
    ├── models/burger.bin
    └── ros/
        ├── neupan_node.cc
        ├── astar_global_node.cc
        ├── launch/
        └── rviz/
```

[Python 原版说明](NeuPAN/README.md) 介绍算法与场景。[Python ROS 2 说明](neupan_python_ros/README.md) 和 [完整仿真流程](neupan_python_ros/quickstart.md) 用于验证。[C++ 部署说明](NeuPANCPP/README.md) 介绍运行接口、代码和部署命令。

原重复目录 `neupan_cpp/` 的 A* 与权重导出功能已迁入上述目录。Python 示例、预训练模型和两个保留仓库的 Git 历史随项目保留，便于训练和算法对照。

## 环境与构建

以下命令在 WSL Ubuntu 22.04 的 Bash 中执行，ROS 2 使用 Humble。训练与验证机需要 Python ≥3.10、PyTorch、CVXPY、CVXPYLayers 和 ECOS。C++ 构建需要支持 C++20 的编译器、CMake、Eigen 3.4、yaml-cpp、Abseil、OSQP 及版本匹配的 OsqpEigen。本机已验证 OsqpEigen 0.8.1。

训练依赖检查：

```bash
export NEUPAN_ROOT=/home/ros/lib/NeuPANWS
source /opt/ros/humble/setup.bash

python3 - <<'PY'
import cvxpy as cp
import torch
from neupan import neupan
assert "ECOS" in cp.installed_solvers()
print("PyTorch", torch.__version__, "训练依赖可用")
PY
```

依赖已安装的本机直接使用上述检查。新训练机可在适用的 Python 环境中执行 `python3 -m pip install -e "$NEUPAN_ROOT/NeuPAN"`，IR-SIM 场景另外安装 `ir-sim`。

把构建和安装输出放到源码树外：

```bash
export NEUPAN_ROOT=/home/ros/lib/NeuPANWS
export NEUPAN_WORK="$HOME/neupan_burger_ws/retained"
mkdir -p "$NEUPAN_WORK"
source /opt/ros/humble/setup.bash

colcon --log-base "$NEUPAN_WORK/log" build \
  --base-paths "$NEUPAN_ROOT/NeuPANCPP" "$NEUPAN_ROOT/neupan_python_ros" \
  --build-base "$NEUPAN_WORK/build" \
  --install-base "$NEUPAN_WORK/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$NEUPAN_WORK/install/setup.bash"
ros2 pkg executables neupan_cpp
ros2 pkg executables neupan_python_ros
```

部署机只需构建 `NeuPANCPP`。该工程内已有 A* 示例节点，C++ 部署运行加载 `.bin` 权重。

## 配置车体与训练

Burger 采用以 `base_footprint` 为原点的 `0.22 × 0.20 m` 矩形近似。训练用 `NeuPAN/models/burger/training_config.yaml`，Python ROS 使用 `neupan_python_ros/config/burger.yaml`，C++ 使用 `NeuPANCPP/config/burger.yaml`。三处的 `robot` 外形需一致。速度与优化参数可按用途调整。

更换机器人时，先复制配置到独立车型目录，再编辑矩形尺寸或凸多边形 `vertices`。以下命令以 Burger 为例在新的训练输出目录训练 500 轮，既有发布权重位于源码目录中。

```bash
export NEUPAN_ROOT=/home/ros/lib/NeuPANWS
export TRAIN_OUTPUT="$HOME/neupan_burger_ws/training/burger"
mkdir -p "$TRAIN_OUTPUT"
cd "$TRAIN_OUTPUT"
cp "$NEUPAN_ROOT/NeuPAN/models/burger/training_config.yaml" training_config.yaml

OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python3 - <<'PY'
import numpy as np
import torch
import yaml
from neupan.blocks import DUNETrain, ObsPointNet
from neupan.configuration import np_to_tensor
from neupan.robot import robot

np.random.seed(42)
torch.manual_seed(42)
with open("training_config.yaml") as stream:
    footprint = robot(**yaml.safe_load(stream)["robot"])
trainer = DUNETrain(
    ObsPointNet(2, len(footprint.G)),
    np_to_tensor(footprint.G),
    np_to_tensor(footprint.h),
    ".",
)
trainer.start(
    data_size=10000, data_range=[-3.5, -3.5, 3.5, 3.5],
    batch_size=256, epoch=500, valid_freq=100, save_freq=100,
)
PY

python3 "$NEUPAN_ROOT/NeuPAN/tools/export_dune_weights.py" \
  "$TRAIN_OUTPUT/model_500.pth" "$TRAIN_OUTPUT/burger.bin" \
  "$TRAIN_OUTPUT/training_config.yaml"
```

DUNE 学习车体几何相关的系数。修改外形后应重新训练。导出器从传入 YAML 写入训练几何，必须传入实际训练配置。C++ 加载时比较 `G、h`，能拒绝与运行配置不匹配的模型。Python `.pth` 和 C++ `.bin` 应与该车型 YAML 一起交付。

## 在仿真中比较 Python 与 C++

每个终端先设置相同的 ROS 域和通信环境：

```bash
source /opt/ros/humble/setup.bash
export NEUPAN_ROOT=/home/ros/lib/NeuPANWS
export NEUPAN_WORK="$HOME/neupan_burger_ws/retained"
source "$NEUPAN_WORK/install/setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><MaxMessageSize>1024B</MaxMessageSize><FragmentSize>512B</FragmentSize></General></Domain></CycloneDDS>'
```

分别在独立终端启动 Gazebo、SLAM 与 A*：

```bash
# 终端 1
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py \
  x_pose:=-0.55 y_pose:=-0.55
```

```bash
# 终端 2
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
```

```bash
# 终端 3
ros2 run neupan_cpp astar_global_node --ros-args \
  -p use_sim_time:=true -p base_frame:=base_footprint \
  -p robot_radius:=0.18 -p allow_unknown:=false \
  -p simplify_tolerance:=0.05 -p goal_tolerance:=0.10
```

终端 4 先运行 Python 版本进行验证：

```bash
ros2 run neupan_python_ros neupan_node --ros-args \
  -p use_sim_time:=true \
  -p config_file:="$NEUPAN_ROOT/neupan_python_ros/config/burger.yaml" \
  -p dune_checkpoint:="$NEUPAN_ROOT/NeuPAN/models/burger/model_500.pth" \
  -r /neupan_cmd_vel:=/cmd_vel
```

结束 Python 验证后停止该控制节点，再在相同仿真中启动 C++。要对照相同的初始条件，可以先重启 Gazebo 和 SLAM。

```bash
ros2 launch neupan_cpp neupan.launch.py \
  dune_checkpoint:="$NEUPAN_ROOT/NeuPANCPP/models/burger.bin" rviz:=true
```

Python 验证期间，另开终端启动同一份 RViz 视图：

```bash
rviz2 -d "$(ros2 pkg prefix --share neupan_cpp)/rviz/neupan.rviz" \
  --ros-args -p use_sim_time:=true
```

等 A* 收到地图、控制节点收到首帧雷达，再用 RViz 的 **2D Goal Pose** 发目标。也可发布以下已验证的短距离目标：

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.0, y: -0.55}, orientation: {w: 1.0}}}'
```

验收全局路径、局部轨迹、底盘运动和到达状态。`/initial_path` 为 A* 输出，`/neupan_plan` 为局部轨迹，到达后 `/neupan_arrive` 为 `true`，速度归零。进一步检查近障碍停车和雷达超时停车。已实测的 Gazebo 场景是开阔区域的短距离目标，实机需要按实际定位、传感器和底盘条件继续验证。

## 实机部署

部署主机编译 `NeuPANCPP`，提供机器人定位 TF、激光 `/scan`、全局路径 `/initial_path`，并配置实际底盘速度话题。以下参数需按实机填写：

```bash
ros2 launch neupan_cpp neupan.launch.py \
  dune_checkpoint:=/absolute/path/robot.bin \
  config_file:=/absolute/path/robot.yaml \
  use_sim_time:=false cmd_vel_topic:=/cmd_vel rviz:=false
```

ROS 节点默认车体帧是 `base_footprint`，地图帧是 `map`。其他帧名可直接运行可执行程序并传入节点参数，或在使用自己的 launch 时指定。代码接口与模型格式见 [C++ README](NeuPANCPP/README.md)。

