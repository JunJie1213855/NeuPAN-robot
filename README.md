# NeuPAN 工作空间

工作空间采用 Python 训练和验证、C++ 机器人部署的流程。先用实际车体几何训练 DUNE，再把同一模型导出为 NPTF 权重，用相同路径和激光数据核对 Python 与 C++ 的行为。

## 保留目录

```text
NeuPAN-robot/                  # 仓库根目录（可位于任意路径）
├── README.md
├── NeuPAN/                     # Python 原版、仿真示例、训练与导出工具
│   ├── neupan/
│   ├── example/
│   ├── config/dune_burger.yaml # 训练参数与输出目录
│   ├── tools/
│   │   ├── train_dune.py        # YAML 驱动训练并导出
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
export NEUPAN_ROOT=$(pwd)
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

构建和安装输出放到源码树外。仓库自带自适应脚本 `build.sh`：它按**脚本自身位置**推导源码根目录，仓库 clone 到哪里都能直接运行，命令里无需写任何绝对路径。

```bash
cd /任意路径/NeuPAN-robot      # 仓库根目录
./build.sh                     # 构建 neupan_cpp 与 neupan_python_ros
source neupan_burger_ws/retained/install/setup.bash
ros2 pkg executables neupan_cpp
ros2 pkg executables neupan_python_ros
```

`./build.sh --clean` 会先清空上次的构建/安装产物；`NEUPAN_WORK=/some/dir ./build.sh` 可把输出放到别处；`ROS_DISTRO=foxy ./build.sh` 可覆盖 ROS 发行版（默认 `humble`）。

需要手动展开等价的 colcon 命令时，在仓库根目录执行：

```bash
export NEUPAN_ROOT=$(pwd)
export NEUPAN_WORK="$NEUPAN_ROOT/neupan_burger_ws/retained"
mkdir -p "$NEUPAN_WORK"
source /opt/ros/humble/setup.bash

colcon --log-base "$NEUPAN_WORK/log" build \
  --base-paths "$NEUPAN_ROOT/NeuPANCPP" "$NEUPAN_ROOT/neupan_python_ros" \
  --build-base "$NEUPAN_WORK/build" \
  --install-base "$NEUPAN_WORK/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source "$NEUPAN_WORK/install/setup.bash"
```

部署机只需构建 `NeuPANCPP`。该工程内已有 A* 示例节点，C++ 部署运行加载 `.bin` 权重。

## 配置车体与训练

Burger 采用以 `base_footprint` 为原点的 `0.22 × 0.20 m` 矩形近似。训练用 `NeuPAN/models/burger/training_config.yaml`，Python ROS 使用 `neupan_python_ros/config/burger.yaml`，C++ 使用 `NeuPANCPP/config/burger.yaml`。三处的 `robot` 外形需一致。速度与优化参数可按用途调整。

训练入口为 [train_dune.py](NeuPAN/tools/train_dune.py)，参数集中在 [dune_burger.yaml](NeuPAN/config/dune_burger.yaml)。默认读取 Burger 的车体配置，在 CPU 上采样 10,000 个点并训练 500 轮，完成后自动导出 C++ 使用的 `.bin`。

```bash
# NEUPAN_ROOT 由 setup_env.sh 自适应设置；也可在仓库根执行 export NEUPAN_ROOT=$(pwd)
source ./setup_env.sh
cd "$NEUPAN_ROOT/NeuPAN"
python3 tools/train_dune.py
```

可以显式选择 YAML 和输出目录：

```bash
python3 "$NEUPAN_ROOT/NeuPAN/tools/train_dune.py" \
  --config "$NEUPAN_ROOT/NeuPAN/config/dune_burger.yaml" \
  --output-dir "$HOME/neupan_burger_ws/training/burger_run2"
```

| YAML 参数 | 用途 |
| --- | --- |
| `robot_config` | 含 `robot` 段的车体 YAML，默认读取 `models/burger/training_config.yaml` |
| `output_dir` | 默认输出目录 `~/neupan_burger_ws/training/burger` |
| `seed`、`num_threads` | 随机种子和 CPU 线程数 |
| `training` | 样本数、采样范围、批大小、轮数、保存频率与学习率 |
| `export.filename` | C++ 权重文件名，默认 `burger.bin` |

YAML 中的相对路径以该 YAML 的目录为基准。命令行 `--output-dir` 中的相对路径以执行目录为基准。已存在且包含文件的输出目录会提前报错，重复实验可以用新的 `--output-dir`。

输出包含 `model_500.pth`、`burger.bin`、车体配置快照 `training_config.yaml`、参数快照 `run_config.yaml` 和训练结果记录。导出自动使用本次保存的车体快照。

默认输出目录示意如下：

```text
~/neupan_burger_ws/training/burger/
├── model_500.pth           # 最终 Python 模型
├── burger.bin              # 对应的 C++ 模型
├── training_config.yaml    # 车体与规划器配置快照
├── run_config.yaml         # 训练入口配置快照
├── results.txt             # 训练损失记录
├── train_dict.pkl          # 上游训练器记录
└── model_*.pth             # 按 save_freq 保存的中间 checkpoint
```

修改 `training.epoch` 会改变最终 Python 模型文件名，例如 1000 轮对应 `model_1000.pth`。`training.data_size` 取 5 的倍数，以满足原训练器的 80/20 数据划分。

更换机器人时，复制训练 YAML，修改 `robot_config` 指向新车体配置，并设置新的输出目录。完整流程仍由同一个脚本执行。已有模型需要单独导出时，可运行：

```bash
python3 "$NEUPAN_ROOT/NeuPAN/tools/export_dune_weights.py" \
  "$HOME/neupan_burger_ws/training/burger/model_500.pth" \
  "$HOME/neupan_burger_ws/training/burger/burger.bin" \
  "$HOME/neupan_burger_ws/training/burger/training_config.yaml"
```

DUNE 学习车体几何相关的系数。修改外形后应重新训练。导出器从传入 YAML 写入训练几何，必须传入实际训练配置。C++ 加载时比较 `G、h`，能拒绝与运行配置不匹配的模型。Python `.pth` 和 C++ `.bin` 应与该车型 YAML 一起交付。

## 在仿真中比较 Python 与 C++

每个终端先设置相同的 ROS 域和通信环境：

```bash
# 在每个终端先进入仓库根，再载入环境（脚本自适应定位 NEUPAN_ROOT 与工作区）
cd /任意路径/NeuPAN-robot
source ./setup_env.sh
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

