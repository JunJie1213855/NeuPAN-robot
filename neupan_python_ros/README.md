# Python NeuPAN ROS 2 验证

此包用于用 Python 原版规划器验证训练模型、车体外形和仿真行为。工作空间的训练、导出与 C++ 部署流程见 [统一 README](../README.md)，逐步配置与训练命令见 [quickstart.md](quickstart.md)。

Python 算法源码在同级 `NeuPAN/`，已训练的 Burger 模型为 `NeuPAN/models/burger/model_500.pth`。机器人配置为 `config/burger.yaml`，外形应与训练配置一致。

在加载 ROS 2 和工作空间安装环境后运行：

```bash
# 在仓库根目录执行：source ./setup_env.sh；本目录执行则 source ../setup_env.sh
source ../setup_env.sh
ros2 run neupan_python_ros neupan_node --ros-args \
  -p use_sim_time:=true \
  -p config_file:="$NEUPAN_ROOT/neupan_python_ros/config/burger.yaml" \
  -p dune_checkpoint:="$NEUPAN_ROOT/NeuPAN/models/burger/model_500.pth" \
  -r /neupan_cmd_vel:=/cmd_vel
```

输入为 `/scan`、`/initial_path` 和定位 TF，输出为速度、`/neupan_plan`、`/neupan_arrive`。首次扫描前、扫描超时和 TF 不可用时发布零速度。

A* 位于 `NeuPANCPP/ros/astar_global_node.cc`，可以通过 `ros2 run neupan_cpp astar_global_node` 使用。RViz 位于 `NeuPANCPP/ros/rviz/neupan.rviz`，使用 2D Goal Pose 向 `/goal_pose` 发目标。

验证结束后，可使用对应的 C++ 模型部署。已有 Python 和 C++ 控制节点切换时，先停止当前控制节点再启动下一节点。

## 训练和验证新模型

训练脚本为 [train_dune.py](../NeuPAN/tools/train_dune.py)，训练参数为 [dune_burger.yaml](../NeuPAN/config/dune_burger.yaml)。默认命令执行 CPU 训练和最终模型导出：

```bash
source ../setup_env.sh      # 自适应设置 NEUPAN_ROOT（在仓库根则 source ./setup_env.sh）
cd "$NEUPAN_ROOT/NeuPAN"
python3 tools/train_dune.py
```

输出目录为 `~/neupan_burger_ws/training/burger/`。其中 `model_500.pth` 用于 Python 验证，`burger.bin` 用于 C++ 部署。`training_config.yaml` 是本次车体和规划器配置快照，`run_config.yaml` 是训练参数快照。若目录已有文件，用 `--output-dir` 指定新的实验目录。

在已启动 Gazebo、SLAM、A* 且加载公共 ROS 环境和安装环境的终端中验证本次训练结果：

```bash
ros2 run neupan_python_ros neupan_node --ros-args \
  -p use_sim_time:=true \
  -p config_file:="$HOME/neupan_burger_ws/training/burger/training_config.yaml" \
  -p dune_checkpoint:="$HOME/neupan_burger_ws/training/burger/model_500.pth" \
  -r /neupan_cmd_vel:=/cmd_vel
```

自定义机器人时修改训练 YAML 的 `robot_config`，训练参数在 `training` 中修改。改变轮数后，最终 checkpoint 的文件名随之改变，例如 `epoch: 1000` 生成 `model_1000.pth`。详细配置、建图、目标发布和验收见 [quickstart.md](quickstart.md)。
