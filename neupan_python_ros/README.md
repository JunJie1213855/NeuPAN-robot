# Python NeuPAN ROS 2 验证

此包用于用 Python 原版规划器验证训练模型、车体外形和仿真行为。工作空间的训练、导出与 C++ 部署流程见 [统一 README](../README.md)，逐步配置与训练命令见 [quickstart.md](quickstart.md)。

Python 算法源码在同级 `NeuPAN/`，已训练的 Burger 模型为 `NeuPAN/models/burger/model_500.pth`。机器人配置为 `config/burger.yaml`，外形应与训练配置一致。

在加载 ROS 2 和工作空间安装环境后运行：

```bash
export NEUPAN_ROOT=/home/ros/lib/NeuPANWS
ros2 run neupan_python_ros neupan_node --ros-args \
  -p use_sim_time:=true \
  -p config_file:="$NEUPAN_ROOT/neupan_python_ros/config/burger.yaml" \
  -p dune_checkpoint:="$NEUPAN_ROOT/NeuPAN/models/burger/model_500.pth" \
  -r /neupan_cmd_vel:=/cmd_vel
```

输入为 `/scan`、`/initial_path` 和定位 TF，输出为速度、`/neupan_plan`、`/neupan_arrive`。首次扫描前、扫描超时和 TF 不可用时发布零速度。

A* 位于 `NeuPANCPP/ros/astar_global_node.cc`，可以通过 `ros2 run neupan_cpp astar_global_node` 使用。RViz 位于 `NeuPANCPP/ros/rviz/neupan.rviz`，使用 2D Goal Pose 向 `/goal_pose` 发目标。

验证结束后，可使用对应的 C++ 模型部署。已有 Python 和 C++ 控制节点切换时，先停止当前控制节点再启动下一节点。
