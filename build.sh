#!/usr/bin/env bash
# 自适应构建脚本。
#
# 按脚本自身位置推导源码根目录，因此仓库 clone 到哪里都能直接运行，
# 不需要在命令里写死 /home/ros/lib/... 之类的绝对路径。
#
# 用法：
#   ./build.sh                      # Release 构建 NeuPANCPP 与 neupan_python_ros
#   ./build.sh --clean              # 先删除上次的构建/安装产物再构建
#   NEUPAN_WORK=/some/dir ./build.sh   # 自定义构建/安装输出目录
#   ROS_DISTRO=foxy ./build.sh      # 覆盖 ROS 发行版（默认 humble）
#
# 依赖：支持 C++20 的编译器、CMake、Eigen 3.4、yaml-cpp、Abseil、
#       OSQP 及与之版本匹配的 OsqpEigen（需带 CMake 配置）。
set -eo pipefail

# 1. 仓库根 = 本脚本所在目录。set -u 会在 source ROS 时误报，故不使用。
NEUPAN_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export NEUPAN_ROOT

# 2. 构建/安装输出默认落在仓库内的临时工作区（已在 .gitignore 中忽略）。
NEUPAN_WORK="${NEUPAN_WORK:-$NEUPAN_ROOT/neupan_burger_ws/retained}"
export NEUPAN_WORK

# 3. 解析本脚本自己的选项，其余参数透传给 colcon build。
CLEAN=0
EXTRA_ARGS=()
for arg in "$@"; do
  case "$arg" in
    --clean) CLEAN=1 ;;
    *) EXTRA_ARGS+=("$arg") ;;
  esac
done

# 4. 载入 ROS 2 环境。ROS 的 setup.bash 与 set -u 不兼容，这里不启用 -u。
ROS_DISTRO="${ROS_DISTRO:-humble}"
if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  echo "错误：找不到 /opt/ros/${ROS_DISTRO}/setup.bash，可用 ROS_DISTRO 指定发行版。" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [[ "$CLEAN" -eq 1 ]]; then
  echo "清理 $NEUPAN_WORK （build/install/log）"
  rm -rf "$NEUPAN_WORK/build" "$NEUPAN_WORK/install" "$NEUPAN_WORK/log"
fi
mkdir -p "$NEUPAN_WORK"

# 5. 构建两个包。--base-paths 使用相对仓库根推导出的绝对路径。
colcon --log-base "$NEUPAN_WORK/log" build \
  --base-paths "$NEUPAN_ROOT/NeuPANCPP" "$NEUPAN_ROOT/neupan_python_ros" \
  --build-base "$NEUPAN_WORK/build" \
  --install-base "$NEUPAN_WORK/install" \
  "${EXTRA_ARGS[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo
echo "构建完成。在新终端使用前执行："
echo "  source \"$NEUPAN_WORK/install/setup.bash\""
echo "或直接载入完整运行环境："
echo "  source \"$NEUPAN_ROOT/setup_env.sh\""
