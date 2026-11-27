#!/usr/bin/env bash
# 载入本仓库的运行环境，供仿真与部署的每个终端使用。
#
# 按脚本自身位置推导仓库根，可在任意目录 source，无需填写绝对路径：
#   source /任意路径/NeuPAN-robot/setup_env.sh
#
# 载入内容：
#   - NEUPAN_ROOT：仓库根目录
#   - NEUPAN_WORK：构建/安装工作区（默认仓库内 neupan_burger_ws/retained）
#   - ROS 2 环境（默认 humble，可用 ROS_DISTRO 覆盖）
#   - 工作区 install/setup.bash（若已 build）
#
# 必须用 source 执行，变量才会留在当前 shell。

_REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export NEUPAN_ROOT="$_REPO_ROOT"
export NEUPAN_WORK="${NEUPAN_WORK:-$NEUPAN_ROOT/neupan_burger_ws/retained}"

_ROS_DISTRO="${ROS_DISTRO:-humble}"
if [[ -f "/opt/ros/${_ROS_DISTRO}/setup.bash" ]]; then
  # shellcheck disable=SC1090
  source "/opt/ros/${_ROS_DISTRO}/setup.bash"
else
  echo "警告：找不到 /opt/ros/${_ROS_DISTRO}/setup.bash，可用 ROS_DISTRO 指定发行版。" >&2
fi

# 若 OsqpEigen 以源码方式装在 /usr/local（默认），把它放到库搜索路径最前：
# 既让加载器找到 libOsqpEigen，也避免被 ROS 自带 libosqp(osqp-vendor) 抢先加载
# 造成版本/ABI 不匹配。已存在则不重复添加。
if ls /usr/local/lib/libOsqpEigen.so* >/dev/null 2>&1; then
  case ":${LD_LIBRARY_PATH:-}:" in
    *":/usr/local/lib:"*) ;;
    *) export LD_LIBRARY_PATH="/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
  esac
fi

if [[ -f "$NEUPAN_WORK/install/setup.bash" ]]; then
  # shellcheck disable=SC1090
  source "$NEUPAN_WORK/install/setup.bash"
else
  echo "提示：$NEUPAN_WORK/install/setup.bash 不存在，请先运行 ./build.sh。" >&2
fi

unset _REPO_ROOT _ROS_DISTRO
