#!/usr/bin/env bash
# 把 robomini_aim 功能包装入官方 robomini_sim 工作区并构建（Ubuntu 24.04 + ROS 2 Jazzy）。
#
# 用法：
#   bash install_into_official.sh <robomini_sim 仓库根目录> [--full-build]
#
# 默认只增量构建 robomini_aim（要求官方仓库已按 README 完成过一次 scripts/build.sh）；
# 加 --full-build 则调用官方 scripts/build.sh 全量构建（Gazebo 插件 + 全部 ROS 包）。
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "用法: bash $0 <robomini_sim 仓库根目录> [--full-build]" >&2
  exit 2
fi

SIM_ROOT="$(cd "$1" && pwd)"
FULL_BUILD=0
if [[ "${2:-}" == "--full-build" ]]; then FULL_BUILD=1; fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_SRC="$SCRIPT_DIR/../ros2_ws/src/robomini_aim"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

if [[ ! -d "$SIM_ROOT/ros2_ws/src" ]]; then
  echo "[错误] 未找到 $SIM_ROOT/ros2_ws/src，请确认参数是 robomini_sim 仓库根目录" >&2
  exit 1
fi
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "[错误] 未找到 $ROS_SETUP，请先安装 ROS 2 Jazzy" >&2
  exit 1
fi

echo "[install] 复制 robomini_aim -> $SIM_ROOT/ros2_ws/src/robomini_aim"
rm -rf "$SIM_ROOT/ros2_ws/src/robomini_aim"
cp -r "$PKG_SRC" "$SIM_ROOT/ros2_ws/src/robomini_aim"

set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u

if [[ "$FULL_BUILD" == "1" ]]; then
  echo "[install] 全量构建（官方 scripts/build.sh）"
  bash "$SIM_ROOT/scripts/build.sh"
else
  echo "[install] 增量构建 robomini_aim"
  cd "$SIM_ROOT/ros2_ws"
  colcon build --symlink-install --packages-select robomini_aim
fi

cat <<EOF

[完成] 构建成功。下一步：
  source $ROS_SETUP
  source $SIM_ROOT/ros2_ws/install/setup.bash
  ros2 launch robomini_aim aim.launch.py side:=blue gui:=true viewer_headless:=false

或者直接使用运行脚本（自动建证据目录、录像与调试日志）：
  bash $SCRIPT_DIR/run_real_gazebo.sh --sim-root $SIM_ROOT --side blue --gui --window --evidence
EOF

