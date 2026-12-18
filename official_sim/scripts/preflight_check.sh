#!/usr/bin/env bash
# 真实 Gazebo 运行前环境自检（Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic）。
#
# 用法：
#   bash preflight_check.sh [--sim-root <robomini_sim 仓库>] [--topics]
#
# --topics 会在官方仿真已启动时检查 /camera/image_raw 频率与 /gimbal_to_vision 数据。
set -u

SIM_ROOT=""
CHECK_TOPICS=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim-root) SIM_ROOT="$2"; shift 2 ;;
    --topics) CHECK_TOPICS=1; shift ;;
    -h|--help) sed -n '1,10p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

PASS=0
WARN=0
FAIL=0
ok()   { PASS=$((PASS + 1)); echo "[ OK ] $*"; }
warn() { WARN=$((WARN + 1)); echo "[WARN] $*"; }
fail() { FAIL=$((FAIL + 1)); echo "[FAIL] $*"; }
info() { echo "[INFO] $*"; }

echo "========== RoboMini 真实 Gazebo 预检 =========="

# 1. 操作系统
if [[ -r /etc/os-release ]]; then
  # shellcheck disable=SC1091
  . /etc/os-release
  if [[ "${ID:-}" == "ubuntu" && "${VERSION_ID:-}" == "24.04" ]]; then
    ok "系统: Ubuntu $VERSION_ID"
  else
    warn "系统: ${PRETTY_NAME:-unknown}（官方要求 Ubuntu 24.04）"
  fi
else
  fail "无法读取 /etc/os-release"
fi

# 2. ROS 2 Jazzy
ROS_SETUP="/opt/ros/jazzy/setup.bash"
if [[ -f "$ROS_SETUP" ]]; then
  ok "ROS 2 Jazzy: $ROS_SETUP"
else
  fail "未找到 ROS 2 Jazzy ($ROS_SETUP)。请先按官方说明安装 ROS 2 Jazzy。"
fi

# 3. Gazebo Harmonic
# 先加载 ROS 2 环境，让 ros_gz vendor 自带的 gz 进入 PATH
if [[ -f "$ROS_SETUP" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  set -u
fi
if command -v gz >/dev/null 2>&1; then
  GZ_VER="$(timeout 5 gz sim --versions 2>/dev/null | head -n 1 || true)"
  ok "Gazebo CLI: $(command -v gz)（版本: ${GZ_VER:-未知}）"
else
  fail "未找到 gz 命令（Gazebo Harmonic 未安装或未加入 PATH）"
fi
if command -v dpkg >/dev/null 2>&1; then
  if dpkg -l 2>/dev/null | grep -qE 'gz-harmonic|ros-jazzy-ros-gz'; then
    info "检测到 Gazebo Harmonic / ros_gz 相关包"
  else
    warn "未通过 dpkg 检测到 gz-harmonic 或 ros-jazzy-ros-gz，请确认 Gazebo Harmonic 安装方式"
  fi
fi

# 4. 官方 robomini_sim 仓库
if [[ -z "$SIM_ROOT" ]]; then
  for cand in "$HOME/robomini_sim" "$HOME/robomini-sim" "$PWD/robomini_sim"; do
    if [[ -d "$cand/ros2_ws/src/robomini_sim" || ( -d "$cand/ros2_ws/src" && -f "$cand/scripts/build.sh" ) ]]; then
      SIM_ROOT="$cand"
      break
    fi
  done
fi
if [[ -z "$SIM_ROOT" && -d "$PWD/ros2_ws/src" && -f "$PWD/scripts/build.sh" ]]; then
  SIM_ROOT="$PWD"
fi
if [[ -n "$SIM_ROOT" && -d "$SIM_ROOT/ros2_ws/src" ]]; then
  SIM_ROOT="$(cd "$SIM_ROOT" && pwd)"
  ok "官方仓库: $SIM_ROOT"
else
  fail "未找到 robomini_sim 仓库（用 --sim-root 指定，例如 --sim-root ~/robomini_sim）"
fi

# 5. 构建产物与 ROS 包
if [[ -n "$SIM_ROOT" && -f "$SIM_ROOT/ros2_ws/install/setup.bash" ]]; then
  ok "构建产物: $SIM_ROOT/ros2_ws/install/setup.bash"
else
  fail "尚未构建或未找到 ros2_ws/install/setup.bash。先运行 scripts/build.sh，再运行 install_into_official.sh"
fi

if [[ -n "$SIM_ROOT" && -f "$SIM_ROOT/ros2_ws/install/setup.bash" && -f "$ROS_SETUP" ]]; then
  set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  # shellcheck disable=SC1090
  source "$SIM_ROOT/ros2_ws/install/setup.bash"
  set -u
  if command -v ros2 >/dev/null 2>&1; then
    for pkg in robomini_sim robomini_interfaces robomini_aim; do
      if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        ok "ROS 2 包: $pkg"
      else
        fail "ROS 2 包未找到: $pkg（检查是否已构建，或是否已复制 robomini_aim）"
      fi
    done
    EXES="$(ros2 pkg executables robomini_aim 2>/dev/null || true)"
    if echo "$EXES" | grep -q 'robomini_aim aim_node' && echo "$EXES" | grep -q 'robomini_aim camera_viewer'; then
      ok "可执行节点: aim_node、camera_viewer"
    else
      warn "robomini_aim 可执行文件不完整: ${EXES:-<空>}"
    fi
    PKG_PREFIX="$(ros2 pkg prefix robomini_aim 2>/dev/null || true)"
    if [[ -n "$PKG_PREFIX" ]]; then
      LAUNCH_FILE="$PKG_PREFIX/share/robomini_aim/launch/aim.launch.py"
      if [[ -f "$LAUNCH_FILE" ]]; then
        ok "launch 文件: $LAUNCH_FILE"
      else
        warn "未找到 launch 文件: $LAUNCH_FILE（重新运行 install_into_official.sh）"
      fi
    fi
  else
    fail "source 后仍未找到 ros2 命令"
  fi
fi

# 6. Python 依赖
if command -v python3 >/dev/null 2>&1; then
  if python3 -c 'import numpy, cv2' >/dev/null 2>&1; then
    ok "Python 依赖: numpy、cv2"
  else
    fail "缺少 numpy / opencv-python（可 pip3 install numpy opencv-python，或 sudo apt install python3-numpy python3-opencv）"
  fi
  if python3 -c 'import PIL' >/dev/null 2>&1; then
    ok "Pillow: 已安装（中文标注可用）"
  else
    warn "Pillow 未安装（camera_viewer 会退回英文 OpenCV 文本，可 pip3 install pillow）"
  fi
else
  fail "未找到 python3"
fi

# 7. 显示与 GPU
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
  ok "图形会话: DISPLAY=${DISPLAY:-} WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-}"
else
  warn "未检测到图形会话（无头运行没问题；要开窗口请在 Ubuntu 桌面终端中运行）"
fi
if command -v nvidia-smi >/dev/null 2>&1; then
  GPU_NAME="$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -n 1 || true)"
  info "NVIDIA GPU: ${GPU_NAME:-未知}"
else
  info "未检测到 nvidia-smi（Gazebo 可用 CPU 渲染 render_backend:=cpu）"
fi

# 8. 可选：话题检查（需要官方仿真已经在另一个终端运行）
if [[ "$CHECK_TOPICS" == "1" ]]; then
  if ! command -v ros2 >/dev/null 2>&1; then
    fail "无法检查话题: ros2 不可用"
  else
    TOPICS="$(ros2 topic list 2>/dev/null || true)"
    for topic in /camera/image_raw /gimbal_to_vision /rune/hit; do
      if echo "$TOPICS" | grep -qx "$topic"; then
        ok "话题存在: $topic"
      else
        fail "话题缺失: $topic（确认官方仿真已启动）"
      fi
    done
    if echo "$TOPICS" | grep -qx /camera/image_raw; then
      TMP_HZ="$(mktemp)"
      timeout 7 ros2 topic hz /camera/image_raw > "$TMP_HZ" 2>&1 || true
      HZ_LINE="$(grep -m1 'average rate' "$TMP_HZ" || true)"
      if [[ -n "$HZ_LINE" ]]; then
        ok "相机频率: $HZ_LINE"
      else
        warn "7 s 内未测到 /camera/image_raw 频率（仿真可能尚未出图）"
      fi
      rm -f "$TMP_HZ"
    fi
    if echo "$TOPICS" | grep -qx /gimbal_to_vision; then
      if timeout 5 ros2 topic echo /gimbal_to_vision --once >/dev/null 2>&1; then
        ok "/gimbal_to_vision 有数据"
      else
        warn "/gimbal_to_vision 短时间内无数据"
      fi
    fi
  fi
fi

echo "========== 汇总: OK=$PASS WARN=$WARN FAIL=$FAIL =========="
if [[ "$FAIL" -gt 0 ]]; then
  echo "存在必须修复的问题，修复后再运行 run_real_gazebo.sh。"
  exit 1
fi
echo "环境检查通过。下一步:"
echo "  bash official_sim/scripts/run_real_gazebo.sh --sim-root \"$SIM_ROOT\" --side blue --gui --window --evidence --seconds 120"
exit 0

