#!/usr/bin/env bash
# 在真实官方 Gazebo 仿真中一键启动：robomini_sim + aim_node + camera_viewer。
#
# 用法：
#   bash run_real_gazebo.sh --sim-root <robomini_sim 仓库> [选项]
#
# 选项：
#   --side blue|red       阵方（默认 blue）
#   --gui                 打开 Gazebo 界面（默认无头）
#   --render-backend M    Gazebo 渲染后端 auto|gpu|cpu（默认 auto）
#   --window              打开 OpenCV 实时画面窗口（需要 DISPLAY）
#   --evidence            在 ./real_run_<时间>/ 保存截图、位姿 JSON、开火调试与日志
#   --seconds N           运行约 N 秒后自动退出（默认 0=一直运行，Ctrl+C 停止）
#   --no-record           不录制 mp4（默认录到证据目录）
#   --video-fps N         录像回放帧率（默认 30；慢速 CPU 渲染可设 8~12 使回放接近真实速度）
#   --trace               记录逐帧自瞄遥测 aim_trace.jsonl（--evidence 时有效）
#   --no-viewer           不启动实时查看节点（只跑自瞄控制，CPU 最省）
#   --launch-sim false    仿真已在别处启动，只启动算法与查看节点
set -euo pipefail

SIM_ROOT="${ROBOMINI_SIM_ROOT:-}"
SIDE="blue"
GUI="false"
RENDER_BACKEND="auto"
WINDOW="false"
EVIDENCE="false"
SECONDS_TO_RUN=0
LAUNCH_SIM="true"
RECORD="true"
RUN_VIEWER="true"
VIEWER_STRIDE="${VIEWER_STRIDE:-2}"
VIDEO_FPS="30.0"
TRACE="false"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim-root) SIM_ROOT="$(cd "$2" && pwd)"; shift 2 ;;
    --side) SIDE="$2"; shift 2 ;;
    --gui) GUI="true"; shift ;;
    --render-backend) RENDER_BACKEND="$2"; shift 2 ;;
    --window) WINDOW="true"; shift ;;
    --evidence) EVIDENCE="true"; shift ;;
    --seconds) SECONDS_TO_RUN="$2"; shift 2 ;;
    --no-record) RECORD="false"; shift ;;
    --video-fps) VIDEO_FPS="$2"; shift 2 ;;
    --trace) TRACE="true"; shift ;;
    --no-viewer) RUN_VIEWER="false"; shift ;;
    --launch-sim) LAUNCH_SIM="$2"; shift 2 ;;
    -h|--help) sed -n '1,30p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

if [[ "$LAUNCH_SIM" == "true" ]]; then
  if [[ -z "$SIM_ROOT" || ! -d "$SIM_ROOT/ros2_ws" ]]; then
    echo "[错误] 请用 --sim-root <robomini_sim 仓库> 或设置 ROBOMINI_SIM_ROOT" >&2
    exit 1
  fi
fi

ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
if [[ -n "$SIM_ROOT" && -f "$SIM_ROOT/ros2_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1090
  source "$SIM_ROOT/ros2_ws/install/setup.bash"
fi
set -u

EXTRA_ARGS=()
if [[ "$EVIDENCE" == "true" ]]; then
  RUN_DIR="$(pwd)/real_run_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$RUN_DIR/snapshots" "$RUN_DIR/debug"
  EXTRA_ARGS+=(
    "snapshot_dir:=$RUN_DIR/snapshots"
    "save_json:=$RUN_DIR/latest_viewer.json"
    "debug_dir:=$RUN_DIR/debug"
    "debug_stride:=30"
    "video_fps:=$VIDEO_FPS"
  )
  if [[ "$TRACE" == "true" ]]; then
    EXTRA_ARGS+=("trace_path:=$RUN_DIR/aim_trace.jsonl")
  fi
  if [[ "$RECORD" == "true" ]]; then
    EXTRA_ARGS+=("output_video:=$RUN_DIR/viewer.mp4")
  fi
else
  if [[ "$RECORD" == "true" ]]; then
    EXTRA_ARGS+=("output_video:=./robomini_viewer.mp4")
  fi
fi

VIEWER_HEADLESS="true"
if [[ "$WINDOW" == "true" ]]; then VIEWER_HEADLESS="false"; fi
if [[ "$SECONDS_TO_RUN" -gt 0 ]]; then
  # 60 Hz 相机按 VIEWER_STRIDE 隔帧处理：N 秒约 60*N/STRIDE 个处理帧后退出
  EXTRA_ARGS+=("max_frames:=$((SECONDS_TO_RUN * 60 / VIEWER_STRIDE))")
fi

echo "[run] side=$SIDE gui=$GUI render=$RENDER_BACKEND window=$WINDOW viewer=$RUN_VIEWER launch_sim=$LAUNCH_SIM sim_root=$SIM_ROOT"
CMD=(ros2 launch robomini_aim aim.launch.py
  "side:=$SIDE" "gui:=$GUI" "render_backend:=$RENDER_BACKEND" "launch_sim:=$LAUNCH_SIM"
  "run_viewer:=$RUN_VIEWER" "viewer_headless:=$VIEWER_HEADLESS"
  "viewer_stride:=$VIEWER_STRIDE" "${EXTRA_ARGS[@]}")

if [[ "$EVIDENCE" == "true" ]]; then
  echo "[run] 证据目录: $RUN_DIR"
fi
RUN_DISPLAY=("${CMD[@]}")

# --seconds N：除限制查看节点帧数外，用 timeout 在 N 秒后向 ros2 launch 发 SIGINT，
# 让仿真、瞄准与查看节点一起正常退出（ros2 launch 本身不会因查看节点退出而结束）。
if [[ "$SECONDS_TO_RUN" -gt 0 ]]; then
  RUN_DISPLAY=(timeout --signal=INT --kill-after=10 "${SECONDS_TO_RUN}s" "${CMD[@]}")
fi

set +e
if [[ "$EVIDENCE" == "true" ]]; then
  "${RUN_DISPLAY[@]}" 2>&1 | tee "$RUN_DIR/run.log"
  RC="${PIPESTATUS[0]}"
else
  "${RUN_DISPLAY[@]}"
  RC=$?
fi
set -e
if [[ "$SECONDS_TO_RUN" -gt 0 && ( "$RC" -eq 124 || "$RC" -eq 130 ) ]]; then
  echo "[run] 已在约 ${SECONDS_TO_RUN}s 后退出（退出码 $RC）"
elif [[ "$RC" -ne 0 ]]; then
  exit "$RC"
fi

