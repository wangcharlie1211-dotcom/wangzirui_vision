#!/usr/bin/env bash
# 在独立终端内运行。这里不停止旧节点，不改 shell 配置，不覆盖原工作空间。
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
if pgrep -x gzserver >/dev/null; then
  echo '已存在 gzserver。保留截图后，先在原来的启动终端按 Ctrl+C，再重试。'
  exit 1
fi
mode="${1:-preview}"
case "$mode" in
  preview) drive=false; preset=random ;;
  drive) drive=true; preset=random ;;
  absent) drive=true; preset=absent ;;
  *) echo '用法: bash demo.sh [preview|drive|absent] [seed]'; exit 2 ;;
esac
seed="${2:-}"
if [[ -n "$seed" && ! "$seed" =~ ^[0-9]+$ ]]; then
   echo '种子请使用非负整数。'; exit 2
fi
python3 -c 'import cv2, numpy, cv_bridge, rclpy, tf2_ros'
colcon build --packages-select rc2027_exam --symlink-install
source install/local_setup.bash
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export OPENBLAS_NUM_THREADS=1
export PYTHONUNBUFFERED=1
mkdir -p runs
label="${mode}_${seed:-random}_$(date +%Y%m%d_%H%M%S)"
echo "日志 runs/$label.log"
seed_arg=()
if [[ -n "$seed" ]]; then seed_arg+=("cube_seed:=$seed"); fi
ros2 launch rc2027_exam vision_demo.launch.py "drive:=$drive" "cube_preset:=$preset" "${seed_arg[@]}" 2>&1 | tee "runs/$label.log"
