#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_dir"
mkdir -p videos

stamp="$(date +%Y%m%d_%H%M%S)"
output="${1:-videos/raw_${stamp}.mjpeg}"

echo "原始摄像头 MJPEG 录制（无预览，避免与 LXDE/x11vnc 的 DRM/Qt preview 冲突）"
echo "录制文件: $output"
echo "需要边看边录时请按 Ctrl+C 后改用 ./tools/run_live_record.sh。"
echo "结束后可转换: ./build/mjpeg_to_avi '$output' '${output%.mjpeg}.avi'"

# 不要再同时运行 build/app 或第二个摄像头程序。
exec rpicam-vid -n -t 0 --width 640 --height 480 --framerate 30 \
  --codec mjpeg -o "$output"
