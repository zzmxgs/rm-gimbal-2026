#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_dir"
mkdir -p videos

stamp="$(date +%Y%m%d_%H%M%S)"
output="${1:-videos/annotated_${stamp}.avi}"

export DISPLAY="${DISPLAY:-:0}"
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"

echo "VNC 桌面: $(hostname).local:5900（显示 DISPLAY=$DISPLAY）"
echo "实时识别窗口和录制同时进行；按 Ctrl+C 正常停止并写完 AVI。"

GIMBAL_RECORD_ANNOTATED="$output" \
GIMBAL_RECORD_FPS="${GIMBAL_RECORD_FPS:-20}" \
exec ./build/app
