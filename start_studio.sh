#!/usr/bin/env bash
# Default starts only the local web UI and inference, without ROS or devices.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
root="$(pwd -P)"
hmi="$root/src/system/robot_hmi"
if (( $# > 1 )); then echo "用法  bash start_studio.sh [--offline|--ros]" >&2; exit 2; fi
mode=${1:---offline}
case "$mode" in
  --ros|--offline) ;;
  *) echo "用法  bash start_studio.sh [--offline|--ros]" >&2; exit 2 ;;
esac
python=/usr/bin/python3
if [[ -d runtime || -e DELIVERY.sha256 ]]; then
  python="$root/runtime/vision-runtime-gpu/bin/python"
  if [[ ! -x "$python" || ! -r runtime/rebarpose/approved.sha256 ]]; then
    echo '交付目录不完整或没有执行权限。请复制到 Linux 磁盘并核对交付清单。' >&2
    exit 1
  fi
  unset G_ROBOT_REBARPOSE G_ROBOT_VISION_PYTHON G_ROBOT_MODELS
fi
if [[ "$mode" == --ros ]]; then
  exec /bin/bash "$hmi/studio.sh"
fi
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
exec "$python" -EsB "$hmi/studio_bridge.py" --offline
