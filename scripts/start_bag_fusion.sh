#!/usr/bin/env bash
set -eo pipefail

ROOT="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/.." && pwd)"
needs_ros=true
for arg in "$@"; do
  case "$arg" in
    --print-config|--help|-h) needs_ros=false ;;
  esac
done
if [[ "$needs_ros" == true ]]; then
  ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
  if [[ ! -f "$ROS_SETUP" || ! -f "$ROOT/install/setup.bash" ]]; then
    echo "找不到 ROS 或工作区安装环境，请先编译: $ROOT" >&2
    exit 1
  fi
  source "$ROS_SETUP"
  source "$ROOT/install/setup.bash"
fi
export PYTHONPATH="$ROOT/src/gnss_ins_sim${PYTHONPATH:+:$PYTHONPATH}"
exec python3 "$ROOT/scripts/start_bag_fusion.py" "$@"
