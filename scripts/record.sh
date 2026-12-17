#!/bin/bash

set -e

usage() {
  echo "Usage: $0 [-h|--help] [output_path]"
  echo "  output_path  Bag output directory (default: <workspace>/records/<YYYYmmdd_HH:MM:SS>)"
}

if [ "$#" -gt 1 ]; then
  usage >&2
  exit 1
fi

case "$1" in
  -h|--help) usage; exit 0 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$SCRIPT_DIR/../"
OUTPUT="${1:-$ROOT_DIR/records/$(date +%Y%m%d_%H:%M:%S)}"
mkdir -p "$(dirname "$OUTPUT")"

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
source /opt/ros/$(ls /opt/ros | sort -V | tail -n 1)/setup.bash 
source "$ROOT_DIR/install/setup.bash"

trap true INT
ros2 bag record \
  -o "$OUTPUT" \
  --topics \
  /flightgear/image/compressed \
  /flightgear/groundtruth/camera_info \
  /flightgear/groundtruth/delay \
  /fmu/out/vehicle_angular_velocity \
  /fmu/out/vehicle_angular_velocity_groundtruth \
  /fmu/out/vehicle_attitude \
  /fmu/out/vehicle_attitude_groundtruth \
  /fmu/out/vehicle_global_position \
  /fmu/out/vehicle_global_position_groundtruth \
  /fmu/out/vehicle_local_position \
  /fmu/out/vehicle_local_position_groundtruth \
  /fmu/out/vehicle_status \
  /mavlink_bridge/attitude \
  /mavlink_bridge/global_position \
  /mavlink_bridge/local_position \
  /mavlink_bridge/status

python3 "$SCRIPT_DIR/bag_video.py" "$OUTPUT"
