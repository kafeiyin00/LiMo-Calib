#!/usr/bin/env bash
# Headless LiMo-Calib demo (mirrors the README's three steps):
#   1. extract.launch  : bag -> rotlidar TXT  (motor_lidar_calib_node, as visualization.launch)
#   2. calib_demo.py   : TXT -> NPZ (convertTXT2NP.py), then pyCalib.Calib and
#                        pyCalib.Calib_reweight with the arguments of scripts/rotorlidar.py,
#                        plane-fit error before/after, prints "[demo] RESULT: PASS|FAIL".
# Env: DEMO_BAG [/data/a.bag]  DEMO_ROWS [500000]  DEMO_OUT [fresh temp dir]
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
set -u

BAG="${DEMO_BAG:-/data/a.bag}"
OUT="${DEMO_OUT:-$(mktemp -d)}"
mkdir -p "${OUT}"
export ROS_HOME="${OUT}/ros_home" ROS_LOG_DIR="${OUT}/ros_log" MPLBACKEND=Agg
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

if [[ ! -f "${BAG}" ]]; then
    echo "[demo] bag not found: ${BAG} (mount it with -v <data>:/data, see docker/fetch_data.sh)"
    echo "[demo] RESULT: FAIL"
    exit 1
fi

echo "[demo] step 1: extracting deskewed LiDAR+motor points from ${BAG}"
rosbag info "${BAG}" | sed -n '1,40p'
start=$(date +%s)
# roslaunch starts its own master; required="true" ends it when the node exits.
roslaunch -p "${ROSPORT:-11311}" "${SCRIPT_DIR}/extract.launch" bag:="${BAG}" out:="${OUT}/a.txt" \
    > "${OUT}/extract.log" 2>&1 || true
echo "[demo] extraction took $(( $(date +%s) - start )) s; $(grep -c 'validMeasures' "${OUT}/extract.log" || true) scans handled"
if [[ ! -s "${OUT}/a.txt" ]]; then
    tail -n 20 "${OUT}/extract.log"
    echo "[demo] RESULT: FAIL"
    exit 1
fi
wc -l "${OUT}/a.txt"

echo "[demo] step 2: calibration"
cd "${OUT}"
python3 -u "${SCRIPT_DIR}/calib_demo.py" "${OUT}/a.txt" "${OUT}"
