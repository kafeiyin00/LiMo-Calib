#!/usr/bin/env bash
# Download the LiMo-Calib sample bag (445 MB, public Google Drive link from the README).
# Usage: docker/fetch_data.sh <dir>   -> <dir>/a.bag
set -euo pipefail
DIR="${1:-data}"
ID="1rbo-CWAkS5xx5Cm7_qk3gq5FqfrQtN8j"
mkdir -p "${DIR}"
curl -fL -o "${DIR}/a.bag" "https://drive.usercontent.google.com/download?id=${ID}&export=download&confirm=t"
head -c 13 "${DIR}/a.bag" | grep -q '#ROSBAG V2.0' || { echo "download is not a ROS bag" >&2; exit 1; }
ls -l "${DIR}/a.bag"
