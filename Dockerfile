# LiMo-Calib (IROS 2025) — LiDAR-motor extrinsic calibration, ROS Noetic + Ceres + pybind11.
#
# Build (from the repository root):
#   docker build -t osrr/kafeiyin00__limo-calib:demo .
#
# Data: the authors' 445 MB sample bag (Google Drive id 1rbo-CWAkS5xx5Cm7_qk3gq5FqfrQtN8j),
# fetched e.g. with
#   docker/fetch_data.sh <data>        # writes <data>/a.bag
#
# Run the headless demo (bag -> TXT/NPZ -> Calib + Calib_reweight -> plane-fit check):
#   mkdir -p <out> && chmod 777 <out>    # the container runs as uid 1000
#   docker run --rm -e DEMO_OUT=/out -v <data>:/data:ro -v <out>:/out osrr/kafeiyin00__limo-calib:demo
#   -> prints the calibrated roll/pitch/x/y, the per-voxel plane-fit error before/after and
#      "[demo] RESULT: PASS|FAIL". PCDs, normal histograms and logs land in /out
#      (DEMO_OUT, default: a fresh temporary directory).
#
# Options (environment): DEMO_BAG [/data/a.bag]  DEMO_ROWS [500000]  DEMO_OUT [mktemp -d]
#
# Upstream workflow inside the image (catkin workspace /catkin_ws, package motor_lidar_calib):
#   roslaunch motor_lidar_calib visualization.launch   (needs X11 for RViz; edit config/calib.yaml)
#   python3 scripts/rotorlidar.py                      (paths hard-coded to the authors' machine)

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates \
        libceres-dev libfmt-dev pybind11-dev python3-pybind11 \
        python3-numpy python3-matplotlib python3-seaborn \
        ros-noetic-tf-conversions ros-noetic-eigen-conversions \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-image-transport \
    && rm -rf /var/lib/apt/lists/*

# Sophus (header-only, templated SO3<T>/SE3<T> API used by src/pyCalib.cpp); not packaged for focal.
ARG SOPHUS_TAG=1.22.10
RUN git clone --depth 1 -b ${SOPHUS_TAG} https://github.com/strasdat/Sophus.git /tmp/Sophus \
    && cmake -S /tmp/Sophus -B /tmp/Sophus/build -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF \
    && cmake --install /tmp/Sophus/build && rm -rf /tmp/Sophus

# The CMakeLists includes ./../../devel/include, so the package must sit in <ws>/src/<pkg>.
COPY . /catkin_ws/src/LiMo-Calib
WORKDIR /catkin_ws
RUN . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 motor_lidar_calib_generate_messages_cpp \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 \
    && test -f devel/lib/pyCalib.so

RUN chmod +x src/LiMo-Calib/docker/demo/run_demo.bash src/LiMo-Calib/docker/fetch_data.sh \
    && useradd -m -u 1000 limo
USER limo

CMD ["/catkin_ws/src/LiMo-Calib/docker/demo/run_demo.bash"]
