# HyperGraph ROS (IROS 2025), with ROS 1 Noetic and ROS 2 Foxy for comparison.
#
# Build:
#   docker build -t hypergraph-ros:demo .
# Run the repository's tests and one repeat of the paper's latency benchmark
# (Figs. 8, 9, 11; about 16 minutes, CPU only, use an idle machine):
#   docker run --rm --shm-size=1g hypergraph-ros:demo
# A shorter version, with 20 messages per size instead of 100 (about 5 minutes):
#   docker run --rm --shm-size=1g -e COUNT=20 hypergraph-ros:demo
# The exit code tells only if the working parts work; the criteria are printed.
# Options: -e STRICT=1 (exit code 0 only if all criteria pass), -e REPEATS=3,
#   -e COUNT=100, -e PERIOD_MS=100, and -v <dir>:/out -e DEMO_OUT=/out to keep
#   the CSV files.
# All upstream tests, including the one that binds 192.168.10.4:
#   docker network create --internal --subnet 192.168.10.0/24 tros_net
#   docker run --rm --network tros_net --ip 192.168.10.4 \
#     hypergraph-ros:demo docker/run_tests.sh
# Cross-device test over an emulated link (Fig. 10): docker/run_cross_device.sh
FROM ros:foxy-ros1-bridge-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# README 3.1, plus the ROS 1 nodelet package for the comparison and iproute2
# for the emulated link
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake curl iproute2 pkg-config \
      libgtest-dev libyaml-cpp-dev libeigen3-dev protobuf-compiler \
      libprotobuf-dev libzmq3-dev doxygen \
      ros-noetic-nodelet ros-noetic-roscpp ros-noetic-std-msgs \
      ros-noetic-rosmaster ros-noetic-roslaunch \
      ros-foxy-rclcpp ros-foxy-std-msgs \
    && rm -rf /var/lib/apt/lists/*

# CMakeLists.txt asks for glog 0.6.0 (Ubuntu 20.04 has 0.4.0), oneTBB (README
# 3.2 gives no version; data_graph.h uses tbb::detail::d1::concurrency, which
# moved to namespace d2 in 2022.0, so take the last 2021 release) and zmqpp in
# /usr/local/lib (missing from the README)
ARG GLOG_VERSION=0.6.0
ARG TBB_VERSION=2021.13.0
ARG ZMQPP_COMMIT=ba4230d5d03d29ced9ca788e3bd1095477db08ae
ARG JOBS=2
RUN mkdir -p /tmp/deps && cd /tmp/deps \
    && curl -fsSL --retry 5 "https://github.com/google/glog/archive/refs/tags/v${GLOG_VERSION}.tar.gz" | tar xz \
    && cmake -S "glog-${GLOG_VERSION}" -B glog-build -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF -DWITH_GFLAGS=OFF \
    && cmake --build glog-build -j "${JOBS}" --target install \
    && curl -fsSL --retry 5 "https://github.com/uxlfoundation/oneTBB/archive/refs/tags/v${TBB_VERSION}.tar.gz" | tar xz \
    && cmake -S "oneTBB-${TBB_VERSION}" -B tbb-build -DCMAKE_BUILD_TYPE=Release -DTBB_TEST=OFF \
    && cmake --build tbb-build -j "${JOBS}" --target install \
    && curl -fsSL --retry 5 "https://github.com/zeromq/zmqpp/archive/${ZMQPP_COMMIT}.tar.gz" | tar xz \
    && make -C "zmqpp-${ZMQPP_COMMIT}" -j "${JOBS}" library \
    && make -C "zmqpp-${ZMQPP_COMMIT}" install \
    && ldconfig && rm -rf /tmp/deps

# The repository, built and installed as in README 3.3
WORKDIR /opt/hyper_graph_ros
COPY CMakeLists.txt ./
COPY include include
COPY src src
COPY tests tests
COPY mock mock
RUN mkdir build && cd build && cmake .. && make -j "${JOBS}" && make install && ldconfig

# The benchmark: the paper's own benchmark code is not in the repository
COPY docker/bench docker/bench
RUN cmake -S docker/bench/tros -B /tmp/b0 && cmake --build /tmp/b0 --target install \
    && (source /opt/ros/noetic/setup.bash \
        && cmake -S docker/bench/ros1 -B /tmp/b1 -DCMAKE_INSTALL_PREFIX=/usr/local \
        && cmake --build /tmp/b1 --target install) \
    && (source /opt/ros/foxy/setup.bash \
        && cmake -S docker/bench/ros2 -B /tmp/b2 -DCMAKE_INSTALL_PREFIX=/usr/local \
        && cmake --build /tmp/b2 --target install) \
    && rm -rf /tmp/b0 /tmp/b1 /tmp/b2
COPY docker/*.sh docker/*.py docker/

# The upstream build has coverage counters (.gcda) that are written on exit
RUN useradd -m demo && chown -R demo /opt/hyper_graph_ros/build
USER demo
ENTRYPOINT []
CMD ["docker/run_demo.sh"]
