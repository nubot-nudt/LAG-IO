# LAG-IO (IROS 2026): multi-IMU factor-graph state estimation for legged robots.
# CPU only; GTSAM 4.2, yaml-cpp and Abseil are built from ThirdParty/.
#
# Build:
#   docker build -t osrr/nubot-nudt__lag-io:demo .
# Demo (needs the authors' dataset extracted to <data>, layout data/2025xxxx/...):
#   docker run --rm -e NVIDIA_VISIBLE_DEVICES=void \
#     -v <data>:/opt/lag_io/data:ro -v <out>:/out \
#     osrr/nubot-nudt__lag-io:demo [sequence ...]
# Sequences: Parkinglots (default), "asphalt road", Grass, "Construction site", Offroad.
# Without the dataset mounted the container only runs `lag_io --help` plus a
# short synthetic smoke test and says so.
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG JOBS=3
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libboost-all-dev \
        python3 python3-numpy python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/lag_io
COPY CMakeLists.txt ./
COPY ThirdParty ThirdParty
COPY src src
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j"${JOBS}" --target lag_io \
    && strip build/lag_io

COPY config config
COPY scripts scripts
COPY docker/run_demo.sh docker/evaluate.py docker/make_synthetic.py docker/

RUN useradd -m -u 1000 lagio && mkdir -p /out data output \
    && chown lagio:lagio /out output config
USER lagio
ENV OUTPUT_DIR=/out
ENTRYPOINT ["/opt/lag_io/docker/run_demo.sh"]
CMD ["Parkinglots"]
