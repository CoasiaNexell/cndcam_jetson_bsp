# Dockerfile — cross build environment for build_camera.sh --cross
#
#   docker build -t cndcam-build .
#   docker run --rm -v $(pwd):/bsp cndcam-build ./build_camera.sh --cross
#
# Ubuntu 22.04 is what JetPack 6 runs, so its aarch64 cross gcc is the same
# 11.4.0 the Jetson's own gcc (and the kernel headers' .config) is.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    gcc-aarch64-linux-gnu \
    libc6-dev-arm64-cross \
    bc \
    device-tree-compiler \
    rsync \
    kmod \
    wget \
    ca-certificates \
    git \
    && rm -rf /var/lib/apt/lists/*

ENV CROSS_COMPILE=aarch64-linux-gnu-

# Build as a normal user so artifacts in the mounted tree are not root-owned.
ARG UID=1000
ARG GID=1000
RUN groupadd -g "${GID}" builder \
    && useradd -m -u "${UID}" -g "${GID}" -s /bin/bash builder \
    && mkdir -p /bsp \
    && chown "${UID}:${GID}" /bsp

USER builder
WORKDIR /bsp
