# CPU-only build/test image for the portable core and host SIL (no ROS).
# Status: IMPLEMENTED_NOT_RUN — not built on the development host. The portable core was verified
# with GCC 13 in the ROS 2 Jazzy dev image instead (same Ubuntu 24.04 base).
# ubuntu:24.04, digest resolved 2026-11-28.
FROM ubuntu@sha256:562111b88caa79c71391c0c4d3c2114a7d5c35915c20561fd893cb1e07929e6b
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential clang clang-format clang-tidy git python3 python3-venv python3-pip \
      python3-numpy python3-matplotlib python3-pil ca-certificates \
    && rm -rf /var/lib/apt/lists/*
# The base image already has user `ubuntu` with UID 1000 (useradd --uid 1000 would fail).
RUN install -d -o ubuntu -g ubuntu /opt/robosystemops
USER ubuntu
WORKDIR /opt/robosystemops
COPY --chown=ubuntu:ubuntu . .
RUN python3 -m venv --system-site-packages .venv \
    && .venv/bin/pip install -q -e ".[dev]" "cmake==3.31.6" "ninja==1.11.1.4"
ENV CMAKE_BUILD_PARALLEL_LEVEL=2
CMD [".venv/bin/robosystemops", "build", "--preset", "host-release", "--test"]
