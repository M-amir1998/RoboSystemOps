# CPU-only build/test image for the portable core and host SIL (no ROS).
# Status: IMPLEMENTED_NOT_RUN — not built on the development host (Docker engine stopped and the
# disk below its reserve). Pin the base image by digest before using it for a release.
FROM ubuntu:24.04
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential clang clang-format clang-tidy git python3 python3-venv python3-pip \
      python3-numpy python3-matplotlib python3-pil ca-certificates \
    && rm -rf /var/lib/apt/lists/*
RUN useradd --create-home --uid 1000 rso && install -d -o rso -g rso /opt/robosystemops
USER rso
WORKDIR /opt/robosystemops
COPY --chown=rso:rso . .
RUN python3 -m venv --system-site-packages .venv \
    && .venv/bin/pip install -q -e ".[dev]" "cmake==3.31.6" "ninja==1.11.1.4"
ENV CMAKE_BUILD_PARALLEL_LEVEL=2
CMD [".venv/bin/robosystemops", "build", "--preset", "host-release", "--test"]
