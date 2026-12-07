#!/usr/bin/env bash
# Build and run PX4 SITL (built-in SIH quadcopter simulator) in the official PX4 Docker image.
#   tools/px4_sitl.sh build   # clone PX4 v1.15.4 into $PX4_DIR (default ~/px4) and build it
#   tools/px4_sitl.sh start   # start PX4 in the background (container "swarmnet-px4")
#   tools/px4_sitl.sh stop
# Then: python -m swarmnet.sim.px4_run --listen 127.0.0.1:14540
set -euo pipefail
PX4_DIR="${PX4_DIR:-$HOME/px4}"
IMAGE="px4io/px4-dev-base-jammy:latest"
SRC="$PX4_DIR/PX4-Autopilot"
run() { docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -e CCACHE_DIR=/tmp/ccache -v "$SRC:/src" -w /src "$IMAGE" "$@"; }

case "${1:-}" in
  build)
    mkdir -p "$PX4_DIR"
    docker pull "$IMAGE"
    [ -d "$SRC" ] || git clone --depth 1 --branch v1.15.4 --recurse-submodules --shallow-submodules \
        https://github.com/PX4/PX4-Autopilot.git "$SRC"
    # shallow clones lack NuttX tags, which PX4's version script expects (string only)
    git -C "$SRC/platforms/nuttx/NuttX/nuttx" tag -f nuttx-11.0.0 >/dev/null
    run bash -lc 'git config --global --add safe.directory "*"; make px4_sitl_default -j"$(nproc)"'
    ;;
  start)
    docker rm -f swarmnet-px4 >/dev/null 2>&1 || true
    docker run -d --name swarmnet-px4 --network host -u "$(id -u):$(id -g)" -e HOME=/tmp \
      -e PX4_SYS_AUTOSTART=10040 -e PX4_SIM_MODEL=sihsim_quadx \
      -v "$SRC:/src" -w /src/build/px4_sitl_default "$IMAGE" bash -lc './bin/px4 -d ./etc' >/dev/null
    echo "PX4 SITL starting (docker logs -f swarmnet-px4); MAVLink to udp://127.0.0.1:14540"
    ;;
  stop)
    docker rm -f swarmnet-px4 >/dev/null && echo stopped
    ;;
  *) echo "usage: $0 build|start|stop" >&2; exit 2 ;;
esac
