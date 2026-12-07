#!/usr/bin/env bash
# PX4 SITL + Gazebo (Garden, headless) with the SwarmNet terrain world and a downward-camera x500.
#   tools/gz_sitl.sh build   # PX4 with the Gazebo bridge, in px4io/px4-dev-simulation-jammy (~5.6 GB image)
#   tools/gz_sitl.sh start   # world + PX4 + sensor forwarder in container "swarmnet-gz"
#   tools/gz_sitl.sh stop
# Then: python -m swarmnet.sim.px4_run --gazebo --listen 127.0.0.1:14540
set -euo pipefail
PX4_DIR="${PX4_DIR:-$HOME/px4}"
SRC="$PX4_DIR/PX4-Autopilot"
IMAGE="px4io/px4-dev-simulation-jammy:latest"
REPO="$(cd "$(dirname "$0")/.." && pwd)"
GZ_OUT="$REPO/out/gz"

case "${1:-}" in
  build)
    docker pull "$IMAGE"
    [ -d "$SRC" ] || git clone --depth 1 --branch v1.15.4 --recurse-submodules --shallow-submodules \
        https://github.com/PX4/PX4-Autopilot.git "$SRC"
    git -C "$SRC/platforms/nuttx/NuttX/nuttx" tag -f nuttx-11.0.0 >/dev/null
    rm -rf "$SRC/build/px4_sitl_default"  # a build from the base image lacks the Gazebo bridge
    docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -e CCACHE_DIR=/tmp/ccache -v "$SRC:/src" -w /src "$IMAGE" \
      bash -lc 'git config --global --add safe.directory "*"; make px4_sitl_default -j"$(nproc)"'
    ;;
  start)
    (cd "$REPO" && .venv/bin/python -m swarmnet.sim.gz_world "$GZ_OUT" >/dev/null)
    docker rm -f swarmnet-gz >/dev/null 2>&1 || true
    # GZ_PARTITION: gz-transport otherwise derives it from the user name, which does not exist for
    # our uid inside the container, and the processes stop finding each other.
    docker run -d --name swarmnet-gz --network host -u "$(id -u):$(id -g)" -e HOME=/tmp -e GZ_PARTITION=swarmnet \
      -v "$SRC:/src" -v "$GZ_OUT:/gz:ro" -v "$REPO/tools:/swarmnet-tools:ro" "$IMAGE" bash -lc '
        export GZ_SIM_RESOURCE_PATH=/gz/models:/src/Tools/simulation/gz/models
        gz sim -r -s --headless-rendering /gz/worlds/swarmnet.sdf > /tmp/gz.log 2>&1 &
        until gz topic -l 2>/dev/null | grep -q "/world/swarmnet/clock"; do sleep 1; done
        cd /src/build/px4_sitl_default
        PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_swarmnet_x500_down PX4_GZ_WORLD=swarmnet \
          ./bin/px4 -d ./etc > /tmp/px4.log 2>&1 &
        until gz topic -l 2>/dev/null | grep -q "/swarmnet/odometry"; do sleep 1; done
        python3 /swarmnet-tools/gz_forward.py --to 127.0.0.1:14600 > /tmp/forward.log 2>&1 &
        wait' >/dev/null
    echo "PX4 + Gazebo starting in container swarmnet-gz (docker exec swarmnet-gz tail -f /tmp/px4.log)"
    ;;
  stop)
    docker rm -f swarmnet-gz >/dev/null && echo stopped
    ;;
  *) echo "usage: $0 build|start|stop" >&2; exit 2 ;;
esac
