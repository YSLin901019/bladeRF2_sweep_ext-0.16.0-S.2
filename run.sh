#!/bin/bash
# Run a command inside the project Docker image with bladeRF USB access.
#   ./run.sh "bladeRF-cli -p"
# RUN_PORTS="8080:8080" publishes a container port (e.g. for the sweep web UI).
# The project directory (where this script lives) is mounted at /workspace.
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
IMAGE=${RUN_IMAGE:-bladerf2_sweep_ext:dev}
PORTS=""
if [ -n "$RUN_PORTS" ]; then
    PORTS="-p $RUN_PORTS"
fi
PLUGDEV=$(getent group plugdev | cut -d: -f3)
exec docker run --rm --privileged -u "$(id -u):$(id -g)" ${PLUGDEV:+--group-add $PLUGDEV} -e HOME=/tmp \
    -v /dev/bus/usb:/dev/bus/usb $PORTS \
    -v "$ROOT":/workspace -w /workspace \
    -e LD_LIBRARY_PATH=/workspace/bladeRF/host/build/output \
    -e PATH=/workspace/bladeRF/host/build/output:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    "$IMAGE" bash -c "$*"
