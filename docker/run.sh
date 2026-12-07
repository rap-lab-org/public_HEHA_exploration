#!/bin/bash
# Open a shell in the heha container, starting the container first if it is not running.
# Every terminal runs this same script; the container keeps running until `docker stop heha`.
# Usage: ./docker/run.sh [command, default bash]
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."

IMAGE="${IMAGE:-heha_humble:latest}"
NAME="${NAME:-heha}"

if [ -z "$(docker ps -q --filter "name=^${NAME}$")" ]; then
    docker rm "$NAME" >/dev/null 2>&1 || true

    gpu_args=()
    if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then
        # __NV_PRIME_RENDER_OFFLOAD lets OpenGL use the NVIDIA GPU when the display
        # runs on the integrated GPU (laptops in PRIME on-demand mode)
        gpu_args=(--gpus all
            -e NVIDIA_DRIVER_CAPABILITIES=all
            -e __GLX_VENDOR_LIBRARY_NAME=nvidia
            -e __NV_PRIME_RENDER_OFFLOAD=1)
    fi

    xhost +si:localuser:"$(id -un)" >/dev/null
    docker run -d --rm --init --name "$NAME" --network host --ipc host \
        "${gpu_args[@]}" \
        -e DISPLAY -e QT_X11_NO_MITSHM=1 \
        -v /tmp/.X11-unix:/tmp/.X11-unix \
        -v heha_ws:/heha_ws \
        -v "$PWD/src:/heha_ws/src" \
        "$IMAGE" sleep infinity >/dev/null
    echo "Started container $NAME"
fi

if [ $# -eq 0 ]; then
    set -- bash
fi
exec docker exec -it "$NAME" "$@"
