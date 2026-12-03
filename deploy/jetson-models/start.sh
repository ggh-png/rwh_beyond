#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 ]]; then
    echo "Usage: $0 sam3|graspgenx MODELS_DIRECTORY" >&2
    exit 2
fi

model=$1
runtime=$(realpath "$2")
deploy=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
name="rwh_beyond_${model}_onboard"
image="rwh-beyond-$model:jetson-25.06"

case "$model" in
    sam3)
        port=5567
        test -s "$runtime/sam3-models/sam3.pt"
        mounts=(--mount "type=bind,src=$runtime/sam3-models,dst=/data/models,readonly")
        command='exec python -u /opt/segmentation/server.py --endpoint tcp://0.0.0.0:5567'
        ;;
    graspgenx)
        port=5566
        test -d "$runtime/graspgenx-models/graspgenx_checkpoints/release"
        mkdir -p "$runtime/logs" "$runtime/cache"
        mounts=(--mount "type=bind,src=$runtime/graspgenx-models,dst=/opt/GraspGenX/ext"
                --mount "type=bind,src=$runtime/logs,dst=/data/logs"
                --mount "type=bind,src=$runtime/cache,dst=/data/cache"
                --mount "type=bind,src=$deploy/graspgenx-docker/config/server.local.yaml,dst=/opt/deploy/config/server.yaml,readonly")
        command='exec bash /opt/deploy/scripts/start_server.sh'
        ;;
    *)
        echo "Unknown model: $model" >&2
        exit 2
        ;;
esac

if docker container inspect "$name" >/dev/null 2>&1; then
    exec docker start "$name"
fi

gpu=()
if docker info --format '{{range $name, $runtime := .Runtimes}}{{$name}} {{end}}' | grep -qw nvidia; then
    gpu+=(--runtime=nvidia)
else
    driver=/usr/lib/aarch64-linux-gnu/nvidia
    test -r "$driver/libcuda.so.1" && test -c /dev/nvmap
    gpu+=(--mount "type=bind,src=$driver,dst=/opt/jetson-driver,readonly")
    shopt -s nullglob
    for device in /dev/nvmap /dev/nvhost*gpu /dev/nvgpu/igpu0/* /dev/dri/renderD*; do
        if [[ -c "$device" ]]; then gpu+=(--device "$device"); fi
    done
fi

exec docker run --detach --init --restart unless-stopped --name "$name" --shm-size 256m \
    --publish "127.0.0.1:$port:$port" "${gpu[@]}" "${mounts[@]}" --entrypoint /bin/bash "$image" \
    -c 'export LD_LIBRARY_PATH="/opt/jetson-driver:${LD_LIBRARY_PATH:-}"; '"$command"
