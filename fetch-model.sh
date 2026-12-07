#!/usr/bin/env bash
set -euo pipefail

model_dir=${1:-models}
mkdir -p -- "$model_dir"
download=$(mktemp "$model_dir/hand_landmarker.task.part.XXXXXX")
trap 'unlink "$download"' EXIT
curl --http1.1 -fL --retry 3 --retry-all-errors --connect-timeout 15 \
    'https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task' \
    -o "$download"
printf '%s  %s\n' fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1 "$download" | sha256sum -c -
cp -- "$download" "$model_dir/hand_landmarker.task"
