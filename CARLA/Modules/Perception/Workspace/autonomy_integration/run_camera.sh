#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/perception-env.sh"
export PYTHONPATH="$PERCEPTION/Dependencies/onnxruntime${PYTHONPATH:+:$PYTHONPATH}"
if [[ ${1:-} == --verify-model ]]; then
    export ASURT_INFERENCE_BACKEND=cpu
fi
source "$(dirname -- "${BASH_SOURCE[0]}")/camera-inference-env.sh"

if [[ ${1:-} == --verify-model ]]; then
    exec /usr/bin/python3 -c '
import sys
import numpy as np
from asurt_zed2i_sim.yolo26 import Yolo26Stereo

detector = Yolo26Stereo(model_path=sys.argv[1])
detector.left_candidates(np.zeros((360, 640, 3), dtype=np.uint8))
' "${2:?Supply the ONNX model path.}"
fi

detector_overrides=()
if [[ ${ASURT_COMPETITION_RAW:-0} == 1 ]]; then
    detector_overrides+=(-p sensor_rate_hz:=30.0 -p publish_rate_hz:=30.0
                        -p image_width:=1280 -p image_height:=720
                        -p max_stereo_skew_s:=0.01 -p publish_sensor_rgb:=true)
fi
if [[ -n "${ASURT_VISION_BACKEND:-}" ]]; then
    detector_overrides+=(-p "vision_backend:=$ASURT_VISION_BACKEND")
fi
model_path="${ASURT_YOLO_MODEL_PATH:-$PERCEPTION/Models/yolo26n_fsoco_e2e_opset17.onnx}"
detector_overrides+=(-p "yolo_model_path:=$model_path")

set -u
${ASURT_MODULE_RUNNER:-exec} ros2 run asurt_zed2i_sim zed2i_sim_node --ros-args \
    --params-file "$WORKSPACE/src/asurt_zed2i_sim/config/zed2i.yaml" \
    -p "host:=${ASURT_CARLA_HOST:-127.0.0.1}" -p "port:=${ASURT_CARLA_PORT:-2000}" \
    "${detector_overrides[@]}" "$@"
