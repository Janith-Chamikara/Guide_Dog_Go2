#!/bin/bash
# Builds the TensorRT engines that face_recognition_node runs on the GPU
# (use_gpu), once per Jetson and TensorRT version, into
# ~/.cache/guide_dog_trt/trt<TensorRT version>/. An engine only works on the
# GPU and TensorRT version it was built with: rebuild after a JetPack update
# (until then the node falls back to the CPU). Engines already there are kept.
#
# About 10 min per engine on the Orin NX (2026-11-12: YOLOv8n 10.7 min), four
# engines: YOLOv8n (384x640), the SCRFD face detector at the two input sizes
# the node uses (640 for a whole frame, 192 for a head region), ArcFace.
#
# Usage: ros2 run guide_dog_face_recognition build_trt_engines.sh [--force]
#   --force       rebuild engines that are already there
#   ARCFACE=fp32  build ArcFace without FP16, if FP16 changes its embeddings
#                 too much (delete the fp16 engine first)
set -u
TRTEXEC=/usr/src/tensorrt/bin/trtexec
FORCE=0
[ "${1:-}" = "--force" ] && FORCE=1

TRT_VERSION=$(PYENV_VERSION=system /usr/bin/python3 -c "import tensorrt; print(tensorrt.__version__)") \
  || { echo "TensorRT's Python bindings are missing" >&2; exit 1; }
OUT=${GUIDE_DOG_TRT_DIR:-$HOME/.cache/guide_dog_trt}/trt$TRT_VERSION
FACE_DIR=${FACE_MODEL_DIR:-$HOME/.insightface/models/buffalo_l}
YOLO=""
for prefix in ${AMENT_PREFIX_PATH//:/ }; do
  f=$prefix/share/guide_dog_person_detector/models/yolov8n_384x640.onnx
  if [ -f "$f" ]; then YOLO=$f; break; fi
done
[ -x "$TRTEXEC" ] || { echo "$TRTEXEC not found (TensorRT not installed?)" >&2; exit 1; }
[ -n "$YOLO" ] || { echo "yolov8n_384x640.onnx not found: source the workspace" >&2; exit 1; }
mkdir -p "$OUT"
echo "TensorRT $TRT_VERSION, engines in $OUT"

# build <onnx> <H> <W> <fp16|fp32> [input name, for models with dynamic shapes]
build() {
  local onnx=$1 h=$2 w=$3 precision=$4 input=${5:-}
  local engine
  engine="$OUT/$(basename "$onnx" .onnx)_${h}x${w}_${precision}.engine"
  if [ -f "$engine" ] && [ "$FORCE" = 0 ]; then
    echo "kept     $engine"
    return 0
  fi
  local args=(--onnx="$onnx" --saveEngine="$engine.tmp")
  [ "$precision" = fp16 ] && args+=(--fp16)
  if [ -n "$input" ]; then
    local shape="$input:1x3x${h}x${w}"
    args+=(--minShapes="$shape" --optShapes="$shape" --maxShapes="$shape")
  fi
  echo "building $engine (about 10 min) ..."
  local start=$SECONDS
  if "$TRTEXEC" "${args[@]}" > "$engine.log" 2>&1; then
    mv "$engine.tmp" "$engine"
    echo "built    $engine in $((SECONDS - start)) s ($(grep -o 'GPU Compute Time: min = [0-9.]* ms, max = [0-9.]* ms, mean = [0-9.]* ms' "$engine.log" | grep -o 'mean = [0-9.]* ms'))"
  else
    rm -f "$engine.tmp"
    echo "FAILED   $engine, see $engine.log" >&2
    return 1
  fi
}

status=0
build "$YOLO" 384 640 fp16 || status=1
build "$FACE_DIR/det_10g.onnx" 640 640 fp16 input.1 || status=1
build "$FACE_DIR/det_10g.onnx" 192 192 fp16 input.1 || status=1
build "$FACE_DIR/w600k_r50.onnx" 112 112 "${ARCFACE:-fp16}" input.1 || status=1
exit $status
