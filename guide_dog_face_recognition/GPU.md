# Face recognition on the GPU

`face_recognition_node` runs three neural networks on every camera frame it processes. Until 2026-11-12 all three ran on the Jetson's CPU, the GPU was idle, and the node was the largest CPU user of a host-mode run (1.9 of 8 cores). With `use_gpu` (on by default) they run on the GPU with NVIDIA TensorRT, each falling back to the CPU on its own.

| Model | Job | Input | Engine file |
|---|---|---|---|
| YOLOv8n (`guide_dog_person_detector`'s `yolov8n_384x640.onnx`) | person boxes | 384x640 | `yolov8n_384x640_384x640_fp16.engine` |
| SCRFD `det_10g` (InsightFace `buffalo_l`) | faces and 5 landmarks | 640x640 (a whole frame), 192x192 (a head region) | `det_10g_640x640_fp16.engine`, `det_10g_192x192_fp16.engine` |
| ArcFace `w600k_r50` (InsightFace `buffalo_l`) | a 512-number embedding per face | 112x112 | `w600k_r50_112x112_fp16.engine` |

## Setup (once per Jetson)

Nothing to install on the robot's Jetson (Orin NX 16 GB, JetPack 5.1.1): TensorRT 8.5.2, its Python bindings and CUDA 11.4 come with JetPack. Build the engines:

```bash
ros2 run guide_dog_face_recognition build_trt_engines.sh
```

It runs NVIDIA's `trtexec` (FP16) for the four engines into `~/.cache/guide_dog_trt/trt<TensorRT version>/` (2026-11-12: YOLOv8n 10.7 min, SCRFD 640 3.0 min, SCRFD 192 1.3 min, ArcFace 2.9 min; 115 MB in all), and keeps engines that are already there (`--force` rebuilds). An engine works only on the GPU model and TensorRT version it was built with, so build again after a JetPack update; until then the node runs on the CPU and says so. The engines are not in the repository (they are build output, tied to the machine).

## How it works

- **`trt_session.py`** loads the engines of one model and offers the calls `vision.py` uses from an ONNX Runtime session (`get_inputs()`, `get_outputs()`, `run()`). So our YOLO code and InsightFace's own `SCRFD` and `ArcFaceONNX` classes run unchanged on either. GPU memory and copies go through the CUDA runtime library with `ctypes`: `pycuda` / `cuda-python` are not installed and not needed for the few calls involved.
- **One engine per input shape.** An engine has fixed input shapes; SCRFD runs at 640 and 192, so its session holds two. Input and output names, shapes and order come from the `.onnx` file, as ONNX Runtime reports them (SCRFD reads its outputs by position).
- **Falling back to the CPU** (`vision.make_session`): when `use_gpu` is off, TensorRT is missing, the engines are missing or were built for another TensorRT version, the model runs on ONNX Runtime on the CPU, as before. An input shape without an engine, or a GPU error while running, switches that model to the CPU at that moment. Each case is logged. At start the node logs where each model runs, e.g. `People on GPU (TensorRT 8.5.2.2, 384x640); faces on GPU (TensorRT 8.5.2.2, 192x192, 640x640); names on GPU (TensorRT 8.5.2.2, 112x112); at most 10 frames per second`.
- **`max_rate`** (10 frames per second by default, 0 = every frame). On the GPU the node could take every one of the camera's 30 frames per second, but each frame still costs CPU outside the networks (image conversion, resizing, sorting boxes in Python). ORIENT and ALIGN need far fewer, so the node skips frames that come less than 1/`max_rate` after the last processed one, before any work.

| Parameter (`config/face_recognition_params.yaml`) | Default | |
|---|---|---|
| `use_gpu` | `true` | `false`: everything on the CPU, exactly as before 2026-11-12 |
| `trt_engine_dir` | `~/.cache/guide_dog_trt` | Where `build_trt_engines.sh` puts the engines |
| `max_rate` | `10.0` | Frames processed per second at most; 0 = every frame |
| `num_threads` | `2` | CPU threads per model, used only on the CPU |

## Accuracy

FP16 computes with half-precision numbers, so results can differ slightly from the CPU's. What matters: the people enrolled with `enroll_faces` on the CPU must still be recognised, so a face's embedding on the GPU must match its CPU embedding (cosine similarity ≥ 0.99). If ArcFace's did not, it can be built in full precision: delete its engine and run `ARCFACE=fp32 ros2 run guide_dog_face_recognition build_trt_engines.sh`.

## Measurements

2026-11-12, robot stack stopped, `tools/perception_gpu/compare_cpu_gpu.py` (outside the repository): the same `vision.py` classes on the CPU (ONNX Runtime, 2 threads) and on the GPU, on InsightFace's sample group photo `t1.jpg` (1280x886, 6 people), so no one's face from here was needed.

| | CPU | GPU |
|---|---|---|
| People found / faces found | 6 / 6 | 6 / 6 |
| Largest difference: person box, face box, landmark, face box in a head region | | 0.31, 0.13, 0.14, 0.12 px |
| Face embedding, GPU against CPU (cosine similarity) | | 0.9997 lowest, 0.9999 mean |

So FP16 is fine for all four engines, and the face DB enrolled on the CPU stays valid.

Time per call, including the Python work around each network (mean of 20):

| Step | CPU | GPU | |
|---|---|---|---|
| People (YOLOv8n) | 136 ms | 14.4 ms | x9 |
| Faces in a whole frame (SCRFD 640) | 548 ms | 23.2 ms | x24 |
| Faces in a head region (SCRFD 192) | 52 ms | 5.7 ms | x9 |
| Embedding of one face (ArcFace) | 280 ms | 7.9 ms | x35 |

The networks themselves take 3.3, 5.7, 1.5 and 3.6 ms on the GPU (`trtexec`); the rest of the GPU times is Python and OpenCV on the CPU (resizing, copying, sorting boxes), which is why `max_rate` matters. A frame in which the node looks for a face and names it took ~0.5 s on the CPU and takes ~30 ms on the GPU.

The whole node, on test domain 77 (`tools/perception_gpu/run_node_test.sh`): `t1.jpg` resized to the camera's 1280x720, published as a 30 fps camera for 15 s, `publish_people` on, the node's CPU from `/proc`:

| | `use_gpu: false` | `use_gpu: true` |
|---|---|---|
| Frames processed per second | 1.3 (six faces to name per frame) | 9.3 (`max_rate` 10; frames come 33 ms apart) |
| Node CPU | 207 % of one core | 47 % |
| Node memory (RSS) | 579 MB | 2713 MB |
| Stops on Ctrl-C | 2 s | 3 s |

So ~7x the detections for less than a quarter of the CPU, for ~2.1 GB more memory: NVIDIA's CUDA, cuBLAS and cuDNN libraries and the engines (on a Jetson the GPU's memory is the same RAM). Building the engines without the cuBLAS/cuDNN tactics (`trtexec --tacticSources=-CUBLAS,-CUBLAS_LT,-CUDNN`) may save some of it; not tried.

On the robot, host mode with `monitor:=true` (`~/.ros/log/system_monitor_2026-11-12-*`), the run before (10:56, CPU) against the first run on the GPU (11:34, 6 min, 2 complete visits, both people recognised and greeted by name):

| | CPU (10:56) | GPU (11:34) |
|---|---|---|
| `face_recognition_node` CPU, average / peak | 192 % / 208 % of one core | 26 % / 60 % |
| Whole launch, average | 4.70 cores | 2.96 cores |
| All 8 cores, average / peak | 66 % / 99 % | 45 % / 98 % |
| Load (1 min), average / peak | 5.4 / 8.4 | 4.3 / 7.1 |
| GPU, average / peak | 7 % / 18 % | 18 % / 69 % |
| `face_recognition_node` memory | 589 MB | 2718 MB |
| Memory available, lowest | 9.0 GB | 7.2 GB |
| Hottest sensor | 72.6 °C | 70.2 °C |

Recognitions during the run: similarity 0.46-0.70 (threshold 0.45), faces 33-73 px, the first one already during APPROACH at 3.3 m. All 324 `eth0` receive drops of the GPU run came in one 5 s sample 40 s after the start (camera and engines starting), none during the visits.

## Costs and limits

- About 2.1 GB more RAM in the node's process (2.7 GB against 0.6 GB; 9 GB were free in the 2026-11-12 robot run).
- More GPU heat and power; the system monitor logs the temperatures.
- The engines are tied to this Jetson and TensorRT version (see Setup).
- `guide_dog_person_detector`'s `perception_node` (patrol mode) still runs YOLO on the CPU; it could use `trt_session.py` too.
- The face models' licence is unchanged: InsightFace's pretrained models are for non-commercial research only.
