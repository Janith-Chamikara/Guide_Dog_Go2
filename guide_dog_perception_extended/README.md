# guide_dog_perception_extended

Face recognition for the guide dog: the robot greets enrolled people by name and, in host mode, guides only them.

- `face_recognition_node` finds people in the RealSense image (YOLOv8n, the same model as `guide_dog_perception`), looks for their face (InsightFace `buffalo_l`: SCRFD detector, ArcFace recognizer) and publishes `/detected_face` (`guide_dog_interfaces/DetectedFace`). Everything runs on the Jetson's CPU.
- `enroll_faces` adds people to the face database, lists them and removes them.

## What it publishes

One `DetectedFace` per camera frame at most, with `name`:

| `name` | Meaning |
|---|---|
| an enrolled name | A face matched that person (similarity ≥ `similarity_threshold`, 0.45). Once recognised, the person is followed in the image and re-checked every 2 s |
| `Unknown` | A face was found but matches no one enrolled |
| `Person` | Only with `publish_people` (on in host mode): a person whose face was not found, e.g. facing away |

`center_offset_x` is the person's box centre in [-1, 1] (positive = right of centre), `confidence` the YOLO person score, and `header` the camera image's (capture time). `guide_dog_mission` treats any name other than `Unknown` as a target; `guide_dog_host` uses `Person` to confirm a LiDAR candidate, and the enrolled name to greet and guide (anyone not enrolled is told "Hmm, I am not looking for you").

## On the GPU

With `use_gpu` (on by default) the three networks run on the Jetson's GPU with TensorRT, 9-35x faster than on the CPU, with the same results (2026-11-12); without the engines each falls back to the CPU on its own. Build the engines once per Jetson: `ros2 run guide_dog_perception_extended build_trt_engines.sh`. `max_rate` (10) caps the frames processed per second. Details, measurements and limits: [GPU.md](GPU.md).

## Setup (once)

```bash
# Python packages for the system Python (the one ROS 2 Foxy uses)
PYENV_VERSION=system /usr/bin/python3 -m pip install --user -r src/guide_dog_perception_extended/requirements.txt
colcon build --packages-select guide_dog_perception_extended
```

The face models are InsightFace's `buffalo_l` pack in `~/.insightface/models/buffalo_l/` (the node needs `det_10g.onnx` and `w600k_r50.onnx`). If the folder is missing, InsightFace downloads the pack the first time it is asked for it:

```bash
PYENV_VERSION=system /usr/bin/python3 -c "from insightface.app import FaceAnalysis; FaceAnalysis(name='buffalo_l', providers=['CPUExecutionProvider'])"
```

**Licence:** InsightFace's code is MIT, but its pretrained models are for non-commercial research use only (check the current terms). Using them outside research needs a review first (`src/plan.host_mode.md`, section 14).

## Enrolling a person

### Before you start

- **Ask first.** A face embedding is biometric data. Enrol only people who have agreed, and tell them what happens with it:
  - it is stored on the robot (`~/.ros/guide_dog_face_db.npz`, readable only by the robot's user account, never in the git repository)
  - the robot says their name out loud when it greets them
  - with the default voice (Google TTS), the greeting text, their name included, is sent to Google the first time it is said (`speak_names` in `guide_dog_host/config/host_mission.yaml`)
  - the frame log (`frame_log`, on by default, off in host mode) writes the recognised name with times to `~/.ros/log/face_recognition_*`
- **Choose the name the robot should say**, e.g. "Alex". It is used as typed, 1-64 characters; `Unknown` is reserved.

### From the robot's camera (recommended)

The robot sees people from low down, looking up, 2-4 m away. Samples taken that way recognise people best.

1. Start the camera, without the rest of the robot (a running host mode would turn to the person and greet them):
   ```bash
   ros2 launch realsense2_camera rs_launch.py initial_reset:=true
   ```
2. In a second terminal, with the workspace sourced:
   ```bash
   ros2 run guide_dog_perception_extended enroll_faces camera "Alex"
   ```
3. The person stands **alone** in front of the robot, **1.5-4 m** away, looking at the camera, and turns their head a little now and then. The tool takes 10 samples, one every 0.7 s, and says why it is waiting (`no face of 40 px or more`: come closer; `2 faces in view`: only the person being enrolled may face the camera). If their head is cut off at the top of the image, they step back.
4. It prints how well the samples agree and any warnings, then `Saved ... N people (...)`.

Options: `--samples 15` for more samples, `--replace` to drop the person's earlier samples and start over, `--timeout 90` to wait longer (default 60 s; fewer than 3 samples enrols no one).

### From photos

Put each person's photos in a folder named as the robot should say their name, one face per photo (with more, the largest is used):

```
~/enrol_photos/
  Alex/   1.jpg 2.jpg 3.jpg
  Sam/    a.png b.jpeg
```

```bash
ros2 run guide_dog_perception_extended enroll_faces photos ~/enrol_photos
```

Every person folder is enrolled; samples are added to what is already stored (`--replace` drops it first). Photos and camera samples can be combined: the node compares a face with each person's average. Keep the photos out of the repository, and delete them once enrolled unless you need them again.

### Warnings to act on

| Warning | Meaning, and what to do |
|---|---|
| `differs from the Alex already enrolled` | The new samples do not look like Alex's earlier ones: a wrong name, or someone else in the photos. Check, then `--replace` if the new ones are right |
| `also matches Sam` | Alex looks like Sam to the recogniser: wrong photos, or the two may be confused. Add more camera samples of both |
| `[skip] ... no face found` | No usable face in that photo |

### After enrolling

- A running `face_recognition_node` picks up the change within 2 s; no restart.
- For host mode, store the person's greeting on the robot while there is internet, so it can be said offline: stop the robot launch and run `tools/host/cache_phrases.sh` from the workspace root (it plays every host-mode line once).
- Check: stand in front of the camera with the node running and look for `Recognized Alex` in its log.

### Listing and removing people

```bash
ros2 run guide_dog_perception_extended enroll_faces list            # names and sample counts
ros2 run guide_dog_perception_extended enroll_faces remove "Alex"   # everything stored for Alex
```

Remove people who no longer use the robot or withdraw their agreement. `remove` deletes their embeddings; their greeting clip stays on the robot's audio hub, and old frame logs keep their name until deleted.

`enroll_faces import-pickle PATH` imports an older `{name: embedding}` pickle. Unpickling can run code: only import a file you made yourself.

## Running the node

```bash
ros2 launch guide_dog_perception_extended face_recognition.launch.py          # camera + node
ros2 launch guide_dog_perception_extended face_recognition.launch.py camera:=false debug_image:=true
```

`guide_dog_host`'s launch starts it (with `publish_people` on and the frame log off), and `guide_dog_bringup`'s app layer with `perception:=face`. Parameters, with the reasons, are in `config/face_recognition_params.yaml`; the ones you are most likely to change:

| Parameter | Default | |
|---|---|---|
| `similarity_threshold` | 0.45 | Lower: recognises more readily, more mix-ups. Not tuned on this robot yet |
| `min_face_px` | 32 | Faces narrower than this are not identified |
| `publish_people` | false | Also publish people whose face was not found, as `Person` |
| `frame_log` | true | Per-frame CSV in `~/.ros/log/face_recognition_*`, with names |
| `debug_image` | false | Annotated frames on `/face_recognition/debug_image` |

If the database is missing, the node logs `No face DB at ...` and every face is `Unknown`.
