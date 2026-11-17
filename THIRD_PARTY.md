# Third-party packages

These packages are copied into this repository as plain files, without their git history, so one clone has everything the robot builds. Each folder keeps its own licence file. To update one, replace its folder with the new version, re-apply the local changes listed below, and update this file.

| Folder | Source | Version | Licence | Local changes |
|---|---|---|---|---|
| `yasmin/` | https://github.com/uleroboticsgroup/yasmin | 6.1.1 + 1 commit: `0b42c4726778ab06319f6efe57c7f2e67edc491b` (2026-09-08) | Apache-2.0 | None |
| `realsense-ros/` | https://github.com/IntelRealSense/realsense-ros | 4.55.1: `8a86cb88a428bdefa204759c899b84adc81606ae` | Apache-2.0 | None |
| `HesaiLidar_ROS_2.0/` | https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0 | v2.0.11 + 6 commits: `96be4a1fcbf74d41a04c74e12e5d5df694fab693`. SDK in `src/driver/HesaiLidar_SDK_2.0` (a submodule upstream): `a695d91b336c141831088561fe2f44bbc9af0831` | BSD-3-Clause (Hesai Technology) Two files were edited on the robot: `config/config.yaml` got this robot's settings (LiDAR 192.168.123.20, Jetson 192.168.123.18), and `launch/start.py` no longer opens RViz. Neither is used by our launch files: `guide_dog_bringup/launch/base.launch.py` starts the driver node itself and points it at `guide_dog_bringup/config/hesai_xt16.yaml`. So these two edits can be dropped when updating Hesai, and LiDAR settings are changed in `hesai_xt16.yaml` |
| `unitree_msgs/` | `unitree_api` and `unitree_go` from https://github.com/unitreerobotics/unitree_ros2 (`cyclonedds_ws/src/unitree`) | Identical to `668d1ec5a05d1c38d3306bdca7d59f2ba3581a88` (2026-07-02) | BSD-3-Clause | None. Keep the `.msg` files identical to the robot's SDK: DDS matches messages by their definitions |
| `nav2_behavior_tree/` | `nav2_behavior_tree/` from https://github.com/ros-navigation/navigation2 | 0.4.7 (`a947ab5`) | Apache-2.0 | Two patches, below |
| `go2_description/` | Copied from `~/go2_desc_ws` on the robot. The upstream repository was not recorded | 0.1.0 (`package.xml`) | BSD, by Anuj Jain | Unknown. Its `package.xml` does not list `velodyne_description`, which `xacro/velodyne.xacro` needs (`ros-foxy-velodyne-description`, in the README's apt list) |

## Patches to `nav2_behavior_tree`

The robot overrides the Foxy copy of `nav2_behavior_tree` (same version, 0.4.7) with this patched one. `bt_navigator` loads the plugins through `LD_LIBRARY_PATH`, so the patches only apply when the workspace is sourced (the start scripts do this).

Both patches fix the same symptom: **after a goal was cancelled, Nav2 reported the next goal as reached at once, although the robot had not moved.** Host mode hits this often, because APPROACH and GUIDE cancel and resend Nav2 goals (`guide_dog_host/NAV2_GOALS.md`).

How the parts fit: for each navigation goal, Nav2 runs a behavior tree. Its core is a `PipelineSequence` of two steps: ComputePathToPose (plan a path), then FollowPath (drive it). Each step is a `BtActionNode`, which sends a goal to an action server and waits for its result.

| | Patch 1 | Patch 2 |
|---|---|---|
| File | `include/nav2_behavior_tree/bt_action_node.hpp` | `plugins/control/pipeline_sequence.cpp` |
| Date | 2026-10-08 | 2026-11-05 |
| Origin | Backport of the same checks in Nav2 Humble | Our own fix, found in host mode (GUIDE) |
| Size | +24 lines | +5 lines, plus a 21-line test |
| Marked in the file | Header comment ("Modified 2026-10-08 for guide-dog-go2") | Comment at the change |

### Patch 1: ignore results that arrive before the goal response

**Problem.** When a step sent a new goal, the result of its previous goal (a cancelled FollowPath, an unfinished replan) could still arrive. Until the action server answered the new goal, the node still held the old goal's handle, so that late result passed the goal id check and was taken as the new goal's result. Nav2 reported "arrived" at once, and the old FollowPath could keep driving the robot while the mission was idle.

**Fix.**
- A flag, `goal_response_pending_`, is set from sending a goal until the server answers it. A result that arrives in that window is ignored and logged ("Ignoring a ... result that arrived before the goal response").
- `should_cancel_goal()` returns early when there is no goal handle yet, instead of using a null pointer.

### Patch 2: restart the pipeline from the first step after a cancel

**Problem.** `PipelineSequence` remembers which step it is on (`last_child_ticked_`). In 0.4.7, `halt()` did not reset it. When a goal was cancelled during FollowPath, the next goal started at FollowPath with the previous goal's path, before ComputePathToPose had planned a new one, and "succeeded" at once.

**Fix.** `halt()` sets `last_child_ticked_ = 0`, so a halted sequence starts again from its first step, as Nav2's `RecoveryNode` and `RoundRobinNode` already do. The test `test_halt_restarts_from_first_child` in `test/plugins/control/test_pipeline_sequence.cpp` checks it.

**History.** This patch was never committed in the robot's local `nav2_behavior_tree` repository: it existed only in that working tree, which the robot builds from. It was preserved when the package was copied into this repository.
