# guide_dog_sim_worlds

All the Gazebo worlds of the Go2 simulation, each with its own Nav2 map, and the people (actors) in them:
- the mission's world, the 20 x 20 m arena, and a variant of it;
- five test worlds, each a ready-made environment with Sophie standing in it, placed so that the mission runs in all of them.

`world.launch.py` starts the whole robot stack (`unitree_go2_slam`'s `slam.launch.py`: Gazebo, CHAMP, EKF, Nav2, RViz) in one of them. `slam.launch.py` and `guide_dog_bringup`'s `bringup.launch.py` use `room_human_aligned` by default.

| World | Environment | People |
|---|---|---|
| `room_human_aligned` (default; the mission's world) | 20 x 20 m arena with a few obstacles | Sophie (HUMOTO) standing 3.5 m in front of the robot |
| `room` | The same arena | 1 Fuel actor |
| `depot` | Gazebo Fuel Depot warehouse | Sophie, 3.5 m in front of the robot |
| `hospital` | AWS RoboMaker hospital, floor 1 | Sophie, 3.5 m in front of the robot (patients lying in beds are part of the beds) |
| `bookstore` | AWS RoboMaker bookstore | Sophie, 3.5 m in front of the robot |
| `house` | AWS RoboMaker small house | Sophie, 3.5 m in front of the robot |
| `office` | Clearpath Robotics' office | Sophie, 3.5 m in front of the robot |

## Run

From the workspace root:

```bash
colcon build --packages-select guide_dog_sim_worlds
source install/setup.bash
ros2 run guide_dog_sim_worlds fetch_world_assets                           # once: hospital, bookstore, house, office
ros2 launch guide_dog_sim_worlds world.launch.py                           # world:=room_human_aligned
ros2 launch guide_dog_sim_worlds world.launch.py world:=hospital           # or room, depot, bookstore, house, office
ros2 launch guide_dog_sim_worlds world.launch.py world:=office headless:=true   # no GUI, no RViz
```

- **First launch:** the Fuel models (the Depot is about 82 MB; the hospital's furniture is small) download from Gazebo Fuel, so the first launch needs internet. Later launches use the cache in `~/.gz/fuel`.
- **Other assets:** the hospital, bookstore, house and office need models that are not on Fuel. `fetch_world_assets` clones their repos at pinned commits into `~/.cache/guide_dog_sim_worlds`, or into `$GUIDE_DOG_SIM_WORLDS_ASSETS` if that is set. It takes about 600 MB; of the larger repos, only the folders used are checked out. It also applies small fixes to the bookstore's model files, so they work in gz-sim 8. The pinned sources and fixes are in `config/assets.yaml`.
- **Opening a world without the robot:** `gz sim src/guide_dog_sim_worlds/worlds/<world>.sdf` (`.world` for the arena worlds) works after `source install/setup.bash`, which adds the fetched assets to `GZ_SIM_RESOURCE_PATH`. Open a new terminal after fetching. Opening the world this way does not run the robot.
- **Ready time:** as with `slam.launch.py`, Nav2 is ready about 30 s after the start.
- **Start pose:** the robot spawns at the map origin facing +x, where AMCL starts, so no initial pose is needed. Each building is moved, and turned if needed, so the origin is a good starting spot.
- **After editing a world:** the worlds and maps are installed as copies, so rebuild the package.

## Worlds

### room_human_aligned (the mission's world)

The 20 x 20 m arena: four walls, a red box, a yellow box, a green wall and blue and purple cylinders. Sophie, a HUMOTO person (see [Actors](#actors)), stands at (3.5, 0) facing the robot and drinks from a mug in a loop. It's the world the mission (`guide_dog_mission`) is built for: the robot sees her at once, turns to her, greets her and guides her.
- **Map:** `maps/room_human_aligned.yaml`, the arena map (image `arena_map.pgm`, made with `map_saver_cli` while driving the robot).
- **Mission test, 2026-11-07:** with the YOLO perception and the gTTS voice, the robot detected her, aligned, greeted her, guided past her and arrived (`guide_dog_bringup`).

### room

The same arena with the Fuel Mingfei actor at (5, 5), which plays the script that comes with its model. Map `maps/room.yaml` (the same image).

### The five test worlds

Common to all five:
- **GUI view:** roofs and ceilings are removed so the GUI can look in from above.
- **People:** only Sophie, standing 3.5 m ahead of the robot and facing it, as in `room_human_aligned`. The Fuel people the worlds had (actors walking scripted loops, and standing or sitting models) were removed on 2026-11-07. The hospital's patients lying in beds stay, because each is one model with its bed.
- **Placement for the mission:** `guide_dog_mission`'s points are hardcoded for the arena. So each building is turned by a multiple of 90° and moved until they fit:
  - Sophie stands on open floor 3.5 m ahead of the robot, with a clear line of sight.
  - The GUIDE destination (8.5, -3.2) is on open floor, reachable round her (an 11.7–11.8 m walk in every world).
  - Of the three patrol waypoints, the depot and hospital have all three on open floor, the office two, the bookstore and house one. The robot sees Sophie as the patrol starts, which cancels it.
  - Each generator checks the points against the map (`building.check_mission_points`).
- **Running the mission in one:**
  ```bash
  share=$(ros2 pkg prefix guide_dog_sim_worlds)/share/guide_dog_sim_worlds
  ros2 launch guide_dog_bringup bringup.launch.py world:=$share/worlds/hospital.sdf map:=$share/maps/hospital.yaml
  ```
  `guide_dog_mission_eval` runs it in every world and reports the results.

### depot

![The depot from the robot's camera](images/depot_d455.jpg)

The Gazebo Fuel **Depot**: a 30 × 15 m brick warehouse with pallet racks, shelving, crates and mezzanine stairs.

- **Spawn point:** the Depot is turned 180° and placed at (-3.3, 0.1). The robot starts in the open west half of the hall, facing west. The nearest obstacle is 3.3 m away, and Sophie and the destination are about 3 m from any obstacle.
- **Collisions:** the Depot's only collision is its floor plane. The world adds 41 invisible boxes fitted to the map: the four walls plus one box per pillar, rack, shelf and crate stack.

### hospital

![The hospital lobby from the robot's camera](images/hospital_d455.jpg)

Floor 1 of the **AWS RoboMaker hospital**: a lobby with a nurses' station, waiting chairs and lifts, then corridors past wards and treatment rooms. AWS's models are kept as they placed them (160), except the 20 people they added: nurses, visitors at the desk and in the waiting chairs, and a patient in a wheelchair. Patients lying in beds stay, because each is one model with its bed.

- **Spawn point:** the robot starts in the lobby, facing the lifts. The nearest obstacle is 1.7 m away. The destination is in front of the raised lift landing, not on it.
- **Raised lift landing:** the floor in front of the lifts is raised 0.175 m. The LiDAR's 0.15 m floor cut sees its edge as an obstacle, as it would see a step, so it is in the map.
- **Collisions:** every model's own collision shapes are moved into one link of one static model. As 180 separate static models, gz-sim tested them against each other every step, which gave a real-time factor of 0.08 even without the robot.

### bookstore

![The bookstore from the robot's camera](images/bookstore_d455.jpg)

The **AWS RoboMaker bookstore**: a shop with bookshelves, rows of tables with tablets and stools, a curved info desk and a large shop window. All 139 models are kept as AWS placed them.

- **Spawn point:** the bookstore is turned 90°. The robot starts in an aisle between bookshelves, with Sophie at its end. It's the tightest of the worlds: the nearest obstacle is 0.76 m from the spawn point and 0.63 m from the destination.
- **Collisions:** merged into one link, as in the hospital.
- **Mission:** in the evaluation of 2026-11-07, 2 of 3 runs arrived.
  - In the third, Sophie at the end of the aisle blocked the guide path, and Nav2 aborted the goal.
  - No placement of the bookstore gives her more open floor within the mission's fixed points (searched with Nav2's clearances).

### house

![The house from the robot's camera](images/house_d455.jpg)

The **AWS RoboMaker small house**, as ported to gz-sim by EasyNavigation: a kitchen and dining area, a living room with an L-shaped sofa and TV, a bedroom and a small gym. All 86 models are kept as placed.

- **Spawn point:** the house is turned 180°. The robot starts by the front door, facing the living room, where Sophie stands. The nearest obstacle is 1.1 m away. The destination is in the living room.
- **Floor:** the house's floor collision is a flat sheet with no thickness. On it, the Go2 tipped over as it stood up. A ground plane at the floor's height replaces it; the other collisions are merged into one link.
- **First mission test, 2026-11-07** (`auto_start:=true`, headless):
  - The robot saw Sophie 0.4 s after the start, aligned, greeted her, guided her round to the destination (stopping 0.3 m from it) and announced the arrival.
  - It stayed level throughout (roll and pitch within 9°).
  - Nav2 finished starting 3.6 s after the mission started (the house loads more slowly than the arena). Until then it rejected the patrol goals, and the FSM retried them in a loop.

### office

![The office from the robot's camera](images/office_d455.jpg)

**Clearpath Robotics' office**: one textured mesh with a reception lobby, a kitchen island with stools, glass-walled meeting rooms, desks and diagonal walls.

- **Spawn point:** the office is turned -90° and moved. The robot starts on open floor; the nearest obstacle is 1.2 m away.
- **Collisions:** Clearpath's own world uses the mesh itself as the collision, floor included. On it the Go2 stood but could not walk: Nav2 reported "failed to make progress", and its recovery spin timed out. Here the mesh is visual only. The collisions are a ground plane at the floor's height plus 310 boxes fitted to the map (295 before the office was turned: the fit depends on the map's orientation): one per straight wall (found with a Hough transform, diagonal walls too) and one per piece of furniture. Breaking the map into row-by-row strips instead gave 892 boxes and a real-time factor of 0.27.

### Maps

`maps/<world>.yaml` was made from each world by `build_world_map` (simulated LiDAR, see below), which leaves people out. When the buildings were moved on 2026-11-07, the house map was rebuilt. The other four maps were moved with their buildings by `tools/move_map.py`: a turn by a multiple of 90° and a shift move every cell exactly.

Unknown cells are stored as 205, and `free_thresh` is 0.196, as in the arena map. The first maps had 0.25, so `map_server` loaded unknown cells as free: all the unmapped space round each building was free space to Nav2.

### Tested

On 2026-11-04 and 05, on a laptop with Intel UHD 620 graphics, headless. These tests ran with the people the worlds had then, and before the buildings were moved for the mission. For the mission in each world, see `guide_dog_mission_eval`.

| Check | depot | hospital | bookstore | house | office |
|---|---|---|---|---|---|
| Real-time factor with the robot (`room.world`: 0.60) | 0.55 | 0.48 | 0.41 | 0.46 | 0.44 |
| Nav2 goal | 5 m away: reached | 13 m, round the nurses' station into a corridor: reached, 0.50 m off | Round the info desk to the tables: reached, 0.33 m off | 11 m, into the bedroom: reached, 0.32 m off | 9 m behind, into the meeting-room corridor: reached, 0.34 m off |
| AMCL position vs ground truth | Within 5 cm | Within 1 cm | Within 6 cm | Within 6 cm | Within 8 cm |
| `/scan` points within 0.10 m of the map, at the goal | 96 % | 98 % | 95 % | 84 % (a walker in the room) | 91 % |

### Limits

- **Actors and the robot:** actors such as Sophie have no collisions, so the robot could walk through them. Nav2 still avoids them, because the LiDAR sees them.
- **Camera range:** the D455 in the robot description clips at 10 m (`realsense_d455.xacro`), so its images show nothing beyond that.

## Actors

People made for these worlds, in `actors/<outfit>/<HUMOTO clip>/`. Each has `actor.dae` (the skinned character, the animation and the objects it holds), its base color textures, and `actor.json` (source file and timing). The Fuel actor in `room.world` is loaded from Gazebo Fuel instead.

| Actor (`actors/...`) | Character and outfit | Motion | Used in |
|---|---|---|---|
| `Sophie_red_charcoal/drinking_from_mug_with_right_hand-815` | Sophie, red sweater, charcoal shorts | HUMOTO `drinking_from_mug_with_right_hand-815` (7.7 s loop, standing, mug) | `room_human_aligned` and the five test worlds |

**Making one.** HUMOTO motions on the Mixamo characters Sophie and Remy, exported with the CVPR project's `~/Documents/cvpr_submission/tools/export_actor.py` (Blender 4.0: `~/miniconda3/envs/humoto/bin/python`) into an `<outfit>/<clip>/` folder. The exporter prefixes texture names with the parent folder's name, and Gazebo caches textures by file name, so two outfits sharing texture names would show the same clothes.

**Using one in a world.** Refer to it relative to the world file. An actor faces -y in its own frame, so to face a direction θ, give it yaw θ + 90°. Set interpolate_x to false (the motion is in place). In the robot description the D455 sits level about 0.30 m above the floor, so it shows a 1.75 m person's whole head only from about 2.1 m:

```xml
<actor name="person">
  <pose>3.5 0 0 0 0 -1.5708</pose>
  <skin><filename>../actors/Sophie_red_charcoal/drinking_from_mug_with_right_hand-815/actor.dae</filename></skin>
  <animation name="motion"><filename>../actors/Sophie_red_charcoal/drinking_from_mug_with_right_hand-815/actor.dae</filename><interpolate_x>false</interpolate_x></animation>
  <script><loop>true</loop><auto_start>true</auto_start></script>
</actor>
```

## Adding a world

1. Write `worlds/<name>.sdf`. Keep the world plugins and physics of the others: the robot needs the Physics, Sensors (ogre2) and NavSat systems. Also make sure the origin is free floor.
2. Name static people `person_*`, so the map leaves them out; actors are always left out.
3. **Third-party models not on Fuel:** add the source to `config/assets.yaml` with its URL, commit, licence, `resource_paths`, `worlds` and, if needed, `sparse` paths and text `fixes`.
4. Build its map with the simulated LiDAR. This needs `guide_dog_sim_eval` built in the same workspace.
   ```bash
   ros2 run guide_dog_sim_worlds build_world_map src/guide_dog_sim_worlds/worlds/<name>.sdf \
     --out src/guide_dog_sim_worlds/maps/<name> --region XMIN YMIN XMAX YMAX \
     [--resource-path DIR] [--seed X Y ...] [--clearance 0.35] [--coverage 2.0]
   ```
   - It explores from each seed within the region; the default seed is the origin.
   - It keeps points 0.15–1.5 m above the floor (the slice `/scan` is cut from) and at least 0.45 m from the LiDAR (the scan's `range_min`).
   - Add seeds for rooms the first exploration cannot reach through narrow aisles. Exploring from the bookstore's entrance alone left half the shop unmapped.
5. Rebuild the package and launch with `world:=<name>`.

**Generators.** `tools/make_<world>_world.py` writes each world, using shared helpers in `tools/worldgen.py` and `tools/building.py`:
- **Collisions:** they write the merged collisions or the fitted boxes.
- **People:** they add Sophie (`building.sophie_sdf`) and check the mission's points against the map (`building.check_mission_points`). `building_world` still takes walkers (`worldgen.actor_legs_sdf`), and `check_walkers` checks walking paths against a map, for adding people again.
- **Order:** the depot and office generators fit their collision boxes to the map, so build the map first and then regenerate. The others only check the mission's points against it.
- **Moving a building:** change its placement in the generator, move the map the same way with `tools/move_map.py` (or rebuild it), then regenerate.

**Lessons from these worlds:**
- **Speed: check the real-time factor first, without the robot.** If whole-building meshes collide, or many static models do, the simulation crawls:
  - when the environment has no collisions, add boxes fitted to the map (depot, office);
  - when many models each have their own collisions, merge them into one link (hospital, bookstore, house).
- **Static models:** keep `<static>true</static>` on every include whose collisions are moved out. 46 of the hospital's models are not static on their own. Without their collisions they fell through the floor, while their invisible collisions and their place in the map stayed behind.
- **Check that the Go2 stands and walks:**
  - On a floor collision that is a flat sheet (house), the Go2 tipped over as its controllers started.
  - On a whole-building mesh used as collision, floor included (office), it could not walk.
  - Watch its pose for the first minute and send one Nav2 goal.
- **`<interpolate_x>`:** give it only to walk clips that really move forward, such as the Mingfei walk (1.37 m per cycle). On the Male visitor walk, which moves only 1.5 cm per cycle, it stalled gz-sim 8: the real-time factor dropped to about 0 whenever a sensor rendered. Without it, gz-sim also drops the clip's root (hip) height, so the Male visitor sank to his hips until his actor was raised by 0.88 m.
- **Check new people in a render:** after adding an actor, render it side-on and check its feet are on the floor. Also render the robot's camera view of anyone meant to stand in front of it.

## Licences

The worlds load the Fuel models at run time, and `fetch_world_assets` fetches the other repos; none of these are copied into this package. The HUMOTO actors in `actors/` are copied here: Sophie is an Adobe Mixamo character and the motion comes from the HUMOTO dataset, so check both licences before sharing them outside the team. The maps and the collision boxes are derived from these models. CC BY 4.0 requires attribution wherever the worlds, maps or renders of them are published.

| Model | Author | Licence |
|---|---|---|
| Depot | OpenRobotics (Rafi Abdullah, Louise Poubel) | CC BY 4.0 |
| aws-robomaker-hospital-world and aws-robomaker-bookstore-world (buildings and `aws_robomaker_*` models) | Amazon.com, Inc. | MIT-0 |
| AWS RoboMaker small house models, in easynav_playgrounds | Amazon.com, Inc.; port by Intelligent Robotics Lab (EasyNavigation) | MIT-0 (models), Apache-2.0 (package) |
| Office mesh, in clearpath_simulator | Clearpath Robotics | BSD-3-Clause |
| The hospital's 33 OpenRobotics models (furniture and equipment; listed with versions in `tools/make_hospital_world.py`) | OpenRobotics | CC BY 4.0 |
| actor (in `room.world`) | Mingfei | CC BY 4.0 |
