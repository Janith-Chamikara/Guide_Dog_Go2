# guide_dog_sim_worlds

Test worlds for the Go2 simulation. Each world is a ready-made Gazebo environment with people walking in it, and comes with its own Nav2 map. `world.launch.py` starts the whole robot stack (`unitree_go2_slam`'s `slam.launch.py`: Gazebo, CHAMP, EKF, Nav2, RViz) in one of them.

| World | Environment | People |
|---|---|---|
| `depot` (default) | Gazebo Fuel Depot warehouse | 4 walking, 1 standing |
| `hospital` | AWS RoboMaker hospital, floor 1 | 6 walking, 20 sitting or standing |
| `bookstore` | AWS RoboMaker bookstore | 5 walking, 2 standing |
| `house` | AWS RoboMaker small house | 4 walking, 1 standing |
| `office` | Clearpath Robotics' office | 4 walking, 2 standing |

## Run

From the workspace root:

```bash
colcon build --packages-select guide_dog_sim_worlds
source install/setup.bash
ros2 run guide_dog_sim_worlds fetch_world_assets                           # once: hospital, bookstore, house, office
ros2 launch guide_dog_sim_worlds world.launch.py                           # world:=depot
ros2 launch guide_dog_sim_worlds world.launch.py world:=hospital           # or bookstore, house, office
ros2 launch guide_dog_sim_worlds world.launch.py world:=office headless:=true   # no GUI, no RViz
```

- **First launch:** the Fuel models (the Depot is about 82 MB; the people and the hospital's furniture are small) download from Gazebo Fuel, so the first launch needs internet. Later launches use the cache in `~/.gz/fuel`.
- **Other assets:** the hospital, bookstore, house and office need models that are not on Fuel. `fetch_world_assets` clones their repos at pinned commits into `~/.cache/guide_dog_sim_worlds`, or into `$GUIDE_DOG_SIM_WORLDS_ASSETS` if that is set. It takes about 600 MB; of the larger repos, only the folders used are checked out. It also applies small fixes to the bookstore's model files, so they work in gz-sim 8. The pinned sources and fixes are in `config/assets.yaml`.
- **Opening a world without the robot:** `gz sim src/guide_dog_sim_worlds/worlds/<world>.sdf` works after `source install/setup.bash`, which adds the fetched assets to `GZ_SIM_RESOURCE_PATH`. Open a new terminal after fetching. Opening the world this way does not run the robot.
- **Ready time:** as with `slam.launch.py`, Nav2 is ready about 30 s after the start.
- **Start pose:** the robot spawns at the map origin facing +x, where AMCL starts, so no initial pose is needed. Each building is moved, and turned if needed, so the origin is a good starting spot.
- **After editing a world:** the worlds and maps are installed as copies, so rebuild the package.

## Worlds

Common to all five:
- **GUI view:** roofs and ceilings are removed so the GUI can look in from above.
- **Walking people:** they are actors with scripted loops.
- **Walk-up visitor:** in every world except the depot, a visitor walks up, stops 2.4 m in front of the robot facing it for 6 s, then leaves. Host mode counts a visitor as "walked up and stopped" only within 2.5 m (`stop_range`). In the robot description the D455 sits level about 0.30 m above the floor, so it shows a 1.75 m person's whole head only from about 2.1 m. At 1.5–2.1 m, its image ended at the visitor's shoulders.
- **People in the map:** standing and sitting people are named `person_*`, so the map leaves them out.

### depot

![The depot from the robot's camera](images/depot_d455.jpg)

The Gazebo Fuel **Depot**: a 30 × 15 m brick warehouse with pallet racks, shelving, crates and mezzanine stairs.

- **Frame:** the Depot is placed at x = +8 m, the frame of `nav2_bringup`'s depot map.
- **Spawn point:** the robot starts in the open west half of the hall. The nearest obstacle is 3.3 m away.
- **Collisions:** the Depot's only collision is its floor plane. The world adds 41 invisible boxes fitted to the map: the four walls plus one box per pillar, rack, shelf and crate stack.

| Person | Fuel model | What they do |
|---|---|---|
| `person_standing` | Standing person | Stands 5.1 m ahead of the spawn point, facing it |
| `walker_crossing` | FemaleVisitorWalk | Walks back and forth 3 m in front of the robot, between it and the standing person (1.0 m/s) |
| `walker_loop` | Mingfei actor (walk) | Loops the open hall, passing 1.5 m behind the spawn point (1.0 m/s) |
| `walker_aisle` | Male visitor | Walks the aisle between the pallet racks and the shelving (1.1 m/s) |
| `walker_cane` | PatientWalkingCane | Walks slowly with a cane along the south wall (0.6 m/s) |

### hospital

![The hospital lobby from the robot's camera](images/hospital_d455.jpg)

Floor 1 of the **AWS RoboMaker hospital**: a lobby with a nurses' station, waiting chairs and lifts, then corridors past wards and treatment rooms. All 180 models are kept as AWS placed them, including the 20 people they added: nurses, visitors at the desk and in the waiting chairs, a patient in a wheelchair, and patients in the wards.

- **Spawn point:** the robot starts in the lobby, 3.5 m in front of the nurses' station, facing the lifts. The nearest obstacle is 3.6 m away.
- **People in the map:** patients lying in beds are part of their bed models, so they stay in the map as furniture.
- **Raised lift landing:** the floor in front of the lifts is raised 0.175 m. The LiDAR's 0.15 m floor cut sees its edge as an obstacle, as it would see a step, so it is in the map and people walk below it.
- **Collisions:** every model's own collision shapes are moved into one link of one static model. As 180 separate static models, gz-sim tested them against each other every step, which gave a real-time factor of 0.08 even without the robot.

| Person | Fuel model | What they do |
|---|---|---|
| `visitor_walk_up` | Mingfei actor (walk, stand) | Comes from the foot of the lift landing, stops 2.4 m in front of the robot, then leaves (1.0 m/s) |
| `doctor_crossing` | DoctorFemaleWalk | Crosses the lobby 3 m in front of the robot (1.0 m/s) |
| `nurse_corridor` | NurseFemaleWalk | Walks the south corridor past the wards (1.0 m/s) |
| `visitor_corridor` | Male visitor | Walks the north corridor (1.1 m/s) |
| `patient_cane` | PatientWalkingCane | Walks slowly with a cane in the corridor north of the lifts (0.6 m/s) |
| `child` | VisitorKidWalk | Walks between the lobby and the end of the north waiting chairs (0.9 m/s) |

### bookstore

![The bookstore from the robot's camera](images/bookstore_d455.jpg)

The **AWS RoboMaker bookstore**: a shop with bookshelves, rows of tables with tablets and stools, a curved info desk and a large shop window. All 139 models are kept as AWS placed them.

- **Spawn point:** the robot starts just inside the entrance, facing the info desk. The nearest obstacle is 1.4 m away.
- **Narrow aisles:** stools stand at the table ends, so the walking paths keep only 0.45 m from mapped obstacles.
- **Collisions:** merged into one link, as in the hospital.

| Person | Fuel model | What they do |
|---|---|---|
| `visitor_walk_up` | Mingfei actor (walk, stand) | Comes in at the door, stops 2.4 m in front of the robot, then leaves (1.0 m/s) |
| `shopper_tables` | FemaleVisitorWalk | Walks the aisle between the rows of tables (1.0 m/s) |
| `shopper_shelves` | Male visitor | Walks past the shelves in the middle of the shop (1.1 m/s) |
| `child` | VisitorKidWalk | Walks an aisle between the shelves to the back of the shop (0.9 m/s) |
| `patient_cane` | PatientWalkingCane | Walks slowly with a cane down the aisle by the long table (0.6 m/s) |
| `person_cashier` | Standing person | Stands behind the info desk, facing the shop |
| `person_browsing` | FemaleVisitor | Stands at the bookshelves on the east wall, facing them |

### house

![The house from the robot's camera](images/house_d455.jpg)

The **AWS RoboMaker small house**, as ported to gz-sim by EasyNavigation: a kitchen and dining area, a living room with an L-shaped sofa and TV, a bedroom and a small gym. All 86 models are kept as placed.

- **Spawn point:** the robot starts on the open floor by the front door, facing the kitchen. The nearest obstacle is 1.1 m away.
- **Floor:** the house's floor collision is a flat sheet with no thickness. On it, the Go2 tipped over as it stood up. A ground plane at the floor's height replaces it; the other collisions are merged into one link.

| Person | Fuel model | What they do |
|---|---|---|
| `resident_walk_up` | Mingfei actor (walk, stand) | Comes from the gym side, stops 2.4 m in front of the robot, then leaves (1.0 m/s) |
| `family_crossing` | FemaleVisitorWalk | Walks between the living room and the kitchen, 1.4 m in front of the robot (1.0 m/s) |
| `child` | VisitorKidWalk | Walks round the sofa (0.9 m/s) |
| `elder_cane` | PatientWalkingCane | Walks slowly with a cane between the bedroom side and the living room (0.5 m/s) |
| `person_cooking` | FemaleVisitor | Stands at the cooking bench, facing it |

### office

![The office from the robot's camera](images/office_d455.jpg)

**Clearpath Robotics' office**: one textured mesh with a reception lobby, a kitchen island with stools, glass-walled meeting rooms, desks and diagonal walls.

- **Spawn point:** the robot starts in the lobby facing the kitchen island; the office is turned 180°. The nearest obstacle is 1.0 m away.
- **Collisions:** Clearpath's own world uses the mesh itself as the collision, floor included. On it the Go2 stood but could not walk: Nav2 reported "failed to make progress", and its recovery spin timed out. Here the mesh is visual only. The collisions are a ground plane at the floor's height plus 295 boxes fitted to the map: one per straight wall (found with a Hough transform, diagonal walls too) and one per piece of furniture. Breaking the map into row-by-row strips instead gave 892 boxes and a real-time factor of 0.27.

| Person | Fuel model | What they do |
|---|---|---|
| `visitor_walk_up` | Mingfei actor (walk, stand) | Comes across the lobby, stops 2.4 m in front of the robot, then leaves (1.0 m/s) |
| `coworker_crossing` | FemaleVisitorWalk | Crosses the lobby 1.5 m in front of the robot (1.0 m/s) |
| `coworker_corridor` | Male visitor | Walks the corridor between the meeting rooms, 6–12 m behind the robot (1.1 m/s) |
| `visitor_cane` | PatientWalkingCane | Walks slowly with a cane in the north of the lobby (0.6 m/s) |
| `person_kitchen_1`, `person_kitchen_2` | Standing person, FemaleVisitor | Stand by the kitchen island, talking |

### Maps

`maps/<world>.yaml` was made from each world, without the people, by `build_world_map` (simulated LiDAR, see below).

### Tested

On 2026-11-04 and 05, on a laptop with Intel UHD 620 graphics, headless. The hospital and bookstore ran before their walk-up visitor's stop moved from 2.2 m to 2.4 m.

| Check | depot | hospital | bookstore | house | office |
|---|---|---|---|---|---|
| Real-time factor with the robot (`room.world`: 0.60) | 0.55 | 0.48 | 0.41 | 0.46 | 0.44 |
| Nav2 goal | 5 m away: reached | 13 m, round the nurses' station into a corridor: reached, 0.50 m off | Round the info desk to the tables: reached, 0.33 m off | 11 m, into the bedroom: reached, 0.32 m off | 9 m behind, into the meeting-room corridor: reached, 0.34 m off |
| AMCL position vs ground truth | Within 5 cm | Within 1 cm | Within 6 cm | Within 6 cm | Within 8 cm |
| `/scan` points within 0.10 m of the map, at the goal | 96 % | 98 % | 95 % | 84 % (a walker in the room) | 91 % |
| People in the D455 images | All visible | All visible | All visible | All visible | All visible |

### Limits

- **People and the robot:** walking people have no collisions and do not avoid the robot; they walk through it. Nav2 still sees them, because the LiDAR does. The standing and sitting people do have collisions.
- **Repetition:** the walks are fixed loops, so the same people repeat the same paths.
- **Camera range:** the D455 in the robot description clips at 10 m (`realsense_d455.xacro`), so its images show nothing beyond that.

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
- **People:** they write the people's scripts, and check each walking path against the map.
- **Order:** the generators need a map of the world, so build it first and then regenerate.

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

The worlds load the Fuel models at run time, and `fetch_world_assets` fetches the other repos; none of these are copied into this package. The maps and the collision boxes are derived from these models. CC BY 4.0 requires attribution wherever the worlds, maps or renders of them are published.

| Model | Author | Licence |
|---|---|---|
| Depot | OpenRobotics (Rafi Abdullah, Louise Poubel) | CC BY 4.0 |
| aws-robomaker-hospital-world and aws-robomaker-bookstore-world (buildings and `aws_robomaker_*` models) | Amazon.com, Inc. | MIT-0 |
| AWS RoboMaker small house models, in easynav_playgrounds | Amazon.com, Inc.; port by Intelligent Robotics Lab (EasyNavigation) | MIT-0 (models), Apache-2.0 (package) |
| Office mesh, in clearpath_simulator | Clearpath Robotics | BSD-3-Clause |
| The hospital's 43 OpenRobotics models (furniture, equipment and the people AWS placed; listed with versions in `tools/make_hospital_world.py`), and FemaleVisitor | OpenRobotics | CC BY 4.0 |
| actor (walk, stand) | Mingfei | CC BY 4.0 |
| FemaleVisitorWalk, DoctorFemaleWalk, NurseFemaleWalk, PatientWalkingCane, VisitorKidWalk | Luca | CC BY 4.0 |
| Male visitor | OpenRobotics (Wan Yi Seow) | CC0 1.0 |
| Standing person | OpenRobotics (made with MakeHuman) | CC0 1.0 |
