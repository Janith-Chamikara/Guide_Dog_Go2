"""Writes worlds/office.sdf: Clearpath's office (one textured mesh: reception, kitchen,
meeting rooms, desks), and Sophie standing in it for the mission.

  python3 tools/make_office_world.py worlds/office.sdf maps/office.yaml

The office mesh comes from clearpath_simulator (fetch_world_assets). Its own
worlds/office.sdf uses the mesh as collision too, floor included: the Go2 stood on
it but could not walk (Nav2 "failed to make progress", the spin recovery timed
out). Here the mesh is visual only; the collisions are boxes fitted to the map
(the LiDAR sees the visuals, so the map is made without them) and a ground plane
at the floor's height. The building is turned and moved so that guide_dog_mission's
hardcoded points fit (building.MISSION_POINTS); they are checked against the map.
"""
import math
import sys

from building import check_mission_points, sophie_sdf, world_head
from worldgen import boxes_sdf, load_map, map_box_collisions

OUT, MAP = sys.argv[1], sys.argv[2]

# The office's point (-1.3, -3.9) is the origin, turned -90 deg: its +y is +x
B0 = (-1.3, -3.9)
B_YAW = -math.pi / 2
B_X = -(math.cos(B_YAW) * B0[0] - math.sin(B_YAW) * B0[1])
B_Y = -(math.sin(B_YAW) * B0[0] + math.cos(B_YAW) * B0[1])


def main():
    check_mission_points(MAP)
    occ, _, origin, res = load_map(MAP)
    boxes = map_box_collisions(occ, origin, res)
    print(f'{len(boxes)} collision boxes from the map')
    header = f'''  office: Clearpath Robotics' office (clearpath_simulator, BSD-3-Clause), one textured mesh
  with reception, kitchen, meeting rooms and desks, and Sophie standing in it, for the guide
  dog mission (guide_dog_bringup) and guide_dog_sim_worlds world.launch.py (world:=office).

  - The robot spawns at the origin facing +x (slam.launch.py). The office is at
    ({B_X:g}, {B_Y:g}) turned {math.degrees(B_YAW):g} deg, so its own point ({B0[0]:g}, {B0[1]:g}) is the
    origin and its +y is +x. This placement fits guide_dog_mission's hardcoded points:
    Sophie 3.5 m ahead of the robot, and the GUIDE destination (8.5, -3.2).
  - The mesh is visual only. As collision (clearpath_simulator's worlds/office.sdf uses
    the mesh itself, floor included) the Go2 stood but could not walk on it. Collisions
    here: {len(boxes)} boxes fitted to maps/office.yaml (a box per straight wall, diagonal
    ones too, and per piece of furniture) and a ground plane at the floor's height, in the
    one link of office_collision.
  - The mesh comes from clearpath_simulator (ros2 run guide_dog_sim_worlds fetch_world_assets).
  - maps/office.yaml was built from this world with the simulated LiDAR
    (scripts/build_world_map).
  Written by tools/make_office_world.py; licences and attributions are in the package README.'''
    world = world_head(header) + f'''    <model name="office">
      <static>true</static>
      <pose>{B_X:g} {B_Y:g} 0 0 0 {B_YAW:.6f}</pose>
      <link name="office">
        <visual name="office_visual"><geometry><mesh><uri>model://office/office.dae</uri></mesh></geometry></visual>
      </link>
    </model>
    <!-- Invisible collisions: boxes fitted to maps/office.yaml, and the floor -->
    <model name="office_collision">
      <static>true</static>
      <link name="link">
        <collision name="ground_plane"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
{boxes_sdf(boxes)}
      </link>
    </model>
{sophie_sdf()}
  </world>
</sdf>
'''
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
