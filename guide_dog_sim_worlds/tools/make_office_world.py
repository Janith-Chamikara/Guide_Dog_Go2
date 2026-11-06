"""Writes worlds/office.sdf: Clearpath's office (one textured mesh: reception, kitchen,
meeting rooms, desks) with Fuel people walking and standing in it.

  python3 tools/make_office_world.py worlds/office.sdf maps/office.yaml

The office mesh comes from clearpath_simulator (fetch_world_assets). Its own
worlds/office.sdf uses the mesh as collision too, floor included: the Go2 stood on
it but could not walk (Nav2 "failed to make progress", the spin recovery timed
out). Here the mesh is visual only; the collisions are boxes fitted to the map
(the LiDAR sees the visuals, so the map is made without them) and a ground plane
at the floor's height. The building is turned so that the robot, which
slam.launch.py spawns at the origin facing +x, starts in the lobby facing the
kitchen. Each walking path is checked against the map.
"""
import math
import sys

from building import check_walkers, world_head
from worldgen import actor_legs_sdf, boxes_sdf, load_map, map_box_collisions

OUT, MAP = sys.argv[1], sys.argv[2]

# The office's point (0, 0) is the origin, turned 180 deg: its -x (to the kitchen) is +x
B_YAW = math.pi

MINGFEI = 'https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes'
LUCA = 'https://fuel.gazebosim.org/1.0/luca/models'
FEMALE = f'{LUCA}/femalevisitorwalk/1/files/meshes/FemaleVisitorWalk.dae'
CANE = f'{LUCA}/patientwalkingcane/1/files/meshes/PatientWalkingCane.dae'
MALE = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Male visitor/2/files/meshes/MaleVisitorWalk.dae'


def W(x, y):
    """A point in the world frame (the map's)."""
    return (x, y)


# Walkers, in the world frame: the robot starts at the origin facing +x, the kitchen
# island is 4.4-6.7 m ahead, the meeting-room corridor behind the robot. A walk-up visitor
# stops 2.4 m from the robot (see make_hospital_world.py). Mingfei: walk with root motion
# (<interpolate_x>, origin at the hips, z 1.0) and a stand clip. Luca clips: z 0. Male
# visitor: no <interpolate_x> (it stalls gz-sim 8 on this clip), origin raised 0.88 m.
WALKERS = [
    ('visitor_walk_up', f'{MINGFEI}/walk.dae',
     {'walk': (f'{MINGFEI}/walk.dae', 1.0, True), 'stand': (f'{MINGFEI}/stand.dae', 1.0, False)},
     [('walk', [W(2.8, -4.5), W(2.4, 0.0)], 1.0), ('stand', 6.0, math.pi),
      ('walk', [W(2.4, 0.0), W(3.0, -3.0), W(2.8, -4.5)], 1.0)],
     'comes across the lobby, stops 2.4 m in front of the robot facing it for 6 s, then leaves'),
    ('coworker_crossing', FEMALE, {'walk': (FEMALE, 0.0, False)},
     [('walk', [W(1.5, 3.0), W(1.5, -4.5), W(1.5, 3.0)], 1.0)],
     'crosses the lobby 1.5 m in front of the robot'),
    ('coworker_corridor', MALE, {'walk': (MALE, 0.88, False)},
     [('walk', [W(-5.9, -1.2), W(-12.2, -1.2), W(-5.9, -1.2)], 1.1)],
     'walks the corridor between the meeting rooms, 6-12 m behind the robot'),
    ('visitor_cane', CANE, {'walk': (CANE, 0.0, False)},
     [('walk', [W(2.9, 2.0), W(2.9, 5.0), W(2.9, 2.0)], 0.6)],
     'walks slowly with a cane in the north of the lobby'),
]
# Standing people (Fuel models whose front is their -y): name, uri, world x, y, facing
STANDING = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person/3'
VISITOR = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/FemaleVisitor/2'
STANDERS = [
    ('person_kitchen_1', STANDING, 4.0, 1.9, -0.6, 'by the kitchen island, talking'),
    ('person_kitchen_2', VISITOR, 4.6, 2.6, -0.6 + math.pi, 'by the kitchen island, talking'),
]


def main():
    check_walkers(MAP, WALKERS, min_clear=0.45)
    occ, _, origin, res = load_map(MAP)
    boxes = map_box_collisions(occ, origin, res)
    print(f'{len(boxes)} collision boxes from the map')
    header = f'''  office: Clearpath Robotics' office (clearpath_simulator, BSD-3-Clause), one textured mesh
  with reception, kitchen, meeting rooms and desks, plus Fuel people walking and standing,
  for guide_dog_sim_worlds world.launch.py (world:=office).

  - The robot spawns at the origin facing +x (slam.launch.py): in the lobby, facing the
    kitchen island. The office is turned 180 deg about the origin.
  - The mesh is visual only. As collision (clearpath_simulator's worlds/office.sdf uses
    the mesh itself, floor included) the Go2 stood but could not walk on it. Collisions
    here: {len(boxes)} boxes fitted to maps/office.yaml (a box per straight wall, diagonal
    ones too, and per piece of furniture) and a ground plane at the floor's height, in the
    one link of office_collision.
  - The mesh comes from clearpath_simulator (ros2 run guide_dog_sim_worlds fetch_world_assets).
  - Walking people are actors with scripted loops; they have no collisions and do not
    avoid the robot. visitor_walk_up stops 2.4 m in front of the robot for 6 s on each loop.
    The standing people are named person_* (left out of the map).
  - maps/office.yaml was built from this world with the simulated LiDAR, without the
    people (scripts/build_world_map).
  Written by tools/make_office_world.py; licences and attributions are in the package README.'''
    standers = '\n'.join(
        f'''    <!-- {n}: stands {what} -->
    <include><uri>{u}</uri><name>{n}</name><pose>{x:g} {y:g} 0 0 0 {face + math.pi / 2:.4f}</pose><static>true</static></include>'''
        for n, u, x, y, face, what in STANDERS)
    actors = '\n'.join(actor_legs_sdf(n, skin, anims, legs, what) for n, skin, anims, legs, what in WALKERS)
    world = world_head(header) + f'''    <model name="office">
      <static>true</static>
      <pose>0 0 0 0 0 {B_YAW:.6f}</pose>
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

{standers}

{actors}
  </world>
</sdf>
'''
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
