"""Writes worlds/house.sdf: the AWS RoboMaker small house (kitchen, living room, bedroom,
gym) with its furniture, Fuel people walking and one standing in it.

  python3 tools/make_house_world.py worlds/house.sdf \\
      ~/.cache/guide_dog_sim_worlds/easynav_playgrounds/playground_kobuki/easynav_playground_kobuki_worlds/worlds/small_house.world \\
      [maps/house.yaml]

Everything small_house.world includes is kept as placed, except the ceiling (removed so
that the GUI can look in). The building is turned and moved so that the robot, which
slam.launch.py spawns at the origin facing +x, starts on the open floor by the front
door, facing the kitchen. With a map of this world, each walking path is checked.
"""
import math
import os
import sys

from building import building_world, check_walkers, fuel_uri_of, model_sdf_finder, world_includes

OUT, SRC_WORLD = sys.argv[1], sys.argv[2]
MAP = sys.argv[3] if len(sys.argv) > 3 else None

# The house's point (5.5, -3.0), by the front door, is the origin; its +y (to the kitchen) is +x
B0 = (5.5, -3.0)
B_YAW = -math.pi / 2
B_X = -(math.cos(B_YAW) * B0[0] - math.sin(B_YAW) * B0[1])
B_Y = -(math.sin(B_YAW) * B0[0] + math.cos(B_YAW) * B0[1])
SKIP = {'aws_robomaker_residential_RoomCeiling_01'}

MINGFEI = 'https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes'
LUCA = 'https://fuel.gazebosim.org/1.0/luca/models'
FEMALE = f'{LUCA}/femalevisitorwalk/1/files/meshes/FemaleVisitorWalk.dae'
CANE = f'{LUCA}/patientwalkingcane/1/files/meshes/PatientWalkingCane.dae'
KID = f'{LUCA}/visitorkidwalk/1/files/meshes/VisitorKidWalk.dae'


def w(x, y):
    """A point of the house's own frame (small_house.world's) in the world frame."""
    c, s = math.cos(B_YAW), math.sin(B_YAW)
    return (round(B_X + c * x - s * y, 3), round(B_Y + s * x + c * y, 3))


def W(x, y):
    """A point already in the world frame (the map's)."""
    return (x, y)


# Walkers, written in the house's frame (front door (6, -5.6), sofa (0.3, -1.9), kitchen
# table (6.5, 1), bedroom west of x -2.5, gym north of y 3), or in the world frame (W). A walk-up visitor stops 2.4 m
# from the robot (see make_hospital_world.py). Mingfei: walk with root motion
# (<interpolate_x>, origin at the hips, z 1.0) and a stand clip; Luca clips: z 0.
WALKERS = [
    ('resident_walk_up', f'{MINGFEI}/walk.dae',
     {'walk': (f'{MINGFEI}/walk.dae', 1.0, True), 'stand': (f'{MINGFEI}/stand.dae', 1.0, False)},
     [('walk', [w(3.0, 1.5), w(5.5, -0.6)], 1.0), ('stand', 6.0, math.pi),
      ('walk', [w(5.5, -0.6), w(3.2, -0.4), w(3.0, 1.5)], 1.0)],
     'comes from the gym side, stops 2.4 m in front of the robot facing it for 6 s, then leaves'),
    ('family_crossing', FEMALE, {'walk': (FEMALE, 0.0, False)},
     [('walk', [W(1.4, 2.0), W(1.4, -2.1), W(1.4, 2.0)], 1.0)],
     'walks between the living room and the kitchen, 1.4 m in front of the robot'),
    ('child', KID, {'walk': (KID, 0.0, False)},
     [('walk', [W(-1.0, 7.2), W(3.0, 7.2), W(3.0, 2.4), W(-1.0, 2.4), W(-1.0, 7.2)], 0.9)],
     'walks round the sofa'),
    ('elder_cane', CANE, {'walk': (CANE, 0.0, False)},
     [('walk', [w(-6.5, -0.4), w(-1.8, -0.4), w(-6.5, -0.4)], 0.5)],
     'walks slowly with a cane between the bedroom side and the living room'),
]
# Standing people (Fuel models whose front is their -y): name, uri, house x, y, facing
VISITOR = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/FemaleVisitor/2'
STANDERS = [
    ('person_cooking', VISITOR, 8.0, -3.4, 0.0, 'at the cooking bench, facing it'),
]


def standers_sdf():
    out = []
    for name, uri, x, y, face, what in STANDERS:
        wx, wy = w(x, y)
        out.append(f'''    <!-- {name}: stands {what} -->
    <include><uri>{uri}</uri><name>{name}</name><pose>{wx:g} {wy:g} 0 0 0 {face + B_YAW + math.pi / 2:.4f}</pose><static>true</static></include>''')
    return '\n' + '\n'.join(out) + '\n'


def main():
    incs = world_includes(SRC_WORLD, fuel_uri_of(['aws_robomaker_'], {}), SKIP)
    print(f'{len(incs)} models from {SRC_WORLD}')
    if MAP:
        check_walkers(MAP, WALKERS, min_clear=0.45)
    header = f'''  house: the AWS RoboMaker small house (aws-robomaker-small-house-world, MIT-0, as ported to
  gz-sim in EasyNavigation's easynav_playgrounds, Apache-2.0) with its furniture, plus Fuel
  people walking and one standing, for guide_dog_sim_worlds world.launch.py (world:=house).

  - The robot spawns at the origin facing +x (slam.launch.py): on the open floor by the front
    door, facing the kitchen. The house is at ({B_X:g}, {B_Y:g}) turned {math.degrees(B_YAW):g} deg,
    so its own point ({B0[0]:g}, {B0[1]:g}) is the origin and its +y is +x.
  - From small_house.world: everything but the ceiling (removed so that the GUI can look in).
  - Collisions: every model's own collision shapes, moved into the one link of
    house_collision (and removed from the models), so that gz-sim does not test the static
    models against each other. The floor's own collision is a flat sheet without thickness,
    on which the Go2 tipped over as it stood up: the ground plane at z = 0 replaces it.
  - The aws_robomaker models come from easynav_playgrounds (ros2 run guide_dog_sim_worlds
    fetch_world_assets).
  - Walking people are actors with scripted loops; they have no collisions and do not
    avoid the robot. resident_walk_up stops 2.4 m in front of the robot for 6 s on each loop.
    The standing person is named person_* (left out of the map).
  - maps/house.yaml was built from this world with the simulated LiDAR, without the
    people (scripts/build_world_map).
  Written by tools/make_house_world.py; licences and attributions are in the package README.'''
    models = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(SRC_WORLD))), 'models')
    # The floor's collision is a flat sheet at z 0 (no thickness): the Go2 tipped over as
    # it stood up on it. The ground plane at z 0 is the floor instead.
    world = building_world(header, 'house', 'small_house.world', (B_X, B_Y, B_YAW), incs, WALKERS,
                           model_sdf_finder(models), extra=standers_sdf(), ground_z=0.0,
                           floor_models={'FloorB_01_001'})
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
