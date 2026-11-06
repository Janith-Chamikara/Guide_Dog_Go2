"""Writes worlds/bookstore.sdf: the AWS RoboMaker bookstore with its shelves, tables
and info desk, Fuel people walking and standing in it.

  python3 tools/make_bookstore_world.py worlds/bookstore.sdf \\
      ~/.cache/guide_dog_sim_worlds/aws-robomaker-bookstore-world/worlds/bookstore.world [maps/bookstore.yaml]

Everything bookstore.world includes is kept as AWS placed it, except the ceiling
(removed so that the GUI can look in). The building is moved so that the robot,
which slam.launch.py spawns at the origin facing +x, starts just inside the
entrance, facing the info desk. With a map of this world, each walking path is
checked against it.
"""
import math
import os
import sys

from building import building_world, check_walkers, fuel_uri_of, model_sdf_finder, world_includes

OUT, AWS_WORLD = sys.argv[1], sys.argv[2]
MAP = sys.argv[3] if len(sys.argv) > 3 else None

# The building's point (-3, 5.3), inside the door, is the origin; no turn
B0 = (-3.0, 5.3)
B_X, B_Y, B_YAW = -B0[0], -B0[1], 0.0
SKIP = {'aws_robomaker_retail_RetailShopCeiling_01'}

MINGFEI = 'https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes'
LUCA = 'https://fuel.gazebosim.org/1.0/luca/models'
FEMALE = f'{LUCA}/femalevisitorwalk/1/files/meshes/FemaleVisitorWalk.dae'
CANE = f'{LUCA}/patientwalkingcane/1/files/meshes/PatientWalkingCane.dae'
KID = f'{LUCA}/visitorkidwalk/1/files/meshes/VisitorKidWalk.dae'
MALE = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Male visitor/2/files/meshes/MaleVisitorWalk.dae'


def w(x, y):
    """A point of the building's own frame (bookstore.world's) in the world frame."""
    return (round(x + B_X, 3), round(y + B_Y, 3))


def W(x, y):
    """A point already in the world frame."""
    return (x, y)


# A walk-up visitor stops 2.4 m from the robot (see make_hospital_world.py).
# Walkers, in the world frame (the map's): the robot starts at the origin facing +x, the
# door is at (0.5, 1.9) and the info desk 4 m ahead. The aisles are narrow (stools at the
# table ends): paths keep 0.45 m from the mapped obstacles. Mingfei: walk with root motion (<interpolate_x>, origin at the hips, z 1.0)
# and a stand clip. Luca clips: no root motion, z 0. Male visitor: no <interpolate_x>
# (it stalls gz-sim 8 on this clip), so his origin is raised by his hip height, 0.88 m.
WALKERS = [
    ('visitor_walk_up', f'{MINGFEI}/walk.dae',
     {'walk': (f'{MINGFEI}/walk.dae', 1.0, True), 'stand': (f'{MINGFEI}/stand.dae', 1.0, False)},
     [('walk', [W(0.6, 1.1), W(2.4, 0.0)], 1.0), ('stand', 6.0, math.pi),
      ('walk', [W(2.4, 0.0), W(1.3, 0.9), W(0.6, 1.1)], 1.0)],
     'comes in at the door, stops 2.4 m in front of the robot facing it for 6 s, then leaves'),
    ('shopper_tables', FEMALE, {'walk': (FEMALE, 0.0, False)},
     [('walk', [W(-0.9, -3.4), W(4.9, -3.4), W(-0.9, -3.4)], 1.0)],
     'walks the aisle between the rows of tables'),
    ('shopper_shelves', MALE, {'walk': (MALE, 0.88, False)},
     [('walk', [W(-1.0, -5.5), W(6.8, -5.5), W(-1.0, -5.5)], 1.1)],
     'walks past the shelves in the middle of the shop'),
    ('child', KID, {'walk': (KID, 0.0, False)},
     [('walk', [W(3.45, -6.6), W(3.45, -11.2), W(3.45, -6.6)], 0.9)],
     'walks an aisle between the shelves to the back of the shop'),
    ('patient_cane', CANE, {'walk': (CANE, 0.0, False)},
     [('walk', [W(-0.55, -6.1), W(-0.55, -11.2), W(-0.55, -6.1)], 0.6)],
     'walks slowly with a cane down the aisle by the long table'),
]
# Standing people (Fuel models whose front is their -y): name, uri, building x, y, facing
STANDING = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person/3'
VISITOR = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/FemaleVisitor/2'
STANDERS = [
    ('person_cashier', STANDING, 1.9, 5.6, math.pi, 'behind the info desk, beside its monitor, facing the shop'),
    ('person_browsing', VISITOR, 6.6, 1.3, 0.0, 'at the bookshelves on the east wall, facing them'),
]


def standers_sdf():
    out = []
    for name, uri, x, y, face, what in STANDERS:
        wx, wy = w(x, y)
        out.append(f'''    <!-- {name}: stands {what} -->
    <include><uri>{uri}</uri><name>{name}</name><pose>{wx:g} {wy:g} 0 0 0 {face + math.pi / 2:.4f}</pose><static>true</static></include>''')
    return '\n' + '\n'.join(out) + '\n'


def main():
    incs = world_includes(AWS_WORLD, fuel_uri_of(['aws_robomaker_'], {}), SKIP)
    print(f'{len(incs)} models from {AWS_WORLD}')
    if MAP:
        check_walkers(MAP, WALKERS, min_clear=0.4)
    header = f'''  bookstore: the AWS RoboMaker bookstore (aws-robomaker-bookstore-world, MIT-0) with its
  shelves, tables and info desk, plus Fuel people walking and standing, for
  guide_dog_sim_worlds world.launch.py (world:=bookstore).

  - The robot spawns at the origin facing +x (slam.launch.py): just inside the entrance,
    facing the info desk. The building is at ({B_X:g}, {B_Y:g}), so its own point
    ({B0[0]:g}, {B0[1]:g}) is the origin.
  - From bookstore.world: everything but the ceiling (removed so that the GUI can look in).
  - Collisions: every model's own collision shapes, moved into the one link of
    bookstore_collision (and removed from the models), so that gz-sim does not test the
    static models against each other.
  - The aws_robomaker models come from the AWS repo (ros2 run guide_dog_sim_worlds
    fetch_world_assets, which also fixes their file:// mesh URIs).
  - Walking people are actors with scripted loops; they have no collisions and do not
    avoid the robot. visitor_walk_up stops 2.4 m in front of the robot for 6 s on each loop.
    The standing people are named person_* (left out of the map).
  - maps/bookstore.yaml was built from this world with the simulated LiDAR, without the
    people (scripts/build_world_map).
  Written by tools/make_bookstore_world.py; licences and attributions are in the package README.'''
    models = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(AWS_WORLD))), 'models')
    world = building_world(header, 'bookstore', 'bookstore.world', (B_X, B_Y, B_YAW), incs, WALKERS,
                           model_sdf_finder(models), extra=standers_sdf())
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
