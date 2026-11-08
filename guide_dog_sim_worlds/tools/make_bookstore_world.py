"""Writes worlds/bookstore.sdf: the AWS RoboMaker bookstore with its shelves, tables
and info desk, and Sophie standing in it for the mission.

  python3 tools/make_bookstore_world.py worlds/bookstore.sdf \\
      ~/.cache/guide_dog_sim_worlds/aws-robomaker-bookstore-world/worlds/bookstore.world [maps/bookstore.yaml]

Everything bookstore.world includes is kept as AWS placed it, except the ceiling
(removed so that the GUI can look in). The building is turned and moved so that
guide_dog_mission's hardcoded points fit (building.MISSION_POINTS): the robot, which
slam.launch.py spawns at the origin facing +x, starts in an aisle between the
bookshelves. With a map of this world, those points are checked against it.
"""
import math
import os
import sys

from building import building_world, check_mission_points, fuel_uri_of, model_sdf_finder, sophie_sdf, world_includes

OUT, AWS_WORLD = sys.argv[1], sys.argv[2]
MAP = sys.argv[3] if len(sys.argv) > 3 else None

# The building's point (0.1, 2.3) is the origin, turned 90 deg: its -y is +x
B0 = (0.1, 2.3)
B_YAW = math.pi / 2
B_X = -(math.cos(B_YAW) * B0[0] - math.sin(B_YAW) * B0[1])
B_Y = -(math.sin(B_YAW) * B0[0] + math.cos(B_YAW) * B0[1])
SKIP = {'aws_robomaker_retail_RetailShopCeiling_01'}


def main():
    incs = world_includes(AWS_WORLD, fuel_uri_of(['aws_robomaker_'], {}), SKIP)
    print(f'{len(incs)} models from {AWS_WORLD}')
    if MAP:
        check_mission_points(MAP)
    header = f'''  bookstore: the AWS RoboMaker bookstore (aws-robomaker-bookstore-world, MIT-0) with its
  shelves, tables and info desk, and Sophie standing in it, for the guide dog mission
  (guide_dog_bringup) and guide_dog_sim_worlds world.launch.py (world:=bookstore).

  - The robot spawns at the origin facing +x (slam.launch.py), in an aisle between the
    bookshelves. The building is at ({B_X:g}, {B_Y:g}) turned {math.degrees(B_YAW):g} deg,
    so its own point ({B0[0]:g}, {B0[1]:g}) is the origin and its -y is +x. This placement fits
    guide_dog_mission's hardcoded points: Sophie 3.5 m ahead of the robot, and the GUIDE
    destination (8.5, -3.2).
  - From bookstore.world: everything but the ceiling (removed so that the GUI can look in).
  - Collisions: every model's own collision shapes, moved into the one link of
    bookstore_collision (and removed from the models), so that gz-sim does not test the
    static models against each other.
  - The aws_robomaker models come from the AWS repo (ros2 run guide_dog_sim_worlds
    fetch_world_assets, which also fixes their file:// mesh URIs).
  - maps/bookstore.yaml was built from this world with the simulated LiDAR
    (scripts/build_world_map).
  Written by tools/make_bookstore_world.py; licences and attributions are in the package README.'''
    models = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(AWS_WORLD))), 'models')
    world = building_world(header, 'bookstore', 'bookstore.world', (B_X, B_Y, B_YAW), incs,
                           model_sdf_finder(models), extra=sophie_sdf())
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
