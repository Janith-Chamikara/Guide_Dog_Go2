"""Writes worlds/house.sdf: the AWS RoboMaker small house (kitchen, living room, bedroom,
gym) with its furniture, and Sophie standing in the living room for the mission.

  python3 tools/make_house_world.py worlds/house.sdf \\
      ~/.cache/guide_dog_sim_worlds/easynav_playgrounds/playground_kobuki/easynav_playground_kobuki_worlds/worlds/small_house.world \\
      [maps/house.yaml]

Everything small_house.world includes is kept as placed, except the ceiling (removed so
that the GUI can look in). The building is turned and moved so that guide_dog_mission's
hardcoded points fit: the robot, which slam.launch.py spawns at the origin facing +x,
starts on the open floor by the front door facing the living room, where Sophie stands
3.5 m ahead (as in room_human_aligned.world), and the GUIDE destination (8.5, -3.2) is
at the gym end of the living room. With a map of this world, those points are checked.
"""
import math
import os
import sys

from building import building_world, check_mission_points, fuel_uri_of, model_sdf_finder, sophie_sdf, world_includes

OUT, SRC_WORLD = sys.argv[1], sys.argv[2]
MAP = sys.argv[3] if len(sys.argv) > 3 else None

# The house's point (7.2, -1.4), by the front door, is the origin; its -x (to the living room) is +x
B0 = (7.2, -1.4)
B_YAW = math.pi
B_X = -(math.cos(B_YAW) * B0[0] - math.sin(B_YAW) * B0[1])
B_Y = -(math.sin(B_YAW) * B0[0] + math.cos(B_YAW) * B0[1])
SKIP = {'aws_robomaker_residential_RoomCeiling_01'}


def main():
    incs = world_includes(SRC_WORLD, fuel_uri_of(['aws_robomaker_'], {}), SKIP)
    print(f'{len(incs)} models from {SRC_WORLD}')
    if MAP:
        check_mission_points(MAP)
    header = f'''  house: the AWS RoboMaker small house (aws-robomaker-small-house-world, MIT-0, as ported to
  gz-sim in EasyNavigation's easynav_playgrounds, Apache-2.0) with its furniture, and Sophie
  standing in the living room, for the guide dog mission (guide_dog_bringup) and
  guide_dog_sim_worlds world.launch.py (world:=house).

  - The robot spawns at the origin facing +x (slam.launch.py): on the open floor by the front
    door, facing the living room. The house is at ({B_X:g}, {B_Y:g}) turned {math.degrees(B_YAW):g} deg,
    so its own point ({B0[0]:g}, {B0[1]:g}) is the origin and its -x is +x. This placement
    fits guide_dog_mission's hardcoded points: Sophie 3.5 m ahead of the robot, and the
    GUIDE destination (8.5, -3.2) at the gym end of the living room.
  - From small_house.world: everything but the ceiling (removed so that the GUI can look in).
  - Collisions: every model's own collision shapes, moved into the one link of
    house_collision (and removed from the models), so that gz-sim does not test the static
    models against each other. The floor's own collision is a flat sheet without thickness,
    on which the Go2 tipped over as it stood up: the ground plane at z = 0 replaces it.
  - The aws_robomaker models come from easynav_playgrounds (ros2 run guide_dog_sim_worlds
    fetch_world_assets).
  - maps/house.yaml was built from this world with the simulated LiDAR (scripts/build_world_map,
    which leaves actors out).
  Written by tools/make_house_world.py; licences and attributions are in the package README.'''
    models = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(SRC_WORLD))), 'models')
    # The floor's collision is a flat sheet at z 0 (no thickness): the Go2 tipped over as
    # it stood up on it. The ground plane at z 0 is the floor instead.
    world = building_world(header, 'house', 'small_house.world', (B_X, B_Y, B_YAW), incs,
                           model_sdf_finder(models), extra=sophie_sdf(), ground_z=0.0,
                           floor_models={'FloorB_01_001'})
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
