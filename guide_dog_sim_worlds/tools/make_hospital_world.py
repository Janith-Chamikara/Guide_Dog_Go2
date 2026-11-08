"""Writes worlds/hospital.sdf: the AWS RoboMaker hospital (floor 1) with its own
furniture, without its people, and Sophie standing in the lobby for the mission.

  python3 tools/make_hospital_world.py worlds/hospital.sdf \\
      ~/.cache/guide_dog_sim_worlds/aws-robomaker-hospital-world/worlds/hospital.world [maps/hospital.yaml]

Everything the AWS world includes is kept as AWS placed it, except its ground plane
and sun (this world has its own) and the ceiling (removed so that the GUI can look in).
Its OpenRobotics models come from Gazebo Fuel at pinned versions; its own aws_robomaker
models from the AWS repo (fetch_world_assets). The building is turned and moved so
that guide_dog_mission's hardcoded points fit (building.MISSION_POINTS): the robot,
which slam.launch.py spawns at the origin facing +x, starts in the lobby facing the
lifts. With a map of this world, those points are checked against it.
"""
import math
import os
import sys

from building import building_world, check_mission_points, fuel_uri_of, model_sdf_finder, sophie_sdf, world_includes

OUT, AWS_WORLD = sys.argv[1], sys.argv[2]
MAP = sys.argv[3] if len(sys.argv) > 3 else None

# The building's point (-2.9, 7.3), in the lobby, is the origin; its +y (to the lifts) is +x
B0 = (-2.9, 7.3)
B_YAW = -math.pi / 2
B_X = -(math.cos(B_YAW) * B0[0] - math.sin(B_YAW) * B0[1])
B_Y = -(math.sin(B_YAW) * B0[0] + math.cos(B_YAW) * B0[1])
SKIP = {'sun', 'ground_plane', 'aws_robomaker_hospital_floor_01_ceiling'}
# The people AWS placed (sitting, standing, in a wheelchair) are left out. Patients lying
# in beds stay: each is one model with the bed (TrolleyBedPatient, MalePatientBed).
PEOPLE = {'Scrubs', 'MaleVisitorSit', 'FemaleVisitorSit', 'VisitorKidSit', 'PatientFSit', 'ElderMalePatient',
          'ElderLadyPatient', 'PatientWheelChair', 'MaleVisitorOnPhone', 'FemaleVisitor'}

# The OpenRobotics models of hospital.world (people left out) at their current Fuel versions
# (2026-11-04), all CC BY 4.0
FUEL_VERSIONS = {
    'AdjTable': 4, 'AnesthesiaMachine': 2, 'BMWCart': 2, 'BPCart': 2, 'BedTable': 2, 'BedsideTable': 2,
    'BloodPressureMonitor': 2, 'CGMClassic': 4, 'Chair': 3, 'Drawer': 2, 'IVStand': 2, 'InstrumentCart1': 2,
    'InstrumentCart2': 2, 'KitchenSink': 2, 'MalePatientBed': 2, 'MetalCabinet': 2, 'MopCart3': 2,
    'OfficeChairBlack': 2, 'ParkingTrolleyMax': 3, 'ParkingTrolleyMin': 3, 'PotatoChipChair': 3, 'Shower': 2,
    'StorageRack': 2, 'StorageRackCoverOpen': 2, 'StorageRackCovered': 2, 'SurgicalTrolley': 2,
    'SurgicalTrolleyMed': 2, 'Toilet': 2, 'TrolleyBed': 3, 'TrolleyBedPatient': 3, 'VendingMachine': 3,
    'WhiteChipChair': 3, 'XRayMachine': 2,
}


def main():
    incs = world_includes(AWS_WORLD, fuel_uri_of(['aws_robomaker_'], FUEL_VERSIONS), SKIP | PEOPLE)
    print(f'{len(incs)} models from {AWS_WORLD}')
    if MAP:
        check_mission_points(MAP)
    header = f'''  hospital: floor 1 of the AWS RoboMaker hospital (aws-robomaker-hospital-world, MIT-0) with
  its furniture (OpenRobotics Fuel models, CC BY 4.0), without its people, and Sophie standing
  in the lobby, for the guide dog mission (guide_dog_bringup) and guide_dog_sim_worlds
  world.launch.py (world:=hospital).

  - The robot spawns at the origin facing +x (slam.launch.py): in the lobby, facing the
    lifts. The building is at ({B_X:g}, {B_Y:g}) turned {math.degrees(B_YAW):g} deg, so its own
    point ({B0[0]:g}, {B0[1]:g}) is the origin and its +y is +x. This placement fits
    guide_dog_mission's hardcoded points: Sophie 3.5 m ahead of the robot, and the GUIDE
    destination (8.5, -3.2) in front of the lift landing.
  - From hospital.world: everything but its ground plane and sun (this world has its own)
    and the ceiling (removed so that the GUI can look in), and the people AWS placed. Patients
    lying in beds stay (each is one model with its bed).
  - Collisions: every model's own collision shapes, moved into the one link of
    hospital_collision (and removed from the models). As 180 separate static models,
    gz-sim tested them against each other every step: real-time factor 0.08 without the
    robot; with them in one link it runs at 1.0.
  - The aws_robomaker models come from the AWS repo (ros2 run guide_dog_sim_worlds
    fetch_world_assets); the OpenRobotics ones from Gazebo Fuel at pinned versions.
  - maps/hospital.yaml was built from this world with the simulated LiDAR (scripts/build_world_map),
    without its people.
  Written by tools/make_hospital_world.py; licences and attributions are in the package README.'''
    models = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(AWS_WORLD))), 'models')
    world = building_world(header, 'hospital', 'hospital.world', (B_X, B_Y, B_YAW), incs,
                           model_sdf_finder(models), extra=sophie_sdf())
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
