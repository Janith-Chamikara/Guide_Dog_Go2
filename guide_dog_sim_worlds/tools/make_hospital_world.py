"""Writes worlds/hospital.sdf: the AWS RoboMaker hospital (floor 1) with its own
furniture and people, plus Fuel people walking scripted loops.

  python3 tools/make_hospital_world.py worlds/hospital.sdf \\
      ~/.cache/guide_dog_sim_worlds/aws-robomaker-hospital-world/worlds/hospital.world [maps/hospital.yaml]

Everything the AWS world includes is kept as AWS placed it, except its ground plane
and sun (this world has its own) and the ceiling (removed so that the GUI can look in).
Its OpenRobotics models come from Gazebo Fuel at pinned versions; its own aws_robomaker
models from the AWS repo (fetch_world_assets). The building is turned and moved so
that the robot, which slam.launch.py spawns at the origin facing +x, starts in the
lobby in front of the nurses' station, facing the lifts. With a map of this world,
each walking path is checked against it.
"""
import math
import os
import sys

from building import building_world, check_walkers, fuel_uri_of, model_sdf_finder, world_includes

OUT, AWS_WORLD = sys.argv[1], sys.argv[2]
MAP = sys.argv[3] if len(sys.argv) > 3 else None

# The building's pose in the world: its point (0, 10) at the origin, its +y along +x
B_X, B_Y, B_YAW = -10.0, 0.0, -math.pi / 2
SKIP = {'sun', 'ground_plane', 'aws_robomaker_hospital_floor_01_ceiling'}
# The people AWS placed (sitting, standing, in a wheelchair): named person_* so that
# build_world_map leaves them out of the map, as a map made without people would.
# Patients lying in beds stay furniture.
PEOPLE = {'Scrubs', 'MaleVisitorSit', 'FemaleVisitorSit', 'VisitorKidSit', 'PatientFSit', 'ElderMalePatient',
          'ElderLadyPatient', 'PatientWheelChair', 'MaleVisitorOnPhone', 'FemaleVisitor'}

# The OpenRobotics models of hospital.world at their current Fuel versions (2026-11-04),
# all CC BY 4.0
FUEL_VERSIONS = {
    'AdjTable': 4, 'AnesthesiaMachine': 2, 'BMWCart': 2, 'BPCart': 2, 'BedTable': 2, 'BedsideTable': 2,
    'BloodPressureMonitor': 2, 'CGMClassic': 4, 'Chair': 3, 'Drawer': 2, 'ElderLadyPatient': 2,
    'ElderMalePatient': 2, 'FemaleVisitor': 2, 'FemaleVisitorSit': 2, 'IVStand': 2, 'InstrumentCart1': 2,
    'InstrumentCart2': 2, 'KitchenSink': 2, 'MalePatientBed': 2, 'MaleVisitorOnPhone': 2, 'MaleVisitorSit': 2,
    'MetalCabinet': 2, 'MopCart3': 2, 'OfficeChairBlack': 2, 'ParkingTrolleyMax': 3, 'ParkingTrolleyMin': 3,
    'PatientFSit': 2, 'PatientWheelChair': 4, 'PotatoChipChair': 3, 'Scrubs': 2, 'Shower': 2, 'StorageRack': 2,
    'StorageRackCoverOpen': 2, 'StorageRackCovered': 2, 'SurgicalTrolley': 2, 'SurgicalTrolleyMed': 2,
    'Toilet': 2, 'TrolleyBed': 3, 'TrolleyBedPatient': 3, 'VendingMachine': 3, 'VisitorKidSit': 2,
    'WhiteChipChair': 3, 'XRayMachine': 2,
}

MINGFEI = 'https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes'
LUCA = 'https://fuel.gazebosim.org/1.0/luca/models'
DOCTOR = f'{LUCA}/doctorfemalewalk/1/files/meshes/DoctorFemaleWalk.dae'
NURSE = f'{LUCA}/nursefemalewalk/1/files/meshes/NurseFemaleWalk.dae'
CANE = f'{LUCA}/patientwalkingcane/1/files/meshes/PatientWalkingCane.dae'
KID = f'{LUCA}/visitorkidwalk/1/files/meshes/VisitorKidWalk.dae'
MALE = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Male visitor/2/files/meshes/MaleVisitorWalk.dae'

# A walk-up visitor stops 2.4 m from the robot: the D455 sits level about 0.30 m up, so a
# 1.75 m person's head is in its image only from about 2.1 m, and host mode counts a visitor
# as "walked up and stopped" only within 2.5 m (stop_range).
# Walkers, in the world frame (the map's). The robot starts at the origin facing +x, the
# nurses' station is at x -6.5 to -3, and the lift landing is raised 0.175 m from x 7.0
# (an obstacle in the map, like a step: people stay off it, their feet would sink in). Mingfei: walk with root
# motion (<interpolate_x>, origin at the hips, z 1.0) and a stand clip. Luca clips: no
# root motion, z 0. Male visitor: no <interpolate_x> (it stalls gz-sim 8 on this clip),
# so his origin is raised by his hip height, 0.88 m.
WALKERS = [
    ('visitor_walk_up', f'{MINGFEI}/walk.dae',
     {'walk': (f'{MINGFEI}/walk.dae', 1.0, True), 'stand': (f'{MINGFEI}/stand.dae', 1.0, False)},
     [('walk', [(6.2, 0.4), (2.4, 0.0)], 1.0), ('stand', 6.0, math.pi),
      ('walk', [(2.4, 0.0), (3.4, -2.0), (6.2, -1.2), (6.2, 0.4)], 1.0)],
     'comes from the foot of the lift landing, stops 2.4 m in front of the robot facing it '
     'for 6 s, then leaves'),
    ('doctor_crossing', DOCTOR, {'walk': (DOCTOR, 0.0, False)},
     [('walk', [(3.0, -4.6), (3.0, 4.6), (3.0, -4.6)], 1.0)],
     'crosses the lobby 3 m in front of the robot'),
    ('nurse_corridor', NURSE, {'walk': (NURSE, 0.0, False)},
     [('walk', [(-8.0, -4.9), (-29.0, -4.9), (-8.0, -4.9)], 1.0)],
     'walks the south corridor past the wards'),
    ('visitor_corridor', MALE, {'walk': (MALE, 0.88, False)},
     [('walk', [(-11.0, 5.1), (-30.0, 5.1), (-11.0, 5.1)], 1.1)],
     'walks the north corridor'),
    ('patient_cane', CANE, {'walk': (CANE, 0.0, False)},
     [('walk', [(7.95, 4.2), (7.95, 10.0), (7.95, 4.2)], 0.6)],
     'walks slowly with a cane in the corridor north of the lifts'),
    ('child', KID, {'walk': (KID, 0.0, False)},
     [('walk', [(0.6, 3.2), (0.6, 7.2), (0.6, 3.2)], 0.9)],
     'walks between the lobby and the end of the north waiting chairs'),
]


def main():
    incs = world_includes(AWS_WORLD, fuel_uri_of(['aws_robomaker_'], FUEL_VERSIONS), SKIP, PEOPLE)
    print(f'{len(incs)} models from {AWS_WORLD}')
    if MAP:
        check_walkers(MAP, WALKERS)
    header = f'''  hospital: floor 1 of the AWS RoboMaker hospital (aws-robomaker-hospital-world, MIT-0) with
  its furniture and the people AWS placed in it (OpenRobotics Fuel models, CC BY 4.0), plus
  Fuel people walking, for guide_dog_sim_worlds world.launch.py (world:=hospital).

  - The robot spawns at the origin facing +x (slam.launch.py): in the lobby, 3.5 m in front
    of the nurses' station, facing the lifts. The building is at ({B_X:g}, {B_Y:g}) turned
    {math.degrees(B_YAW):g} deg, so its own point (0, 10) is the origin and its +y is +x.
  - From hospital.world: everything but its ground plane and sun (this world has its own)
    and the ceiling (removed so that the GUI can look in). The people AWS placed are named
    person_* (left out of the map).
  - Collisions: every model's own collision shapes, moved into the one link of
    hospital_collision (and removed from the models). As 180 separate static models,
    gz-sim tested them against each other every step: real-time factor 0.08 without the
    robot; with them in one link it runs at 1.0.
  - The aws_robomaker models come from the AWS repo (ros2 run guide_dog_sim_worlds
    fetch_world_assets); the OpenRobotics ones from Gazebo Fuel at pinned versions.
  - Walking people are actors with scripted loops; they have no collisions and do not
    avoid the robot. visitor_walk_up stops 2.4 m in front of the robot for 6 s on each loop.
  - maps/hospital.yaml was built from this world with the simulated LiDAR, without the
    walking people (scripts/build_world_map).
  Written by tools/make_hospital_world.py; licences and attributions are in the package README.'''
    models = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(AWS_WORLD))), 'models')
    world = building_world(header, 'hospital', 'hospital.world', (B_X, B_Y, B_YAW), incs, WALKERS,
                           model_sdf_finder(models))
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
