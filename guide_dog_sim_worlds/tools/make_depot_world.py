"""Writes worlds/depot.sdf: the Gazebo Fuel Depot, invisible box collisions fitted to its
map, and Sophie standing in the hall for the mission.

  python3 tools/make_depot_world.py worlds/depot.sdf maps/depot.yaml

The map must be of this world's static content (scripts/build_world_map). The
collisions only see the map, so rebuilding the map first and then this world
keeps them in step. The Depot is placed so that guide_dog_mission's hardcoded points fit
(building.MISSION_POINTS); they are checked against the map.
"""
import math
import sys

from building import check_mission_points, sophie_sdf
from worldgen import boxes_sdf, clearance, hall_box_collisions, in_box, load_map

OUT = sys.argv[1]
MAP = sys.argv[2]

DEPOT = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot/6'
# The Depot's pose: turned 180 deg, so that its point (-3.3, 0.1), in the open west half of the
# hall, is the origin and its -x (the rest of the open half) is +x
D_X, D_Y, D_YAW = -3.3, 0.1, math.pi


def main():
    occ, free, origin, res = load_map(MAP)
    boxes, (x0, y0, x1, y1) = hall_box_collisions(occ, free, origin, res)
    print(f'hall free space x {x0:.2f}..{x1:.2f}, y {y0:.2f}..{y1:.2f}; {len(boxes)} collision boxes')
    assert not any(in_box(b, 0.0, 0.0, 0.5) for b in boxes), 'spawn point in a collision box'
    print(f'spawn clearance {clearance(occ, origin, res, 0.0, 0.0):.2f} m')
    check_mission_points(MAP)
    cols = boxes_sdf(boxes)
    world = f'''<?xml version="1.0"?>
<!--
  depot: the Gazebo Fuel "Depot" (OpenRobotics, CC BY 4.0) with Sophie standing in its hall,
  for the guide dog mission (guide_dog_bringup) and guide_dog_sim_worlds world.launch.py
  (world:=depot).

  - The robot spawns at the origin facing +x (slam.launch.py), in the open west half of
    the hall, facing west. The Depot is at ({D_X:g}, {D_Y:g}) turned {math.degrees(D_YAW):g} deg. This
    placement fits guide_dog_mission's hardcoded points: Sophie 3.5 m ahead of the robot,
    and the GUIDE destination (8.5, -3.2) further into the open half.
  - The Depot's own collision is only its floor plane. depot_collision adds invisible
    boxes fitted to maps/depot.yaml: the four walls and one box per pillar, rack, shelf
    and crate stack ({len(boxes)} boxes). The cameras and the LiDAR see only the Depot's own
    visuals. Its meshes as collisions slowed the simulation to a real-time factor of 0.07.
  - The roof and the ceiling fans are removed so that the GUI can look in from above.
  - maps/depot.yaml was built from this world with the simulated LiDAR
    (scripts/build_world_map).
  Written by tools/make_depot_world.py; licences and attributions are in the package README.
-->
<sdf version="1.9">
  <world name="default">
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <physics name="default_physics" default="0" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.62 0.72 0.82 1</background>
      <shadows>1</shadows>
    </scene>
    <light name="sun" type="directional">
      <cast_shadows>1</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.85 0.85 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.25 -0.9</direction>
    </light>

    <!-- The Depot: free floor x {x0:.1f} to {x1:.1f}, y {y0:.1f} to {y1:.1f} here -->
    <include>
      <uri>{DEPOT}</uri>
      <name>depot</name>
      <pose>{D_X:g} {D_Y:g} 0 0 0 {D_YAW:.6f}</pose>
      <static>true</static>
      <experimental:params xmlns:experimental="http://sdformat.org/schemas/experimental">
        <visual element_id="Fan1::visual" action="remove"/>
        <visual element_id="Fan2::visual" action="remove"/>
        <visual element_id="main::ROOF_visual" action="remove"/>
        <visual element_id="main::FANS_visual" action="remove"/>
      </experimental:params>
    </include>
    <model name="depot_collision">
      <static>true</static>
      <link name="link">
{cols}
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
