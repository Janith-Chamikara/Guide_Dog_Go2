"""Writes worlds/depot.sdf: the Gazebo Fuel Depot, invisible box collisions fitted to
its map, Fuel people walking scripted loops, and a standing person.

  python3 tools/make_depot_world.py worlds/depot.sdf maps/depot.yaml

The map must be of this world's static content (scripts/build_world_map). The
collisions only see the map, so rebuilding the map first and then this world
keeps them in step. Each walking path is checked against the map.
"""
import math
import sys

from worldgen import (actor_sdf, boxes_sdf, check_path, clearance, hall_box_collisions, in_box,
                      load_map, path_points)

OUT = sys.argv[1]
MAP = sys.argv[2]

DEPOT = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Depot/6'
MINGFEI = 'https://fuel.gazebosim.org/1.0/mingfei/models/actor/1/files/meshes/walk.dae'
FEMALE = 'https://fuel.gazebosim.org/1.0/luca/models/femalevisitorwalk/1/files/meshes/FemaleVisitorWalk.dae'
MALE = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Male visitor/2/files/meshes/MaleVisitorWalk.dae'
CANE = 'https://fuel.gazebosim.org/1.0/luca/models/patientwalkingcane/1/files/meshes/PatientWalkingCane.dae'
STANDING = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing person/3'

# name, mesh, z of the actor origin (the Mingfei walk's origin is at the hips),
# speed m/s, closed loop (else there and back), corners, description.
# Only clips with real root motion get <interpolate_x> (the Mingfei walk: 1.37 m per
# cycle, so the legs follow the distance walked). The Male visitor walk moves its root
# 1.5 cm per cycle: with <interpolate_x> gz-sim 8 stalled (real-time factor ~0 whenever a
# sensor rendered). The Luca walks have none (gz-sim ignores the tag); they play in time.
# Without <interpolate_x> gz-sim also drops the Male visitor clip's root (hip) height,
# 0.86-0.90 m, which sank him to the hips: his actor origin is raised by 0.88 m.
ROOT_MOTION = {MINGFEI}
WALKERS = [
    ('walker_loop', MINGFEI, 1.0, 1.0, True, [(-6.0, -6.0), (-6.0, 6.0), (-1.5, 6.0), (-1.5, -6.0)],
     'loops the open hall behind the robot (passes 1.5 m behind the spawn point)'),
    ('walker_crossing', FEMALE, 0.0, 1.0, False, [(3.0, -4.5), (3.0, 4.5)],
     'crosses 3 m in front of the robot, between it and the standing person'),
    ('walker_aisle', MALE, 0.88, 1.1, False, [(8.5, -0.8), (19.5, -0.8)],
     'walks the aisle between the pallet racks and the shelving'),
    ('walker_cane', CANE, 0.0, 0.6, False, [(6.5, -6.7), (21.0, -6.7)],
     'walks slowly with a cane along the south wall'),
]
STANDER = ('person_standing', 5.0, 1.0)  # faces the spawn point
def main():
    occ, free, origin, res = load_map(MAP)
    boxes, (x0, y0, x1, y1) = hall_box_collisions(occ, free, origin, res)
    print(f'hall free space x {x0:.2f}..{x1:.2f}, y {y0:.2f}..{y1:.2f}; {len(boxes)} collision boxes')
    for name, _, _, _, closed, corners, _ in WALKERS:
        check_path(name, path_points(corners, closed), occ, origin, res, boxes)
    sx, sy = STANDER[1:]
    assert not any(in_box(b, 0.0, 0.0, 0.5) for b in boxes), 'spawn point in a collision box'
    print(f'spawn clearance {clearance(occ, origin, res, 0.0, 0.0):.2f} m, stander {clearance(occ, origin, res, sx, sy):.2f} m')
    cols = boxes_sdf(boxes)
    # The Standing person model faces its -y (room_human_aligned.world turns it by -90 deg to face -x)
    yaw_s = math.atan2(-sy, -sx) + math.pi / 2
    world = f'''<?xml version="1.0"?>
<!--
  depot: the Gazebo Fuel "Depot" (OpenRobotics, CC BY 4.0) with Fuel people walking in it,
  for running the Go2 with guide_dog_sim_worlds world.launch.py (world:=depot).

  - The robot spawns at the origin facing +x (slam.launch.py), in the open west half of
    the hall. The Depot is placed at x = +8 m: the frame of nav2_bringup's depot map.
  - The Depot's own collision is only its floor plane. depot_collision adds invisible
    boxes fitted to maps/depot.yaml: the four walls and one box per pillar, rack, shelf
    and crate stack ({len(boxes)} boxes). The cameras and the LiDAR see only the Depot's own
    visuals. Its meshes as collisions slowed the simulation to a real-time factor of 0.07.
  - The roof and the ceiling fans are removed so that the GUI can look in from above.
  - People are actors with scripted loops. Only the Mingfei walk has <interpolate_x>:
    on the Male visitor walk (almost no root motion) it stalled the simulation.
    They have no collisions: they walk through the robot and do not avoid it.
  - maps/depot.yaml was built from this world with the simulated LiDAR, without people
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
      <pose>8.0 0 0 0 0 0</pose>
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

    <!-- {STANDER[0]}: stands {math.hypot(sx, sy):.1f} m ahead of the spawn point, facing it -->
    <include>
      <uri>{STANDING}</uri>
      <name>{STANDER[0]}</name>
      <pose>{sx} {sy} 0 0 0 {yaw_s:.4f}</pose>
      <static>true</static>
    </include>

{chr(10).join(actor_sdf(*w, root_motion=w[1] in ROOT_MOTION) for w in WALKERS)}
  </world>
</sdf>
'''
    with open(OUT, 'w') as f:
        f.write(world)
    print('wrote', OUT)


if __name__ == '__main__':
    main()
