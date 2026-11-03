"""Builds evaluation world folders.

Each world folder holds everything one run needs, with relative paths only
(copy the folder to another machine as is):

  world.sdf      Gazebo world (no physics; TrajectoryMover moves people and rig)
  paths.csv      timed poses of the rig (go2_rig) and every person: ground truth
  walkers.csv    leg models of each person (swinging legs)
  map.pgm/.yaml  the static map the tracker gets on /map (world frame)
  scenario.yaml  family, factors, people and their roles, licences
  preview.png    top view: map, objects, robot and people paths
"""

import math
import os

import numpy as np
import yaml
from PIL import Image

from . import furniture as F
from . import layouts as L
from . import motion as M
from . import sdf
from .geometry import Grid

FACTORS = {
    'robot_mode': ['static', 'patrol', 'rotate', 'guide'],
    'density': ['low', 'medium', 'high'],
    'loc_error': ['none', 'low', 'medium', 'high'],
    'map_change': ['none', 'some', 'many'],
}
DENSITY = {'low': 0.02, 'medium': 0.04, 'high': 0.07}  # people per m2 of walkable floor
LOC_ERROR = {  # map -> odom error (AMCL-like): std x/y (m), std yaw (deg)
    'none': (0.0, 0.0), 'low': (0.05, 1.0), 'medium': (0.15, 2.5), 'high': (0.3, 4.0)}
MAP_CHANGE = {'none': 0.0, 'some': 0.15, 'many': 0.3}  # fraction of movable mapped furniture moved
MOVABLE = {'desk', 'table', 'cabinet', 'plant', 'sofa', 'printer', 'low_table', 'pallet', 'water_cooler',
           'whiteboard', 'counter'}
MAP_RES = 0.05


def default_plan(include_nc=False):
    """Families of the default set: 9 generated x 3, the real floor x 6,
    the Fuel depot x 5 (38 worlds); + Nav2 warehouse x 3 with include_nc."""
    plan = [f for f in L.GENERATED for _ in range(3)] + ['floor15'] * 6 + ['depot'] * 5
    if include_nc:
        plan += ['nav2_warehouse'] * 3
    return plan


def assign_factors(n, rng):
    """Balanced factor levels over n worlds: each level about equally often,
    shuffled independently per factor."""
    out = [dict() for _ in range(n)]
    for name, levels in FACTORS.items():
        col = [levels[i % len(levels)] for i in range(n)]
        rng.shuffle(col)
        for i in range(n):
            out[i][name] = col[i]
    return out


def build_scene(family, rng, data_dir, nav2_maps, maps_dir=None, buildings=None):
    if family.startswith('bld_'):
        return L.building(rng, buildings[family[4:]], maps_dir)
    if family in L.GENERATED:
        return L.GENERATED[family](rng)
    if family == 'floor15':
        return L.floor15(rng, data_dir)
    if family == 'depot':
        return L.depot(rng, nav2_maps, maps_dir)
    if family == 'nav2_warehouse':
        return L.nav2_warehouse(rng, nav2_maps, maps_dir)
    raise ValueError(f'unknown family {family}')


def move_furniture(scene, rng, fraction):
    """Moves some mapped furniture after 'mapping': the map keeps the old pose."""
    cands = [o for o in scene.objects if o.mapped and o.kind in MOVABLE]
    k = int(round(fraction * len(cands)))
    moved = 0
    for o in rng.permutation(np.array(cands, dtype=object))[:k]:
        others = L.Scene(scene.family, scene.bounds, [x for x in scene.objects if x is not o])
        pl = L.Placer(others, res=0.1)
        old = (o.x, o.y, o.yaw)
        for _ in range(20):
            a = rng.uniform(-math.pi, math.pi)
            d = rng.uniform(0.3, 1.2)
            o.x, o.y = old[0] + d * math.cos(a), old[1] + d * math.sin(a)
            o.yaw = old[2] + rng.normal(0, 0.4)
            if pl.fits(o, 0.3):
                o.map_pose = old
                moved += 1
                break
        else:
            o.x, o.y, o.yaw = old
    return moved


def read_map(yaml_path):
    with open(yaml_path) as f:
        info = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), info['image'])).convert('L'))
    return info, img


def rasterize_map(scene):
    """Trinary map of the mapped objects in the map slice: inside the
    building free unless occupied, outside unknown."""
    xmin, ymin, xmax, ymax = scene.bounds
    grid = Grid(xmin - 1.0, ymin - 1.0, xmax + 1.0, ymax + 1.0, MAP_RES)
    occ = grid.zeros()
    for o in scene.objects:
        if o.mapped:
            for fp in o.map_footprints():
                grid.fill(occ, fp)
    inside = grid.zeros()
    r0, c0 = grid.cell(xmin, ymin)
    r1, c1 = grid.cell(xmax, ymax)
    inside[r0:r1 + 1, c0:c1 + 1] = True
    img = np.full(grid.shape, 205, np.uint8)
    img[inside] = 254
    img[occ] = 0
    return grid, img[::-1]  # image row 0 is the top (max y)


def write_map(folder, img, origin, res, thresholds=(0.65, 0.25)):
    Image.fromarray(img).save(os.path.join(folder, 'map.pgm'))
    with open(os.path.join(folder, 'map.yaml'), 'w') as f:
        yaml.safe_dump(dict(image='map.pgm', mode='trinary', resolution=float(res),
                            origin=[float(origin[0]), float(origin[1]), 0.0], negate=0,
                            occupied_thresh=thresholds[0], free_thresh=thresholds[1]), f, sort_keys=False)


def people_count(planner, robot, density, rng):
    area = planner.area()
    if robot.params['mode'] in ('static', 'rotate'):
        area = min(area, 450.0)  # people stay around the robot (see make_people)
    n = int(round(DENSITY[density] * min(area, 600.0) * rng.uniform(0.85, 1.15)))
    return int(np.clip(n, 3, 18))


def generate(out_root, index, family, seed, factors, duration, data_dir, nav2_maps, maps_dir=None,
             buildings=None, catalog=None, map_mode='raster'):
    """One world folder. catalog: Fuel furniture (furniture.load_catalog) to
    stand in for the shapes; map_mode 'lidar': also write mapping_body.sdf
    and viewpoints.csv, for build_map --world-dir to replace the
    rasterized map with one made by the simulated LiDAR."""
    rng = np.random.default_rng(seed)
    name = f'w{index:02d}_{family}'
    folder = os.path.join(out_root, name)
    os.makedirs(folder, exist_ok=True)
    scene = build_scene(family, rng, data_dir, nav2_maps, maps_dir, buildings)
    n_fuel = F.fuelize(scene.objects, catalog, rng) if catalog else 0

    moved = 0
    if scene.fixed_map is None:
        moved = move_furniture(scene, rng, MAP_CHANGE[factors['map_change']])
        grid, img = rasterize_map(scene)
        write_map(folder, img, (grid.x0, grid.y0), MAP_RES)
        map_source = 'rasterized from the mapped objects in the 0.5-1.0 m slice'
        if map_mode == 'lidar':
            map_source = 'pending: build_map --world-dir (rasterized until then)'
    else:
        info, img = read_map(scene.fixed_map)
        write_map(folder, img, info['origin'][:2], info['resolution'],
                  (info.get('occupied_thresh', 0.65), info.get('free_thresh', 0.25)))
        built = os.path.basename(os.path.dirname(scene.fixed_map)) in (family, family[4:])
        map_source = (('explored' if family.startswith('bld_') else 'built') + ' with the simulated LiDAR (build_map)'
                      if built else os.path.basename(scene.fixed_map))
        factors = dict(factors, map_change='none')

    # Planning space
    if scene.free_from_map:
        info, img = read_map(os.path.join(folder, 'map.yaml'))
        res = float(info['resolution'])
        ox, oy = info['origin'][:2]
        flipped = img[::-1]
        map_grid = Grid(ox, oy, ox + flipped.shape[1] * res, oy + flipped.shape[0] * res, res)
        planner = M.Planner(scene, flipped > 250, map_grid)
    else:
        planner = M.Planner(scene)

    if map_mode == 'lidar' and scene.fixed_map is None:
        # The map as the robot would make it: walls and mapped furniture
        # (moved furniture where it stood), scanned from viewpoints 2.5 m apart
        with open(os.path.join(folder, 'mapping_body.sdf'), 'w') as f:
            f.write('\n'.join([o.to_sdf(o.map_pose) for o in scene.objects if o.mapped] + list(scene.includes)))
        # In each 2.5 m cell, the free point nearest its centre (packed rooms
        # such as cafeterias have few free cell centres)
        free = planner.walkable(0.45)
        rows, cols = np.nonzero(free)
        fx = planner.fine.x0 + (cols + 0.5) * planner.fine.res
        fy = planner.fine.y0 + (rows + 0.5) * planner.fine.res
        vps = []
        for y in np.arange(scene.bounds[1] + 1.25, scene.bounds[3], 2.5):
            for x in np.arange(scene.bounds[0] + 1.25, scene.bounds[2], 2.5):
                inside = (np.abs(fx - x) <= 1.25) & (np.abs(fy - y) <= 1.25)
                if inside.any():
                    j = np.argmin(np.where(inside, (fx - x) ** 2 + (fy - y) ** 2, np.inf))
                    vps.append((float(fx[j]), float(fy[j])))
        with open(os.path.join(folder, 'viewpoints.csv'), 'w') as f:
            f.write('x,y\n' + ''.join(f'{x:.3f},{y:.3f}\n' for x, y in vps))

    robot = M.robot_trajectory(planner, rng, factors['robot_mode'], duration)
    n_people = people_count(planner, robot, factors['density'], rng)
    people = M.make_people(planner, rng, robot, duration, n_people, scene.seats)

    # SDF
    body = [o.to_sdf() for o in scene.objects] + list(scene.includes) + [sdf.rig_model()]
    walkers = []
    plist = []
    for p in people:
        prm = F.person_params(rng)
        if p.role == 'seated':
            body.append(sdf.seated_person_model(p.name, (p.xy[0, 0], p.xy[0, 1], p.yaw[0]), prm))
        else:
            text, row = sdf.person_models(p.name, prm, tuple(p.xy[0]))
            body.append(text)
            walkers.append(row)
        plist.append(dict(name=p.name, role=p.role, group=int(p.group), height=round(prm['height'], 3),
                          max_speed=round(float(p.params.get('speed', 0.0)), 2)))
    with open(os.path.join(folder, 'paths.csv'), 'w') as f:
        f.write('name,t,x,y,z,roll,pitch,yaw\n')
        for tr in [robot] + people:
            f.write('\n'.join(tr.rows()) + '\n')
    with open(os.path.join(folder, 'walkers.csv'), 'w') as f:
        f.write('body,leg_left,leg_right,hip_height,hip_half_width\n')
        for w in walkers:
            f.write(f'{w[0]},{w[1]},{w[2]},{w[3]:.4f},{w[4]:.4f}\n')
    with open(os.path.join(folder, 'world.sdf'), 'w') as f:
        f.write(sdf.world(name, '\n'.join(body), 'paths.csv', 'walkers.csv'))

    std_xy, std_yaw = LOC_ERROR[factors['loc_error']]
    roles = {}
    for p in people:
        roles[p.role] = roles.get(p.role, 0) + 1
    scenario = dict(
        world=name, index=index, family=family, seed=int(seed), duration=float(duration),
        factors=dict(factors),
        robot=dict(mode=robot.params['mode'], speed=round(float(robot.params['speed']), 3),
                   pitch_bias_deg=round(float(robot.params['pitch_bias_deg']), 2),
                   start=[round(float(robot.xy[0, 0]), 3), round(float(robot.xy[0, 1]), 3),
                          round(float(robot.yaw[0]), 4)]),
        people=plist,
        counts=dict(people=len(people), roles=roles, objects=len(scene.objects),
                    unmapped_objects=sum(1 for o in scene.objects if not o.mapped),
                    person_like_distractors=sum(1 for o in scene.objects if o.person_like),
                    moved_furniture=moved,
                    walkable_area_m2=round(planner.area(), 1)),
        map=dict(file='map.yaml', source=map_source),
        localization_error=dict(std_xy=std_xy, std_yaw_deg=std_yaw, time_constant_s=8.0, seed=int(seed) + 1),
        lidar=dict(model='Hesai XT16-like gpu_lidar', samples=1800, rings=16, vertical_fov_deg=30.0,
                   rate_hz=10.0, noise_std_m=0.02, frame=sdf.LIDAR_FRAME,
                   base_to_lidar=list(sdf.LIDAR_XYZ), base_height=sdf.BASE_HEIGHT),
        licenses=list(scene.licenses) + _fuel_licenses(scene),
        style=dict(fuel_models=n_fuel, map_mode=map_mode),
        resource_paths=list(scene.attrs.get('resource_paths', [])),
        map_bounds=[float(scene.bounds[0] - 1.0), float(scene.bounds[1] - 1.0),
                    float(scene.bounds[2] + 1.0), float(scene.bounds[3] + 1.0)],
        attrs={k: (v if isinstance(v, (int, float, str)) else str(v)) for k, v in scene.attrs.items()
               if k != 'resource_paths'},
    )
    with open(os.path.join(folder, 'scenario.yaml'), 'w') as f:
        yaml.safe_dump(scenario, f, sort_keys=False)
    preview(folder, scene, robot, people)
    return scenario


def _fuel_licenses(scene):
    used = {}
    for o in scene.objects:
        if o.uri:
            used[o.uri] = o.extra.get('attribution') or f'{o.uri} ({o.extra.get("license")})'
    return [used[k] for k in sorted(used)]


def preview(folder, scene, robot, people):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    info, img = read_map(os.path.join(folder, 'map.yaml'))
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    xmin, ymin, xmax, ymax = scene.bounds
    w = max(4.0, min(14.0, (xmax - xmin) / 3.0))
    h = max(3.0, w * (ymax - ymin) / max(1e-6, xmax - xmin))
    fig, ax = plt.subplots(figsize=(w + 2.5, h))
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, alpha=0.5,
              extent=(ox, ox + img.shape[1] * res, oy, oy + img.shape[0] * res))
    for o in scene.objects:
        if o.kind in ('wall',) and len(o.parts) > 200:
            continue  # floor15's extruded map: the map shows it
        col = '#222222' if o.kind in ('wall', 'pillar') else (
            '#2ca02c' if o.person_like else ('#1f77b4' if o.mapped else '#ff7f0e'))
        for fp in o.footprints():
            if fp[0] == 'box':
                _, cx, cy, yaw, sx, sy = fp
                c, s = math.cos(yaw), math.sin(yaw)
                pts = [(cx + c * u - s * v, cy + s * u + c * v)
                       for u, v in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
                ax.add_patch(Polygon(pts, closed=True, fc=col, ec='none', alpha=0.55))
            else:
                ax.add_patch(Circle(fp[1:3], fp[3], fc=col, ec='none', alpha=0.55))
    ax.plot(robot.xy[:, 0], robot.xy[:, 1], 'k-', lw=2, label=f'robot ({robot.params["mode"]})')
    ax.plot(*robot.xy[0], 'k^', ms=10)
    cmap = plt.get_cmap('tab20')
    for i, p in enumerate(people):
        col = cmap(i % 20)
        if len(p.t) > 1 and np.ptp(p.xy, axis=0).max() > 0.2:
            ax.plot(p.xy[:, 0], p.xy[:, 1], '-', color=col, lw=1, alpha=0.8)
        ax.plot(*p.xy[0], 'o', color=col, ms=6, mec='k')
        ax.annotate(f'{p.name[-2:]} {p.role}', p.xy[0], fontsize=6, xytext=(3, 3), textcoords='offset points')
    ax.set_xlim(xmin - 0.5, xmax + 0.5)
    ax.set_ylim(ymin - 0.5, ymax + 0.5)
    ax.set_aspect('equal')
    ax.set_title(f'{os.path.basename(folder)}: {len(people)} people')
    ax.legend(loc='upper left', bbox_to_anchor=(1.0, 1.0), fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(folder, 'preview.png'), dpi=80)
    plt.close(fig)
