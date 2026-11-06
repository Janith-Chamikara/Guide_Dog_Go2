"""Host mission trials on floor_15 (guide_dog_host, branch feat/host_mode).

One trial: the robot near its station on the real office floor, and people
scripted around the station. Visitors walk up and wait to be greeted;
passers-by walk past; others stand near it, having never walked in view;
background people walk elsewhere. The robot has no path: host_sim_node
drives it from /cmd_vel (Nav2 and the mission's own turning) with the
TrajectoryMover's pose commands. People do not react to the robot.

Scenarios (expected outcome):
  walk_up       a visitor walks up from in front and stops 1.2-2.3 m away (greet them)
  from_side     ... from the side or behind, 1.4-2.3 m away (greet them)
  far_stop      ... stops 3.0-4.6 m away in front (walk to them, greet them)
  busy          walk_up with 3-5 passers-by around the station (greet the visitor)
  two_visitors  one walks up, a second stops further away 4+ s later (greet the first)
  pass_by       2-4 people walk past at 1-3.5 m without stopping (greet no one)
  standing      1-2 people stand 1.6-4 m away all along (greet no one: they never walked)
Half of the visitors are enrolled (the camera can name them).
"""

import math
import os

import numpy as np
import yaml

from . import furniture as F
from . import geometry as G
from . import layouts as L
from . import motion as M
from . import people as P
from . import sdf
from .generate import _fuel_licenses, read_map, write_map

# config/host_mission.yaml (feat/host_mode 670295e): the station (patrol waypoint 1) and the destination
REAL_STATION = (-7.2759, 2.9321, 0.0)
DESTINATION = (-11.7447, 4.3028, 0.0)
SCENARIOS = ['walk_up', 'from_side', 'far_stop', 'busy', 'two_visitors', 'pass_by', 'standing']
EXPECT = dict(walk_up='greet', from_side='greet', far_stop='greet', busy='greet', two_visitors='greet_first',
              pass_by='none', standing='none')
T_GO = 40.0  # s: first visitors and passers-by set off; the stack is up and WATCH running well before
DT = 0.1
START_CLEARANCE = 0.6  # m from the robot's start to any occupied map cell: its 0.82 x 0.70 m footprint turns in 0.54 m
POSE_TOPIC = '/sim_eval/set_pose'


def _ray(grid, free, x, y, a, rmax=5.0, step=0.1):
    """Free length along heading a from (x, y)."""
    d = step
    while d <= rmax:
        if not grid.value_at(free, x + d * math.cos(a), y + d * math.sin(a), False):
            return d - step
        d += step
    return rmax


def _open_heading(grid, free, x, y, reach=4.5):
    """Heading with the most open floor within +-45 deg, and that share (0-1)."""
    rays = {k: _ray(grid, free, x, y, math.radians(k)) for k in range(0, 360, 15)}
    best = None
    for h in range(0, 360, 15):
        share = np.mean([min(rays[(h + k) % 360], reach) / reach for k in range(-45, 46, 15)])
        if best is None or share > best[1]:
            best = (math.radians(h if h <= 180 else h - 360), float(share))
    return best


def stations(planner, rng, count, min_gap=4.0):
    """The real station, then free spots with open floor in front (facing it), min_gap apart."""
    w = planner.walkable(M.ROBOT_CLEARANCE + 0.3)
    free = planner.walkable(M.PERSON_CLEARANCE)
    rows, cols = np.nonzero(w)
    cand = []
    for i in rng.permutation(len(rows))[:2500]:
        x, y = planner.fine.center(rows[i], cols[i])
        yaw, share = _open_heading(planner.fine, free, x, y)
        cand.append((share, x, y, yaw))
    cand.sort(reverse=True)
    out = [REAL_STATION] if planner.is_free(REAL_STATION[0], REAL_STATION[1], M.ROBOT_CLEARANCE) else []
    for share, x, y, yaw in cand:
        if len(out) >= count or share < 0.6:
            break
        if all(math.hypot(x - s[0], y - s[1]) >= min_gap for s in out):
            out.append((round(float(x), 3), round(float(y), 3), round(float(yaw), 4)))
    return out


class Script:
    """A person's timed path: stand, walk, stand ..."""

    def __init__(self, xy, yaw):
        self.t, self.xy, self.yaw, self.still = [0.0], [tuple(xy)], [yaw], [True]

    def stand(self, until, face=None):
        """Hold still until `until`, turning to heading `face` over ~1 s."""
        y0 = self.yaw[-1]
        d = math.remainder(face - y0, 2 * math.pi) if face is not None else 0.0
        t0 = self.t[-1]
        while self.t[-1] + DT <= until + 1e-9:
            t = self.t[-1] + DT
            self.t.append(t)
            self.xy.append(self.xy[-1])
            self.yaw.append(y0 + d * min(1.0, (t - t0) / 1.0))
            self.still.append(True)

    def walk(self, polyline, speed):
        st, sxy = G.resample(polyline, speed, DT, self.t[-1])
        for t, p in zip(st[1:], sxy[1:]):
            q = self.xy[-1]
            h = math.atan2(p[1] - q[1], p[0] - q[0]) if math.hypot(p[0] - q[0], p[1] - q[1]) > 1e-4 else self.yaw[-1]
            self.t.append(float(t))
            self.xy.append((float(p[0]), float(p[1])))
            self.yaw.append(self.yaw[-1] + math.remainder(h - self.yaw[-1], 2 * math.pi))
            self.still.append(False)

    def traj(self, name, role, rng, duration):
        self.stand(duration)
        t, xy, yaw = np.array(self.t), np.array(self.xy, float), np.unwrap(np.array(self.yaw))
        still = np.array(self.still)
        xy[still] += M._sway(rng, t)[still]  # weight shifts while standing
        return M.Traj(name, role, t, xy, yaw)


def _length(path):
    return float(np.hypot(*np.diff(np.array(path), axis=0).T).sum())


def _spot(planner, rng, st, dist, bearing, taken, gap=0.9, tries=300):
    """A free spot dist (m) away from the station within the bearing range (rad, from its
    heading), in straight sight of it and gap away from taken spots."""
    sight = planner.walkable(0.15)
    for _ in range(tries):
        d = rng.uniform(*dist)
        b = rng.uniform(*bearing) * (rng.choice([-1, 1]) if bearing[0] >= 0 else 1)
        x, y = st[0] + d * math.cos(st[2] + b), st[1] + d * math.sin(st[2] + b)
        if not planner.is_free(x, y, M.PERSON_CLEARANCE) or any(math.hypot(x - a, y - c) < gap for a, c in taken):
            continue
        # From 0.4 m out (the robot's own cell) to the spot
        u = (0.4 * math.cos(st[2] + b), 0.4 * math.sin(st[2] + b))
        if G.line_free(planner.fine, sight, (st[0] + u[0], st[1] + u[1]), (x, y)):
            return (x, y), d, b
    return None


def _far(planner, rng, st, rmin=8.0, rmax=16.0, min_path=6.0, to=None):
    """A walkable point rmin-rmax from the station (and a path from `to` at least min_path long)."""
    for _ in range(100):
        p = planner.sample(rng, M.PERSON_CLEARANCE, near=st[:2], rmin=rmin, rmax=rmax)
        if p is None:
            continue
        if to is None:
            return p, None
        path = planner.plan(p, to, M.PERSON_CLEARANCE)
        if path and _length(path) >= min_path:
            return p, path
    return None, None


def visitor(planner, rng, st, t_go, dist, bearing, taken):
    """Walks up from 8-16 m away, stops at a spot and waits facing the robot, then leaves."""
    spot = _spot(planner, rng, st, dist, bearing, taken)
    if spot is None:
        return None
    (qx, qy), d, b = spot
    start, path = _far(planner, rng, st, to=(qx, qy))
    if start is None:
        return None
    speed = rng.uniform(0.9, 1.4)
    sc = Script(start, math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0]))
    sc.stand(t_go)
    sc.walk(path, speed)
    t_arrive = sc.t[-1]
    patience = rng.uniform(35.0, 55.0) if d < 2.5 else rng.uniform(45.0, 65.0)
    sc.stand(t_arrive + patience, face=math.atan2(st[1] - qy, st[0] - qx))
    end, back = _far(planner, rng, st, to=(qx, qy))
    if back is not None:
        sc.walk(back[::-1], speed)
    taken.append((qx, qy))
    info = dict(stop=[round(qx, 3), round(qy, 3)], stop_dist=round(d, 2), stop_bearing_deg=round(math.degrees(b), 1),
                t_arrive=round(t_arrive, 2), t_leave=round(t_arrive + patience, 2), speed=round(speed, 2))
    return sc, info


def passer(planner, rng, st, t0, duration, lateral=(0.9, 3.8)):
    """Walks past the station from one side to the other (5-12 m out, at least 120 deg apart
    as seen from it), lateral (m) from it at the closest, and on to goals further than 9 m
    from it, never stopping in range (a pilot passer-by who stopped 5 m away at the end of
    the pass was, rightly, walked to and greeted)."""
    for _ in range(300):
        a = planner.sample(rng, M.PERSON_CLEARANCE, near=st[:2], rmin=5.0, rmax=12.0)
        b = planner.sample(rng, M.PERSON_CLEARANCE, near=st[:2], rmin=5.0, rmax=12.0)
        if a is None or b is None:
            continue
        ta, tb = math.atan2(a[1] - st[1], a[0] - st[0]), math.atan2(b[1] - st[1], b[0] - st[0])
        if abs(math.remainder(ta - tb, 2 * math.pi)) < math.radians(120):
            continue
        path = planner.plan(a, b, M.PERSON_CLEARANCE)
        if not path or _length(path) > 2.5 * math.hypot(b[0] - a[0], b[1] - a[1]):
            continue
        speed = rng.uniform(0.9, 1.5)
        _, sxy = G.resample(path, speed, DT)
        closest = float(np.hypot(sxy[:, 0] - st[0], sxy[:, 1] - st[1]).min())
        if not lateral[0] <= closest <= lateral[1]:
            continue
        sc = Script(a, math.atan2(path[1][1] - path[0][1], path[1][0] - path[0][0]))
        sc.stand(t0)
        sc.walk(path, speed)
        _wander(sc, planner, rng, st, duration, 9.0, speed, pause=(0.0, 1.0))
        return sc, dict(closest=round(closest, 2), t_start=round(t0, 2), speed=round(speed, 2))
    return None


def stander(planner, rng, st, taken, near=None):
    """Stands 1.6-4 m from the station all along (or next to `near`, chatting)."""
    if near is not None:
        for _ in range(100):
            a = rng.uniform(-math.pi, math.pi)
            x, y = near[0] + 0.8 * math.cos(a), near[1] + 0.8 * math.sin(a)
            if planner.is_free(x, y, M.PERSON_CLEARANCE) and math.hypot(x - st[0], y - st[1]) >= 1.3:
                taken.append((x, y))
                return Script((x, y), math.atan2(near[1] - y, near[0] - x)), dict(spot=[round(x, 3), round(y, 3)])
        return None
    spot = _spot(planner, rng, st, (1.6, 4.0), (-1.2, 1.2), taken)
    if spot is None:
        return None
    (x, y), d, b = spot
    taken.append((x, y))
    face = math.atan2(st[1] - y, st[0] - x) + rng.uniform(-1.0, 1.0)
    return Script((x, y), face), dict(spot=[round(x, 3), round(y, 3)], dist=round(d, 2))


def _wander(sc, planner, rng, st, duration, keep_out, speed, pause=(1.0, 4.0)):
    """Walks on between goals at least keep_out (m) from the station until duration."""
    pos = sc.xy[-1]
    while sc.t[-1] < duration:
        goal = planner.sample(rng, M.PERSON_CLEARANCE, near=st[:2], rmin=keep_out, rmax=25.0)
        path = planner.plan(pos, goal, M.PERSON_CLEARANCE) if goal else None
        if not path or len(path) < 2:
            sc.stand(sc.t[-1] + 1.0)
            continue
        sc.walk(path, speed)
        sc.stand(sc.t[-1] + rng.uniform(*pause))
        pos = sc.xy[-1]


def background(planner, rng, st, duration, keep_out=7.0):
    """Walks between goals at least keep_out (m) from the station, pausing 1-4 s at each."""
    start = planner.sample(rng, M.PERSON_CLEARANCE, near=st[:2], rmin=keep_out, rmax=25.0)
    if start is None:
        return None
    sc = Script(start, rng.uniform(-math.pi, math.pi))
    speed = rng.uniform(0.8, 1.4)
    _wander(sc, planner, rng, st, duration, keep_out, speed)
    return sc, dict(speed=round(speed, 2))


def make_people(planner, rng, st, kind, t_go):
    """Scripts for one scenario: list of (Script, role, info)."""
    out, taken = [], []
    front, side = (-0.7, 0.7), (1.2, math.pi)

    def add(res, role, optional=False, **extra):
        if res is None:
            if optional:
                return
            raise RuntimeError(f'could not place a {role}')
        out.append((res[0], role, dict(res[1], **extra)))

    if kind in ('walk_up', 'busy'):
        add(visitor(planner, rng, st, t_go, (1.2, 2.3), front, taken), 'visitor', order=1)
    elif kind == 'from_side':
        add(visitor(planner, rng, st, t_go, (1.4, 2.3), side, taken), 'visitor', order=1)
    elif kind == 'far_stop':
        add(visitor(planner, rng, st, t_go, (3.0, 4.6), (-0.6, 0.6), taken), 'visitor', order=1)
    elif kind == 'two_visitors':
        add(visitor(planner, rng, st, t_go, (1.3, 2.2), front, taken), 'visitor', order=1)
        first = out[0][2]
        # The second sets off as the first arrives and stops further away, a few s later
        for _ in range(20):
            res = visitor(planner, rng, st, first['t_arrive'] - rng.uniform(0.0, 3.0), (2.6, 4.5), (-0.8, 0.8),
                          taken)
            if res and res[1]['t_arrive'] > first['t_arrive'] + 4.0 and \
                    abs(res[1]['stop_bearing_deg'] - first['stop_bearing_deg']) >= 25.0:
                add(res, 'visitor', order=2)
                break
            if res:
                taken.pop()
        else:
            raise RuntimeError('could not place the second visitor')
    # Passers-by: as many as fit (the first one must)
    if kind == 'busy':
        for k in range(int(rng.integers(3, 6))):
            add(passer(planner, rng, st, t_go + rng.uniform(-8.0, 25.0), 200.0), 'passer', optional=k > 0)
    elif kind == 'pass_by':
        for k in range(int(rng.integers(2, 5))):
            add(passer(planner, rng, st, t_go + rng.uniform(-5.0, 40.0), 200.0), 'passer', optional=k > 0)
    elif kind == 'standing':
        add(stander(planner, rng, st, taken), 'stander')
        if rng.random() < 0.5:
            add(stander(planner, rng, st, taken, near=out[-1][2]['spot']), 'stander')
    return out


def generate_trial(out_root, index, kind, station, seed, data_dir, catalog=None, enrolled_share=0.5):
    """One trial folder: world.sdf, paths.csv, map, scenario.yaml, preview.png."""
    rng = np.random.default_rng(seed)
    name = f'h{index:03d}_{kind}'
    folder = os.path.join(out_root, name)
    os.makedirs(folder, exist_ok=True)
    scene = L.floor15(rng, data_dir)
    st = tuple(station)
    # The station's surroundings are kept clear of unmapped clutter, as at a real station
    scene.objects = [o for o in scene.objects if o.mapped or math.hypot(o.x - st[0], o.y - st[1]) > 1.5]
    n_fuel = F.fuelize(scene.objects, catalog, rng) if catalog else 0
    info, img = read_map(scene.fixed_map)
    write_map(folder, img, info['origin'][:2], info['resolution'],
              (info.get('occupied_thresh', 0.65), info.get('free_thresh', 0.25)))
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    flipped = img[::-1]
    planner = M.Planner(scene, flipped > 250, G.Grid(ox, oy, ox + flipped.shape[1] * res,
                                                    oy + flipped.shape[0] * res, res))
    # The robot starts 0.6-1.5 m from the station, any heading: GO_HOME walks it there.
    # Its footprint clear of every occupied map cell: the planner's 0.1 m grid drops
    # single-cell specks that Nav2's static layer and host_sim_node's walls keep
    # (2026-11-04: 5 starts among specks, Nav2 could not move the robot)
    occ = np.argwhere(1.0 - img.astype(float) / 255.0 > float(info.get('occupied_thresh', 0.65)))
    occ_xy = np.column_stack((ox + (occ[:, 1] + 0.5) * res, oy + (img.shape[0] - occ[:, 0] - 0.5) * res))
    for _ in range(200):
        a, d = rng.uniform(-math.pi, math.pi), rng.uniform(0.6, 1.5)
        sx, sy = st[0] + d * math.cos(a), st[1] + d * math.sin(a)
        if planner.is_free(sx, sy, M.ROBOT_CLEARANCE + 0.1) and \
                np.hypot(occ_xy[:, 0] - sx, occ_xy[:, 1] - sy).min() >= START_CLEARANCE:
            break
    else:
        sx, sy = st[0], st[1]
    start = (float(sx), float(sy), float(rng.uniform(-math.pi, math.pi)))

    people = make_people(planner, rng, st, kind, T_GO)
    n_bg = int(rng.integers(0, 3))
    for _ in range(n_bg):
        res_bg = background(planner, rng, st, 200.0)
        if res_bg:
            people.append((res_bg[0], 'background', res_bg[1]))
    visitors = [p for p in people if p[1] == 'visitor']
    end = max([v[2]['t_leave'] for v in visitors] + [T_GO + 60.0]) + 15.0
    duration = float(min(end, 150.0))

    body = [o.to_sdf() for o in scene.objects] + list(scene.includes) + [sdf.rig_model(pose=start)]
    plist, trajs, used = [], [], []
    counts = {}
    for script, role, extra in people:
        counts[role] = counts.get(role, 0) + 1
        pname = f'{role}_{counts[role]:02d}'
        tr = script.traj(pname, role, rng, duration)
        trajs.append(tr)
        # Fuel people (config/fuel_people.yaml): standers are static standing models,
        # everyone else a walking actor on the path (a waiting visitor holds its stride)
        text, e = P.person_sdf(pname, role, tr.t, tr.xy, tr.yaw, rng, still=role == 'stander')
        body.append(text)
        used.append(e)
        entry = dict(name=pname, role=role, height=float(e['height']), model=e['key'], **extra)
        if role == 'visitor':
            entry['enrolled'] = bool(rng.random() < enrolled_share)
            entry['face_name'] = f'Guest{index:03d}{counts[role]}' if entry['enrolled'] else ''
        plist.append(entry)
    with open(os.path.join(folder, 'paths.csv'), 'w') as f:
        f.write('name,t,x,y,z,roll,pitch,yaw\n')
        for tr in trajs:
            f.write('\n'.join(tr.rows()) + '\n')
    with open(os.path.join(folder, 'world.sdf'), 'w') as f:
        f.write(sdf.world(name, '\n'.join(body), 'paths.csv', pose_topic=POSE_TOPIC))

    scenario = dict(
        world=name, index=index, family='floor15', kind=kind, expect=EXPECT[kind], seed=int(seed),
        duration=duration, t_go=T_GO,
        station=[round(float(v), 4) for v in st], destination=list(DESTINATION),
        robot=dict(mode='driven', start=[round(v, 4) for v in start]),
        people=plist,
        # Plants, coat racks, signs ...: the simulated camera's occasional false person
        person_like=[[round(float(o.x), 3), round(float(o.y), 3)] for o in scene.objects if o.person_like],
        counts=dict(people=len(plist), roles=counts, objects=len(scene.objects),
                    unmapped_objects=sum(1 for o in scene.objects if not o.mapped)),
        map=dict(file='map.yaml', source=os.path.basename(scene.fixed_map)),
        lidar=dict(model='Hesai XT16-like gpu_lidar', samples=1800, rings=16, vertical_fov_deg=30.0,
                   rate_hz=10.0, noise_std_m=0.02, frame=sdf.LIDAR_FRAME,
                   base_to_lidar=list(sdf.LIDAR_XYZ), base_height=sdf.BASE_HEIGHT),
        licenses=list(scene.licenses) + _fuel_licenses(scene) + P.licenses(used),
        style=dict(fuel_models=n_fuel),
        resource_paths=list(scene.attrs.get('resource_paths', [])),
        map_bounds=[float(scene.bounds[0] - 1.0), float(scene.bounds[1] - 1.0),
                    float(scene.bounds[2] + 1.0), float(scene.bounds[3] + 1.0)],
    )
    with open(os.path.join(folder, 'scenario.yaml'), 'w') as f:
        yaml.safe_dump(scenario, f, sort_keys=False)
    preview(folder, scenario, trajs)
    return scenario


def preview(folder, sc, trajs, margin=9.0):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    info, img = read_map(os.path.join(folder, 'map.yaml'))
    res = float(info['resolution'])
    ox, oy = info['origin'][:2]
    st = sc['station']
    fig, ax = plt.subplots(figsize=(6.4, 6.0))
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, alpha=0.6,
              extent=(ox, ox + img.shape[1] * res, oy, oy + img.shape[0] * res))
    colors = dict(visitor='#2a78d6', passer='#eb6834', stander='#1baf7a', background='#9a9993')
    for tr in trajs:
        ax.plot(tr.xy[:, 0], tr.xy[:, 1], '-', color=colors[tr.role], lw=1.4, alpha=0.9)
        ax.plot(*tr.xy[0], 'o', color=colors[tr.role], ms=3)
    for p in sc['people']:
        if p['role'] == 'visitor':
            ax.plot(*p['stop'], 's', color=colors['visitor'], ms=7, mec='white')
            ax.annotate(p['name'][-2:], p['stop'], textcoords='offset points', xytext=(5, 4), fontsize=7)
    ax.annotate('', xy=(st[0] + 0.9 * math.cos(st[2]), st[1] + 0.9 * math.sin(st[2])), xytext=(st[0], st[1]),
                arrowprops=dict(arrowstyle='->', color='black', lw=2))
    ax.plot(st[0], st[1], 'k^', ms=9, label='station')
    ax.plot(*sc['robot']['start'][:2], 'kx', ms=7, label='robot start')
    for role, c in colors.items():
        if any(p['role'] == role for p in sc['people']):
            ax.plot([], [], '-', color=c, label=role)
    ax.set_xlim(st[0] - margin, st[0] + margin)
    ax.set_ylim(st[1] - margin, st[1] + margin)
    ax.set_aspect('equal')
    ax.set_title(f'{sc["world"]}: {sc["kind"]} (expect: {sc["expect"]})', fontsize=9)
    ax.legend(fontsize=7, loc='lower left', frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(folder, 'preview.png'), dpi=110)
    plt.close(fig)
