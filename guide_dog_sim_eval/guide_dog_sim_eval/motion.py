"""Robot and people motion for a generated world.

Planning runs on a 0.1 m grid (Dijkstra over walkable cells, weighted to
keep off obstacles); paths are then shortcut where the straight line stays
walkable. Trajectories are sampled at fixed steps and written as path rows
for the TrajectoryMover, which interpolates them linearly, as the evaluation
does: ground truth and simulation are the same numbers.
"""

import math
from dataclasses import dataclass, field

import numpy as np
from scipy import ndimage

from . import geometry as G
from .sdf import BASE_HEIGHT

PERSON_CLEARANCE = 0.3  # m from obstacles to a person's centre
ROBOT_CLEARANCE = 0.4
PERSON_GAP = 0.5  # minimum distance between people's centres (m): bodies ~0.4 m wide do not touch
ROBOT_GAP = 0.8  # between the robot and a person (except its follower)
MIN_WALK = 5.0  # m: a walking person who cannot walk this far is placed elsewhere


@dataclass
class Traj:
    name: str
    role: str
    t: np.ndarray
    xy: np.ndarray
    yaw: np.ndarray
    z: np.ndarray = None
    roll: np.ndarray = None
    pitch: np.ndarray = None
    group: int = -1
    params: dict = field(default_factory=dict)

    def at(self, ts):
        """Positions at times ts (held before the first and after the last)."""
        return np.stack([np.interp(ts, self.t, self.xy[:, 0]), np.interp(ts, self.t, self.xy[:, 1])], axis=1)

    def rows(self):
        n = len(self.t)
        z = self.z if self.z is not None else np.zeros(n)
        roll = self.roll if self.roll is not None else np.zeros(n)
        pitch = self.pitch if self.pitch is not None else np.zeros(n)
        return [f'{self.name},{self.t[i]:.3f},{self.xy[i, 0]:.4f},{self.xy[i, 1]:.4f},{z[i]:.4f},'
                f'{roll[i]:.5f},{pitch[i]:.5f},{self.yaw[i]:.5f}' for i in range(n)]


class Planner:
    """Walkable space of a scene, for the robot and for people."""

    def __init__(self, scene, map_free=None, map_grid=None):
        xmin, ymin, xmax, ymax = scene.bounds
        self.fine = G.Grid(xmin, ymin, xmax, ymax, 0.1)
        self.blocked = self.fine.zeros()
        for o in scene.objects:
            for fp in o.block_footprints():
                self.fine.fill(self.blocked, fp, 0.05)
        if map_free is not None:
            # Fixed map: only its free cells are walkable
            r, c = np.indices(self.fine.shape)
            x = self.fine.x0 + (c + 0.5) * 0.1
            y = self.fine.y0 + (r + 0.5) * 0.1
            mr = ((y - map_grid.y0) / map_grid.res).astype(int)
            mc = ((x - map_grid.x0) / map_grid.res).astype(int)
            ok = (mr >= 0) & (mr < map_grid.ny) & (mc >= 0) & (mc < map_grid.nx)
            free = np.zeros(self.fine.shape, bool)
            free[ok] = map_free[mr[ok], mc[ok]]
            self.blocked |= ~free
        # Building edge
        self.blocked[0, :] = self.blocked[-1, :] = True
        self.blocked[:, 0] = self.blocked[:, -1] = True
        self._update()
        # The robot's and people's world: the area a person can reach from the
        # scene's seed point (an open building's inside), else the biggest
        seed = scene.attrs.get('seed_xy')
        cell = self.fine.cell(*seed) if seed else None
        self.region = G.largest_component(self.clr >= PERSON_CLEARANCE,
                                          cell if cell and self.fine.inside(*cell) else None)

    def _update(self):
        self.clr = G.clearance(self.fine, self.blocked)
        self._cache = {}

    def add_obstacle(self, x, y, r):
        self.fine.fill(self.blocked, ('circle', x, y, r), 0.0)
        self._update()

    def walkable(self, c):
        if ('fine', c) not in self._cache:
            self._cache[('fine', c)] = (self.clr >= c) & self.region
        return self._cache[('fine', c)]

    def is_free(self, x, y, c):
        return bool(self.fine.value_at(self.walkable(c), x, y, False))

    def _graph(self, c):
        """8-connected graph of the walkable 0.1 m cells (no corner cutting),
        edges weighted by length and by nearness to obstacles."""
        key = ('graph', c)
        if key not in self._cache:
            from scipy.sparse import csr_matrix
            w = np.pad(self.walkable(c), 1)
            ids = -np.ones(w.shape, np.int64)
            ids[w] = np.arange(int(w.sum()))
            cost = np.pad(1.0 + 2.0 * np.clip(0.9 - self.clr, 0.0, None), 1, constant_values=10.0)
            src, dst, wt = [], [], []
            for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
                t = np.roll(w, (-dr, -dc), axis=(0, 1))
                m = w & t
                if dr and dc:  # no corner cutting
                    m &= np.roll(w, -dr, axis=0) & np.roll(w, -dc, axis=1)
                tid = np.roll(ids, (-dr, -dc), axis=(0, 1))
                tcost = np.roll(cost, (-dr, -dc), axis=(0, 1))
                length = math.hypot(dr, dc) * self.fine.res
                src.append(ids[m])
                dst.append(tid[m])
                wt.append(length * 0.5 * (cost[m] + tcost[m]))
            n = int(w.sum())
            g = csr_matrix((np.concatenate(wt), (np.concatenate(src), np.concatenate(dst))), shape=(n, n))
            rows, cols = np.nonzero(w)
            self._cache[key] = (g, ids[1:-1, 1:-1], rows - 1, cols - 1)
        return self._cache[key]

    def _node(self, ids, x, y):
        """Graph node at (x, y), or the nearest walkable cell within 0.3 m."""
        r, c = self.fine.cell(x, y)
        if self.fine.inside(r, c) and ids[r, c] >= 0:
            return int(ids[r, c])
        for d in (1, 2, 3):
            win = ids[max(0, r - d):r + d + 1, max(0, c - d):c + d + 1]
            if (win >= 0).any():
                return int(win[win >= 0][0])
        return None

    def plan(self, a, b, c):
        """Shortest walkable polyline from a to b on the 0.1 m grid (Dijkstra),
        shortcut where the straight line stays walkable. None if unreachable.
        (A coarse 0.2 m grid closed narrow doorways and left a sixth of the
        walking people stuck where they started.)"""
        from scipy.sparse.csgraph import dijkstra
        g, ids, _, _ = self._graph(c)
        na, nb = self._node(ids, *a), self._node(ids, *b)
        if na is None or nb is None:
            return None
        if na == nb:
            return [a, b]
        _, pred = dijkstra(g, directed=False, indices=na, return_predecessors=True)
        if pred[nb] < 0:
            return None
        nodes = [nb]
        while nodes[-1] != na:
            nodes.append(int(pred[nodes[-1]]))
        nodes.reverse()
        rows, cols = self._cache[('graph', c)][2], self._cache[('graph', c)][3]
        pts = [a] + [self.fine.center(rows[k], cols[k]) for k in nodes[1:-1:2]] + [b]
        fw = self.walkable(c)
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            # Furthest point still in straight sight, stepping forward
            j = i + 1
            while j + 1 < len(pts) and G.line_free(self.fine, fw, pts[i], pts[j + 1]):
                j += 1
            out.append(pts[j])
            i = j
        return out

    def sample(self, rng, c, near=None, rmin=0.0, rmax=1e9, tries=200):
        w = self.walkable(c)
        rows, cols = np.nonzero(w)
        if len(rows) == 0:
            return None
        for _ in range(tries):
            i = rng.integers(len(rows))
            x, y = self.fine.center(rows[i], cols[i])
            if near is not None:
                d = math.hypot(x - near[0], y - near[1])
                if d < rmin or d > rmax:
                    continue
            return x, y
        return None

    def area(self, c=PERSON_CLEARANCE):
        return float(self.walkable(c).sum()) * 0.01


# ------------------------------------------------------------------ robot
def _robot_drive(polyline, yaw0, t0, v, w_max, dt):
    """Turn in place to each segment's heading at w_max, then drive at v
    (with ramps). Returns t, xy, yaw from t0."""
    ts, xys, yaws = [t0], [polyline[0]], [yaw0]
    t, yaw = t0, yaw0
    for a, b in zip(polyline[:-1], polyline[1:]):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        d = math.remainder(heading - yaw, 2 * math.pi)
        n = int(abs(d) / (w_max * dt))
        for k in range(1, n + 1):
            t += dt
            ts.append(t)
            xys.append(a)
            yaws.append(yaw + d * k / n)
        yaw = heading
        st, sxy = G.resample([a, b], v, dt, t, accel=0.5)
        ts.extend(st[1:].tolist())
        xys.extend([tuple(p) for p in sxy[1:]])
        yaws.extend([yaw] * (len(st) - 1))
        t = ts[-1]
    return np.array(ts), np.array(xys, dtype=float), np.array(yaws)


def _hold(traj_parts, t_end, dt):
    """Appends a stand-still until t_end to (ts, xys, yaws) lists."""
    ts, xys, yaws = traj_parts
    t = ts[-1]
    while t + dt <= t_end + 1e-9:
        t += dt
        ts.append(t)
        xys.append(xys[-1])
        yaws.append(yaws[-1])


def robot_trajectory(planner, rng, mode, duration, dt=0.02):
    """The LiDAR rig's motion. Modes: static, rotate, patrol, guide."""
    start = None
    for _ in range(50):
        p = planner.sample(rng, ROBOT_CLEARANCE + 0.2)
        if p is not None:
            start = p
            break
    if start is None:
        raise RuntimeError('no free space for the robot')
    yaw0 = rng.uniform(-math.pi, math.pi)
    speed = rng.uniform(0.25, 0.3)  # CHAMP caps 0.3 m/s
    ts, xys, yaws = [0.0], [start], [yaw0]
    if mode == 'static':
        _hold((ts, xys, yaws), duration, dt)
    elif mode == 'rotate':
        t, yaw = 0.0, yaw0
        while t < duration:
            hold = rng.uniform(4.0, 10.0)
            _hold((ts, xys, yaws), min(duration, t + hold), dt)
            t = ts[-1]
            turn = rng.choice([-1, 1]) * rng.uniform(math.pi / 3, math.pi)
            w = rng.uniform(0.35, 0.5)
            n = int(abs(turn) / (w * dt))
            for k in range(1, n + 1):
                ts.append(t + k * dt)
                xys.append(start)
                yaws.append(yaw + turn * k / n)
            yaw += turn
            t = ts[-1]
    else:
        pos, yaw = start, yaw0
        while ts[-1] < duration:
            goal = planner.sample(rng, ROBOT_CLEARANCE, near=pos, rmin=4.0, rmax=15.0)
            path = planner.plan(pos, goal, ROBOT_CLEARANCE) if goal else None
            if path is None:
                _hold((ts, xys, yaws), ts[-1] + 1.0, dt)
                continue
            st, sxy, syaw = _robot_drive(path, yaw, ts[-1], speed, 0.5, dt)
            ts.extend(st[1:].tolist())
            xys.extend([tuple(p) for p in sxy[1:]])
            yaws.extend(syaw[1:].tolist())
            pos, yaw = path[-1], yaws[-1]
            if mode == 'patrol':
                _hold((ts, xys, yaws), ts[-1] + rng.uniform(1.0, 4.0), dt)
    t = np.array(ts)
    keep = (t <= duration + 1e-9) & np.r_[True, np.diff(t) > 1e-6]
    t, xy, yaw = t[keep], np.array(xys, dtype=float)[keep], np.unwrap(np.array(yaws)[keep])
    # Trot sway while walking, and the stance's pitch (measured 0-5.2 deg
    # nose-down on the real Go2)
    moving = np.r_[0.0, np.hypot(*np.diff(xy, axis=0).T) / dt] > 0.05
    moving = ndimage.uniform_filter1d(moving.astype(float), int(0.5 / dt))
    pitch_bias = math.radians(rng.uniform(-1.0, 5.0))
    phase = rng.uniform(0, 2 * math.pi)
    f = rng.uniform(2.0, 2.6)
    roll = moving * math.radians(1.2) * np.sin(2 * math.pi * f / 2 * t + phase)
    pitch = pitch_bias + moving * math.radians(0.8) * np.sin(2 * math.pi * f * t)
    z = BASE_HEIGHT + moving * 0.008 * np.sin(2 * math.pi * f * t)
    return Traj('go2_rig', 'robot', t, xy, yaw, z=z, roll=roll, pitch=pitch,
                params=dict(mode=mode, speed=speed if mode in ('patrol', 'guide') else 0.0,
                            pitch_bias_deg=math.degrees(pitch_bias)))


# ----------------------------------------------------------------- people
def _walk_route(planner, rng, start, duration, speed, pause, c=PERSON_CLEARANCE, near=None,
                stops=False, t0=0.0, dt=0.1):
    """Random goal to goal walking from start until duration."""
    ts, xys = [t0], [start]
    pos = start
    failures = 0
    while ts[-1] < duration:
        goal = None
        for _ in range(10):
            if near is not None and rng.random() < 0.7:
                g = planner.sample(rng, c, near=near, rmin=1.0, rmax=10.0)
            else:
                g = planner.sample(rng, c, near=pos, rmin=3.0, rmax=20.0)
            if g is not None:
                goal = g
                break
        path = planner.plan(pos, goal, c) if goal else None
        if path is None or len(path) < 2:
            failures += 1
            if failures > 20 and ts[-1] - t0 < 30.0:
                break  # stuck from the start: the caller places the person elsewhere
            for _ in range(int(round(1.0 / dt))):  # wait 1 s, then try another goal
                ts.append(ts[-1] + dt)
                xys.append(pos)
            continue
        legs = [path]
        if stops and rng.random() < 0.6:
            # Stop somewhere along the way
            seg = np.hypot(*np.diff(np.array(path), axis=0).T)
            cum = np.concatenate([[0], np.cumsum(seg)])
            s = rng.uniform(0.3, 0.7) * cum[-1]
            k = int(np.searchsorted(cum, s)) - 1
            u = (s - cum[k]) / max(seg[k], 1e-9)
            mid = (path[k][0] + u * (path[k + 1][0] - path[k][0]), path[k][1] + u * (path[k + 1][1] - path[k][1]))
            legs = [path[:k + 1] + [mid], [mid] + path[k + 1:]]
        for li, leg in enumerate(legs):
            st, sxy = G.resample(leg, speed * rng.uniform(0.9, 1.1), dt, ts[-1])
            ts.extend(st[1:].tolist())
            xys.extend([tuple(p) for p in sxy[1:]])
            wait = rng.uniform(*pause) if li == len(legs) - 1 else rng.uniform(2.0, 8.0)
            t_end = ts[-1] + wait
            while ts[-1] + dt <= t_end:
                ts.append(ts[-1] + dt)
                xys.append(xys[-1])
        pos = xys[-1]
    t = np.array(ts)
    xy = np.array(xys, dtype=float)
    keep = t <= duration + dt
    return t[keep], xy[keep]


def _sway(rng, t, amp=0.02):
    """Small weight shifts of someone standing."""
    k = max(1, int(1.5 / max(t[1] - t[0], 1e-3))) if len(t) > 1 else 1
    n = rng.normal(0, 1, (len(t), 2))
    s = ndimage.uniform_filter1d(n, k, axis=0)
    s /= max(1e-9, s.std())
    return amp * s


def _conflicts(traj, others, robot, ts, group=-1, follower=False):
    p = traj.at(ts)
    for o in others:
        if group >= 0 and o.group == group:
            continue
        q = o.at(ts)
        if (np.hypot(*(p - q).T) < PERSON_GAP).any():
            return True
    if robot is not None and not follower:
        q = robot.at(ts)
        if (np.hypot(*(p - q).T) < ROBOT_GAP).any():
            return True
    return False


def make_people(planner, rng, robot, duration, count, seats, dt=0.1):
    """Places count people with mixed roles. Returns a list of Traj."""
    ts_check = np.arange(0.0, duration + 1e-9, 0.2)
    people = []
    robot_xy0 = tuple(robot.xy[0])
    robot_moves = robot.params['mode'] in ('patrol', 'guide')
    near = None if robot_moves else robot_xy0
    # Role mix
    roles = []
    if robot.params['mode'] == 'guide':
        roles.append('follower')
    weights = {'walker': 0.35, 'stop_go': 0.15, 'stander': 0.15, 'group': 0.15, 'crosser': 0.1,
               'seated': 0.1 if seats else 0.0}
    names = list(weights)
    pw = np.array([weights[n] for n in names])
    pw /= pw.sum()
    while len(roles) < count:
        r = names[rng.choice(len(names), p=pw)]
        roles.append(r)
    # Static people first: walkers route around them. A role that cannot be
    # placed falls back to a walker or a stander.
    queue = sorted(roles, key=lambda r: 0 if r in ('stander', 'seated') else 1)
    seats = list(seats)
    rng.shuffle(seats)
    state = dict(group=0)
    attempts = 0
    while len(people) < count and attempts < 4 * count:
        attempts += 1
        # Roles that could not be placed fall back to walking ones, so standers
        # (easy to place) do not crowd out the mix
        role = queue.pop(0) if queue else str(rng.choice(['walker', 'walker', 'stop_go', 'crosser']))
        if role == 'follower':
            people.append(_follower(planner, robot, rng.uniform(1.0, 1.5), dt, duration))
        elif role == 'seated':
            _place_seated(planner, people, seats, robot_xy0)
        elif role == 'stander':
            _place_stander(planner, rng, people, robot, near, duration, dt, ts_check)
        elif role == 'group':
            state['group'] += 1
            size = min(int(rng.integers(2, 4)), count - len(people))
            if size >= 2:
                _place_group(planner, rng, people, robot, near, duration, dt, ts_check, state['group'], size)
        else:
            _place_walker(planner, rng, people, robot, near, duration, dt, ts_check, role)
    for i, p in enumerate(people):
        p.name = f'person_{i + 1:02d}'
        p.params.setdefault('speed', float(np.max(np.hypot(*np.diff(p.xy, axis=0).T) / dt))
                            if len(p.t) > 1 else 0.0)
    return people


def _mobile(people):
    return [p for p in people if p.role not in ('stander', 'seated')]


def _place_seated(planner, people, seats, robot_xy0):
    while seats:
        x, y, yaw = seats.pop()
        if all(math.hypot(x - p.xy[0, 0], y - p.xy[0, 1]) > PERSON_GAP for p in people) and \
                math.hypot(x - robot_xy0[0], y - robot_xy0[1]) > 1.0:
            people.append(Traj('', 'seated', np.array([0.0]), np.array([[x, y]]), np.array([yaw])))
            planner.add_obstacle(x, y, 0.4)
            return True
    return False


def _place_stander(planner, rng, people, robot, near, duration, dt, ts_check):
    for _ in range(20):
        p = planner.sample(rng, PERSON_CLEARANCE, near=near, rmin=1.0, rmax=9.0) \
            if near and rng.random() < 0.7 else planner.sample(rng, PERSON_CLEARANCE)
        if p is None:
            continue
        t = np.arange(0.0, duration + dt, dt)
        xy = np.array(p) + _sway(rng, t)
        yaw = rng.uniform(-math.pi, math.pi) + np.cumsum(rng.normal(0, 0.01, len(t)))
        tr = Traj('', 'stander', t, xy, yaw)
        if not _conflicts(tr, people, robot, ts_check):
            people.append(tr)
            planner.add_obstacle(p[0], p[1], 0.35)
            return True
    return False


def _place_group(planner, rng, people, robot, near, duration, dt, ts_check, group_id, size):
    speed = float(np.clip(rng.normal(1.1, 0.15), 0.7, 1.5))
    for _ in range(6):
        start = planner.sample(rng, 0.45, near=near, rmin=2.0, rmax=12.0) if near else planner.sample(rng, 0.45)
        if start is None:
            continue
        t, xy = _walk_route(planner, rng, start, duration, speed, (0.0, 3.0), c=0.45, near=near, dt=dt)
        if _walked(xy) < MIN_WALK:
            continue
        lead = Traj('', 'group', t, xy, G.headings(xy, rng.uniform(-math.pi, math.pi)),
                    group=group_id, params=dict(speed=speed))
        members = [lead] + [_group_member(planner, lead, k, rng) for k in range(1, size)]
        if all(not _conflicts(m, _mobile(people), robot, ts_check, group_id) for m in members):
            people.extend(members)
            return True
    return False


def _place_walker(planner, rng, people, robot, near, duration, dt, ts_check, role):
    speed = float(np.clip(rng.normal(1.2, 0.2), 0.5, 1.8)) if role != 'stop_go' else \
        float(np.clip(rng.normal(1.0, 0.2), 0.5, 1.5))
    for _ in range(12):
        if role == 'crosser':
            tr = _crosser(planner, rng, robot, duration, speed, dt)
            if tr is None:
                continue
        else:
            start = planner.sample(rng, PERSON_CLEARANCE, near=near, rmin=2.0, rmax=12.0) \
                if near and rng.random() < 0.7 else planner.sample(rng, PERSON_CLEARANCE)
            if start is None:
                continue
            t, xy = _walk_route(planner, rng, start, duration, speed,
                                (4.0, 15.0) if role == 'stop_go' else (0.0, 4.0),
                                near=near, stops=role == 'stop_go', dt=dt)
            tr = Traj('', role, t, xy, G.headings(xy, rng.uniform(-math.pi, math.pi)))
        if _walked(tr.xy) < MIN_WALK:
            continue  # no route out of where it started: try elsewhere
        for delay in (0.0, 2.0, 5.0, 10.0):  # a later start often avoids a clash
            cand = _delayed(tr, delay, dt, duration) if delay else tr
            if not _conflicts(cand, _mobile(people), robot, ts_check):
                people.append(cand)
                return True
    return False


def _delayed(tr, delay, dt, duration):
    """The same walk starting delay s later (standing at the start until then)."""
    pre = np.arange(0.0, delay, dt)
    t = np.concatenate([pre, tr.t + delay])
    keep = t <= duration + dt
    xy = np.concatenate([np.repeat(tr.xy[:1], len(pre), 0), tr.xy])[keep]
    yaw = np.concatenate([np.repeat(tr.yaw[:1], len(pre)), tr.yaw])[keep]
    return Traj(tr.name, tr.role, t[keep], xy, yaw, group=tr.group, params=dict(tr.params))


def _walked(xy):
    return float(np.hypot(*np.diff(xy, axis=0).T).sum()) if len(xy) > 1 else 0.0


def _group_member(planner, lead, k, rng):
    """Walks beside the leader (0.5 m apart) where there is room, else
    behind (0.9 m per place in line)."""
    lateral = (0.55 * k) * (1 if k % 2 else -1) if k < 3 else 0.0
    side_ok = []
    c, s = np.cos(lead.yaw), np.sin(lead.yaw)
    beside = lead.xy + np.stack([-s * lateral, c * lateral], axis=1)
    for x, y in beside:
        side_ok.append(planner.is_free(x, y, PERSON_CLEARANCE))
    w = ndimage.uniform_filter1d(np.array(side_ok, float), 15)  # blend over ~1.5 s
    lag = 0.9 * k / max(0.3, lead.params.get('speed', 1.1))
    behind = lead.at(lead.t - lag)
    xy = (w[:, None] * beside + (1 - w[:, None]) * behind)
    return Traj('', 'group', lead.t.copy(), xy, G.headings(xy, lead.yaw[0]), group=lead.group)


def _crosser(planner, rng, robot, duration, speed, dt):
    """Walks a route through a point 1-3 m from the robot, timed to pass it
    when the robot is there."""
    tc = rng.uniform(10.0, max(12.0, duration - 15.0))
    rx, ry = robot.at(np.array([tc]))[0]
    p = planner.sample(rng, PERSON_CLEARANCE, near=(rx, ry), rmin=1.2, rmax=3.0)
    if p is None:
        return None
    s = planner.sample(rng, PERSON_CLEARANCE, near=p, rmin=4.0, rmax=10.0)
    if s is None:
        return None
    ang = math.atan2(s[1] - p[1], s[0] - p[0])
    g = None
    for _ in range(30):
        q = planner.sample(rng, PERSON_CLEARANCE, near=p, rmin=4.0, rmax=10.0)
        if q and abs(math.remainder(math.atan2(q[1] - p[1], q[0] - p[0]) - ang, 2 * math.pi)) > 2.2:
            g = q
            break
    if g is None:
        return None
    a = planner.plan(s, p, PERSON_CLEARANCE)
    b = planner.plan(p, g, PERSON_CLEARANCE)
    if a is None or b is None:
        return None
    route = a + b[1:]
    t, xy = G.resample(route, speed, dt)
    # Reach p at tc: p is at the end of leg a
    la = float(np.hypot(*np.diff(np.array(a), axis=0).T).sum())
    t0 = tc - la / speed
    t = t + t0
    # Stand at the ends before and after
    pre = np.arange(0.0, max(0.0, t[0]), dt)
    post = np.arange(t[-1] + dt, duration + dt, dt)
    t = np.concatenate([pre, t, post])
    xy = np.concatenate([np.repeat(xy[:1], len(pre), 0), xy, np.repeat(xy[-1:], len(post), 0)])
    keep = (t >= 0) & (t <= duration + dt)
    t, xy = t[keep], xy[keep]
    if len(t) < 2:
        return None
    return Traj('', 'crosser', t, xy, G.headings(xy, ang + math.pi))


def _follower(planner, robot, d, dt, duration):
    """A person walking d metres behind the robot along its route."""
    seg = np.hypot(*np.diff(robot.xy, axis=0).T)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    t = np.arange(0.0, duration + dt, dt)
    s_robot = np.interp(t, robot.t, cum)
    s = s_robot - d
    # Before the robot has gone d, the person stands d behind its start
    yaw0 = robot.yaw[0]
    back = robot.xy[0] - d * np.array([math.cos(yaw0), math.sin(yaw0)])
    for a in np.linspace(0, math.pi, 7)[1:]:
        if planner.is_free(*back, PERSON_CLEARANCE):
            break
        for sgn in (1, -1):  # turn around the robot until there is room
            cand = robot.xy[0] - d * np.array([math.cos(yaw0 + sgn * a), math.sin(yaw0 + sgn * a)])
            if planner.is_free(*cand, PERSON_CLEARANCE):
                back = cand
                break
    xy = np.stack([np.interp(s, cum, robot.xy[:, 0]), np.interp(s, cum, robot.xy[:, 1])], axis=1)
    early = s < 0
    if early.any():
        f = (s[early] + d) / d  # 0 at -d, 1 at 0
        xy[early] = back + f[:, None] * (robot.xy[0] - back)
    return Traj('', 'follower', t, xy, G.headings(xy, yaw0))
