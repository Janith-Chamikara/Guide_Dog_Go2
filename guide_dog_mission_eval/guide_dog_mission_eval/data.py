"""Reading a recorded run (mission_recorder's CSV files, meta.yaml) and its map."""
import csv
import os

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage


def read_table(path):
    """A CSV file as {column: numpy array}; text columns stay lists. Missing file: empty columns."""
    if not os.path.exists(path):
        return {}
    with open(path, newline='') as f:
        rows = list(csv.reader(f))
    if not rows:
        return {}
    header, body = rows[0], [r for r in rows[1:] if len(r) == len(rows[0])]
    out = {}
    for k, name in enumerate(header):
        col = [r[k] for r in body]
        try:
            out[name] = np.array([float(v) for v in col])
        except ValueError:
            out[name] = col
    return out


# The mission node's log messages that mark entering each FSM state (guide_dog_mission's
# states/*.cpp). They are events, so unlike the YASMIN viewer topic (published a few times a
# second) they do not miss states that last only a moment.
LOG_STATES = [('Robot is IDLE', 'IDLE'), ('Start Mission received', 'PATROL'), ('Patrol heading', 'PATROL'),
              ('Starting 360-degree scan', 'SCAN'), ('Entering ALIGN state', 'ALIGN'),
              ('Entering GREET state', 'GREET'), ('Starting GUIDE state', 'GUIDE'), ('Entering ARRIVE state', 'ARRIVE')]


def log_transitions(log):
    """[(t, state)] at each change of the FSM's state, from the mission node's log messages."""
    out = []
    if not log or not len(log.get('t', [])):
        return out
    for t, node, msg in zip(log['t'], log['node'], log['msg']):
        if node != 'guide_dog_mission_node':
            continue
        state = next((st for key, st in LOG_STATES if key in msg), None)
        if state and (not out or out[-1][1] != state):
            out.append((float(t), state))
    return out


class Run:
    """One run's recordings: odom, amcl, states, faces, log, clock, cpu (dicts of columns), meta."""

    def __init__(self, run_dir):
        self.dir = run_dir
        for name in ('odom', 'amcl', 'states', 'faces', 'log', 'clock', 'cpu'):
            setattr(self, name, read_table(os.path.join(run_dir, name + '.csv')))
        meta = os.path.join(run_dir, 'meta.yaml')
        self.meta = yaml.safe_load(open(meta)) if os.path.exists(meta) else {}
        fell = os.path.join(run_dir, 'fell')
        self.fell_t = float(open(fell).read().strip()) if os.path.exists(fell) else None

    def segments(self):
        """The FSM's states as [(state, t_start, t_end)], the last one ending at the last odom time.
        From the mission node's log messages, or else from the YASMIN viewer topic."""
        tr = log_transitions(self.log)
        if not tr and self.states and len(self.states['t']):
            tr = list(zip(map(float, self.states['t']), self.states['state']))
        if not tr:
            return []
        t_end = float(self.odom['t'][-1]) if self.odom and len(self.odom['t']) else tr[-1][0]
        times = [t for t, _ in tr] + [max(t_end, tr[-1][0])]
        return [(tr[k][1], times[k], times[k + 1]) for k in range(len(tr))]

    def mission_segments(self):
        """The first mission's segments: from its PATROL to its return to IDLE (inclusive) or the end."""
        segs = self.segments()
        k0 = next((k for k, s in enumerate(segs) if s[0] == 'PATROL'), None)
        if k0 is None:
            return []
        k1 = next((k for k in range(k0, len(segs)) if segs[k][0] == 'IDLE'), len(segs) - 1)
        return segs[k0:k1 + 1]

    def state_at(self, t):
        """The FSM state at each sim time in t (None before the first state)."""
        segs = self.segments()
        starts = np.array([s[1] for s in segs]) if segs else np.array([])
        idx = np.searchsorted(starts, t, side='right') - 1
        return [segs[k][0] if k >= 0 else None for k in np.atleast_1d(idx)]


class OccupancyMap:
    """A Nav2 map (yaml + image): the image, its extent, and the distance to the nearest obstacle."""

    def __init__(self, yaml_path):
        with open(yaml_path) as f:
            info = yaml.safe_load(f)
        img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), info['image'])).convert('L'))
        occ = 1.0 - img.astype(float) / 255.0
        self.res = float(info['resolution'])
        self.origin = np.array(info['origin'][:2], float)
        self.occupied = occ > info['occupied_thresh']
        self.free = occ < info['free_thresh']
        self.image = img
        h, w = img.shape
        self.extent = (self.origin[0], self.origin[0] + w * self.res, self.origin[1], self.origin[1] + h * self.res)
        self.dist = ndimage.distance_transform_edt(~self.occupied) * self.res

    def clearance(self, x, y):
        """Distance (m) from each point to the nearest obstacle cell; nan outside the map."""
        x, y = np.atleast_1d(x), np.atleast_1d(y)
        h, w = self.image.shape
        i = np.floor((x - self.origin[0]) / self.res).astype(int)
        j = h - 1 - np.floor((y - self.origin[1]) / self.res).astype(int)
        ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        out = np.full(x.shape, np.nan)
        out[ok] = self.dist[j[ok], i[ok]]
        return out
