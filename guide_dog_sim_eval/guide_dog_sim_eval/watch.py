"""Replays the host mission's WATCH engage rules over a run's tracks.

guide_dog_host (branch feat/host_mode, 670295e) waits at a station and
engages a candidate track that is within engage_range, has walked at least
min_travel since it was first seen and walked up and stopped, is coming
towards the robot, or stopped further away (watch_state.cpp qualify(), with
track_watcher.cpp's track history and ignore_list.cpp). The camera then
confirms or rejects it. This replays those rules on the recorded tracks,
cloud by cloud, and on the ground truth with perfect tracking:

- an engagement is a track ID that qualifies: a turn and a camera check.
  It is a person when a person is within match_threshold of the track then,
  a false alarm when nobody is within 1 m. The camera is not simulated: a person is
  taken as confirmed (their track ID then ignored until it ends), anything
  else as rejected (its ID and its spot ignored, as ignore_list.cpp does).
- visitors are the people the same rules engage on the ground truth, each
  person's history starting when the LiDAR first sees them.

Every qualifying track counts, as if WATCH could check several at once; the
mission engages one and stops watching while it serves them. So these are
the camera checks the tracker would cause, not the robot's actual behaviour.
"""

import math

# guide_dog_host config/host_mission.yaml at 670295e
DEFAULTS = dict(engage_range=6.0, min_travel=1.0, stop_range=2.5, stop_speed=0.3, stop_time=1.0,
                approach_range=4.0, approach_speed=0.3, approach_time=0.5, approach_miss=1.0,
                far_stop_range=5.0, far_stop_time=2.0, ignore_radius=0.6, object_gone_time=30.0)
FORGET_S = 5.0  # track_watcher.cpp kForgetSec
NEAR_M = 1.0  # a track this close to a person, but not within match_threshold, is neither


class Watch:
    """Track histories, closing timers and the ignore list of one WATCH."""

    def __init__(self, p):
        self.p = p
        self.hist = {}  # id -> first x, y; travelled; slow since; last seen
        self.closing = {}
        self.ignored_ids = set()
        self.objects = []  # rejected objects: [x, y, empty since]

    def step(self, t, tracks, rx, ry):
        """tracks: dicts with id, x, y, vx, vy, candidate (odom); robot at rx, ry.
        Returns {id: rule} for the tracks that qualify (1 stopped, 2 coming, 3 stopped further away)."""
        p = self.p
        for k in tracks:
            h = self.hist.setdefault(k['id'], dict(fx=k['x'], fy=k['y'], trav=0.0, slow=-1.0))
            h['trav'] = max(h['trav'], math.hypot(k['x'] - h['fx'], k['y'] - h['fy']))
            if math.hypot(k['vx'], k['vy']) < p['stop_speed']:
                h['slow'] = t if h['slow'] < 0 else h['slow']
            else:
                h['slow'] = -1.0
            h['last'] = t
        self.hist = {i: h for i, h in self.hist.items() if t - h['last'] <= FORGET_S}
        alive = {k['id'] for k in tracks}
        self.ignored_ids &= alive
        for o in self.objects:
            if any(math.hypot(k['x'] - o[0], k['y'] - o[1]) <= p['ignore_radius'] for k in tracks):
                o[2] = -1.0
            elif o[2] < 0:
                o[2] = t
        self.objects = [o for o in self.objects if not (o[2] >= 0 and t - o[2] > p['object_gone_time'])]
        self.closing = {i: s for i, s in self.closing.items() if i in alive}
        return {k['id']: r for k in tracks for r in [self._qualify(t, k, rx, ry)] if r}

    def reject(self, k):
        self.ignored_ids.add(k['id'])
        self.objects.append([k['x'], k['y'], -1.0])

    def _ignored(self, k, h):
        r = self.p['ignore_radius']
        return k['id'] in self.ignored_ids or any(
            math.hypot(h['fx'] - o[0], h['fy'] - o[1]) <= r and math.hypot(k['x'] - o[0], k['y'] - o[1]) <= r
            for o in self.objects)

    def _qualify(self, t, k, rx, ry):
        p = self.p
        h = self.hist[k['id']]
        dx, dy = k['x'] - rx, k['y'] - ry
        rng = math.hypot(dx, dy)
        if not k['candidate'] or rng > p['engage_range'] or h['trav'] < p['min_travel'] or self._ignored(k, h):
            self.closing.pop(k['id'], None)
            return 0
        speed = math.hypot(k['vx'], k['vy'])
        closing = -(k['vx'] * dx + k['vy'] * dy) / rng if rng > 1e-3 else 0.0
        sideways = math.sqrt(max(0.0, speed * speed - closing * closing))
        miss = rng * sideways / speed if speed > 1e-3 else rng
        if closing > p['approach_speed'] and miss <= p['approach_miss']:
            self.closing.setdefault(k['id'], t)
        else:
            self.closing.pop(k['id'], None)
        slow_for = 0.0 if h['slow'] < 0 else t - h['slow']
        if rng <= p['stop_range'] and slow_for >= p['stop_time']:
            return 1
        if k['id'] in self.closing and rng <= p['approach_range'] and t - self.closing[k['id']] >= p['approach_time']:
            return 2
        if rng <= p['far_stop_range'] and slow_for >= p['far_stop_time']:
            return 3
        return 0


def visitors(gt, frames, warmup, min_points, p=DEFAULTS):
    """People the rules engage with perfect tracking: {name: (first time, rule)}."""
    w = Watch(p)
    seen = set()
    first = {}
    for t in sorted(gt):
        if t not in frames:
            continue
        seen.update(g['name'] for g in gt[t] if g['points'] >= min_points)
        ks = [dict(id=g['name'], x=g['x'], y=g['y'], vx=g['vx'], vy=g['vy'], candidate=True)
              for g in gt[t] if g['name'] in seen]
        for name, rule in w.step(t, ks, *frames[t][:2]).items():
            if t >= warmup and name not in first:
                first[name] = (t, rule)
                w.ignored_ids.add(name)
    return first


def evaluate_watch(gt, frames, tracks, truth, params, p=DEFAULTS):
    """Engagements on one tracker's output against the visitors in truth."""
    w = Watch(p)
    done = set()
    count = dict(engagements=0, person=0, near=0, false_alarm=0)
    rules = {1: 0, 2: 0, 3: 0}
    by_person = {}
    for t in sorted(tracks):
        if t not in frames:
            continue
        ks = [dict(id=k['id'], x=k['x'], y=k['y'], vx=k['vx'], vy=k['vy'], candidate=k['person'])
              for k in tracks[t]]
        for tid, rule in w.step(t, ks, *frames[t][:2]).items():
            if t < params['warmup'] or tid in done:
                continue
            done.add(tid)
            k = next(k for k in ks if k['id'] == tid)
            d, name = min(((math.hypot(g['x'] - k['x'], g['y'] - k['y']), g['name']) for g in gt.get(t, [])),
                          default=(math.inf, None))
            label = 'person' if d <= params['match_threshold'] else 'near' if d <= NEAR_M else 'false_alarm'
            count['engagements'] += 1
            count[label] += 1
            if label == 'person':
                by_person.setdefault(name, []).append(t)
                w.ignored_ids.add(tid)
            else:
                rules[rule] += label == 'false_alarm'
                w.reject(k)
    engaged = [n for n in truth if n in by_person]
    return dict(count, false_alarm_by_rule=rules, visitors=len(truth), visitors_engaged=len(engaged),
                # By the rule that engages them with perfect tracking: [engaged, visitors]
                visitors_by_rule={r: [sum(n in by_person for n in truth if truth[n][1] == r),
                                      sum(truth[n][1] == r for n in truth)] for r in (1, 2, 3)},
                # The same person engaged again under a new track ID (after an ID switch)
                repeat=sum(len(ts) - 1 for ts in by_person.values()),
                # s from the perfect-tracking engagement to the tracker's (negative: earlier)
                latency_s=[round(min(by_person[n]) - truth[n][0], 2) for n in engaged])
