"""Tracking metrics for one simulated run.

Ground truth comes from sim_eval_node (gt.csv: every person at every LiDAR
cloud, with the number of LiDAR points on them); the tracker's output from
tracks_<node>.csv (one row per published track and cloud, in odom = world).

Per cloud, a person "must" be tracked when they are within `max_range` of
the LiDAR and at least `min_points` LiDAR points fall on them; people who
are hidden, too far or outside a subset are "don't care": a track on them is
neither a hit nor a false positive, and missing them is no miss. Tracks
further than max_range + match_threshold from the LiDAR are ignored.

Hypotheses are the published person tracks (person = 1; state confirmed or
coasting). Matching per cloud follows CLEAR-MOT: last cloud's pairs are kept
while within match_threshold (0.5 m), the rest are paired by the Hungarian
method on distance. IDF1 pairs whole ground-truth and track identities
(Ristani et al. 2016) over the same counted detections.

Each tracker's output is also replayed through the host mission's WATCH
engage rules (watch.py): the camera checks it would cause, and how many of
the people WATCH should engage it does.
"""

import math
import os
from collections import defaultdict

import numpy as np
import yaml
from scipy.optimize import linear_sum_assignment

from .watch import evaluate_watch, visitors

DEFAULTS = dict(
    match_threshold=0.5,  # m
    max_range=6.0,  # m from the LiDAR, the range the mission acts on
    min_points=5,  # LiDAR points on a person for them to count as visible
    warmup=3.0,  # s at the start not scored (tracks need 3 scans to confirm)
    moving_speed=0.3,  # m/s: a person counts as walking above this
    carry=0.25,  # s: a cloud the tracker skipped is scored with its last output up to this old
)


def _read_csv(path):
    with open(path) as f:
        header = f.readline().strip().split(',')
        rows = [line.rstrip('\n').split(',') for line in f if line.strip()]
    return header, rows


def load_gt(out_dir):
    header, rows = _read_csv(os.path.join(out_dir, 'gt.csv'))
    frames = defaultdict(list)
    for r in rows:
        d = dict(zip(header, r))
        frames[round(float(d['t']), 3)].append(
            dict(name=d['name'], x=float(d['x']), y=float(d['y']), vx=float(d['vx']), vy=float(d['vy']),
                 points=int(d['points']), range=float(d['range']), top=float(d.get('top', 'nan'))))
    return frames


def upper_body_visible(g, lidar_height=0.42, margin=0.2):
    """True when the LiDAR sees about as high on the person as it could
    unhidden: their highest point within margin of where the top ring (15 deg)
    meets their front, or above 1.2 m (the person filter's top). False when
    something nearer (a table top, a counter, a person) hides the upper body."""
    top = g.get('top', float('nan'))
    if not math.isfinite(top):
        return False
    reach = lidar_height + max(0.0, g['range'] - 0.25) * math.tan(math.radians(15.0))
    return top >= min(1.2, reach - margin)


def load_frames(out_dir):
    _, rows = _read_csv(os.path.join(out_dir, 'frames.csv'))
    return {round(float(r[0]), 3): (float(r[1]), float(r[2]), float(r[3])) for r in rows}


def load_tracks(path):
    _, rows = _read_csv(path)
    frames = defaultdict(list)
    for r in rows:
        t = round(float(r[0]), 3)
        tid = int(r[1])
        frames[t]  # an empty message still marks the cloud as processed
        if tid < 0:
            continue
        x, y, z, vx, vy, state, person, moving, still = (float(v) for v in r[2:11])
        frames[t].append(dict(id=tid, x=x, y=y, vx=vx, vy=vy, state=int(state), person=person > 0.5,
                              moving=moving > 0.5, still=still > 0.5))
    return frames


def load_candidates(path):
    if not os.path.exists(path):
        return {}
    _, rows = _read_csv(path)
    frames = defaultdict(list)
    for t, x, y in rows:
        t = round(float(t), 3)
        frames[t]
        if x != 'nan':
            frames[t].append((float(x), float(y)))
    return frames


def _range_bin(r, max_range):
    b = int(min(r, max_range - 1e-6) // 2) * 2
    return f'{b}-{b + 2}m'


def _lidar_xy(robot_pose):
    x, y, yaw = robot_pose
    return x + 0.2 * math.cos(yaw), y + 0.2 * math.sin(yaw)


class Clear:
    """CLEAR-MOT and IDF1 accumulators for one subset of ground truth."""

    def __init__(self):
        self.n_gt = 0
        self.frames = 0
        self.tp = 0
        self.fp = 0
        self.fn = 0
        self.idsw = 0
        self.dist = 0.0
        self.last = {}  # gt name -> track id of its last match
        self.tracked = defaultdict(lambda: [0, 0])  # gt name -> [matched, must]
        self.frag = defaultdict(int)
        self.was_tracked = {}
        self.pairs = defaultdict(int)  # (gt, track) -> clouds matched within the threshold
        self.gt_count = defaultdict(int)
        self.hyp_count = defaultdict(int)
        self.vel_err = []
        self.moving_conf = np.zeros((2, 2), int)  # [gt walking][track moving]
        self.role_counts = defaultdict(lambda: [0, 0])  # role -> [matched, must]
        self.range_counts = defaultdict(lambda: [0, 0])  # bin -> [matched, must]

    def summary(self, minutes):
        n = max(1, self.n_gt)
        idtp = 0
        if self.pairs:
            gts = sorted({g for g, _ in self.pairs})
            hyps = sorted({h for _, h in self.pairs})
            w = np.zeros((len(gts), len(hyps)))
            for (g, h), c in self.pairs.items():
                w[gts.index(g), hyps.index(h)] = c
            r, c = linear_sum_assignment(-w)
            idtp = int(w[r, c].sum())
        n_gt_det = sum(self.gt_count.values())
        n_hyp_det = sum(self.hyp_count.values())
        mt = pt = ml = 0
        for name, (m, total) in self.tracked.items():
            if total < 10:
                continue
            ratio = m / total
            mt += ratio >= 0.8
            ml += ratio <= 0.2
            pt += 0.2 < ratio < 0.8
        mc = self.moving_conf
        return dict(
            gt_detections=self.n_gt,
            mota=1.0 - (self.fn + self.fp + self.idsw) / n if self.n_gt else float('nan'),
            motp=self.dist / self.tp if self.tp else float('nan'),
            idf1=2 * idtp / (n_gt_det + n_hyp_det) if n_gt_det + n_hyp_det else float('nan'),
            idp=idtp / n_hyp_det if n_hyp_det else float('nan'),
            idr=idtp / n_gt_det if n_gt_det else float('nan'),
            recall=self.tp / n if self.n_gt else float('nan'),
            precision=self.tp / (self.tp + self.fp) if self.tp + self.fp else float('nan'),
            tp=self.tp, fp=self.fp, fn=self.fn, id_switches=self.idsw,
            fp_per_frame=self.fp / self.frames if self.frames else float('nan'),  # false person tracks per cloud
            idsw_per_min=self.idsw / minutes if minutes > 0 else float('nan'),
            fragmentations=int(sum(self.frag.values())),
            mostly_tracked=int(mt), partly_tracked=int(pt), mostly_lost=int(ml),
            velocity_rmse=float(np.sqrt(np.mean(np.square(self.vel_err)))) if self.vel_err else float('nan'),
            moving_flag=dict(walking_flagged=int(mc[1, 1]), walking_missed=int(mc[1, 0]),
                             standing_flagged=int(mc[0, 1]), standing_ok=int(mc[0, 0])),
            recall_by_role={k: round(m / t, 4) for k, (m, t) in sorted(self.role_counts.items()) if t},
            recall_by_range={k: round(m / t, 4) for k, (m, t) in sorted(self.range_counts.items()) if t},
            # Counts, so that runs can be pooled
            idtp=idtp, id_gt_detections=n_gt_det, id_hyp_detections=n_hyp_det,
            velocity_sq_sum=float(np.sum(np.square(self.vel_err))), velocity_n=len(self.vel_err),
            counts_by_role={k: [m, t] for k, (m, t) in sorted(self.role_counts.items())},
            counts_by_range={k: [m, t] for k, (m, t) in sorted(self.range_counts.items())},
        )


def evaluate_tracker(gt, frames, tracks, roles, params):
    thr = params['match_threshold']
    R = params['max_range']
    subsets = {
        'all': lambda g: True,
        'walking': lambda g: math.hypot(g['vx'], g['vy']) > params['moving_speed'],
        'standing': lambda g: math.hypot(g['vx'], g['vy']) <= params['moving_speed'],
        # Occlusion levels (as KITTI's difficulty): upper body in view, or
        # partly hidden behind something nearer
        'upper_visible': upper_body_visible,
        'partly_hidden': lambda g: not upper_body_visible(g),
    }
    acc = {k: Clear() for k in subsets}
    times = sorted(t for t in gt if t >= params['warmup'])
    track_times = np.array(sorted(tracks))
    spurious_ids = defaultdict(int)  # track id -> clouds it was an FP in 'all'
    matched_ids = set()
    false_moving = 0  # clouds x tracks: moving flag on a track that is no person
    latency = []
    first_seen = {}
    gap_kept = [0, 0]
    last_visible = {}
    last_id_before_gap = {}
    pending = {}
    dropped = 0
    for t in times:
        # This cloud's tracks; a cloud the tracker skipped has none
        hyp_all = tracks.get(t)
        if hyp_all is None and len(track_times):
            i = np.searchsorted(track_times, t, side='right') - 1
            if i >= 0 and t - track_times[i] < params['carry']:
                hyp_all = tracks[track_times[i]]
            else:
                hyp_all = []
                dropped += 1
        hyp_all = hyp_all or []
        lx, ly = _lidar_xy(frames[t])
        people = gt[t]
        hyps = [h for h in hyp_all if h['person'] and h['state'] in (1, 2)]
        hyps = [h for h in hyps if math.hypot(h['x'] - lx, h['y'] - ly) <= R + thr]
        # Moving flag on tracks far from every person
        for h in hyp_all:
            if h['moving'] and all(math.hypot(h['x'] - g['x'], h['y'] - g['y']) > 1.0 for g in people):
                false_moving += 1
        visible = {g['name']: g['points'] >= params['min_points'] and g['range'] <= R for g in people}
        for key, sub in subsets.items():
            a = acc[key]
            must = [g for g in people if visible[g['name']] and sub(g)]
            must_names = {g['name'] for g in must}
            # Pairs: keep last cloud's within the threshold, then Hungarian
            pairs = {}
            used = set()
            for g in people:
                tid = a.last.get(g['name'])
                if tid is None:
                    continue
                for j, h in enumerate(hyps):
                    if h['id'] == tid and j not in used and \
                            math.hypot(h['x'] - g['x'], h['y'] - g['y']) <= thr:
                        pairs[g['name']] = j
                        used.add(j)
            rest_g = [g for g in people if g['name'] not in pairs]
            rest_h = [j for j in range(len(hyps)) if j not in used]
            if rest_g and rest_h:
                d = np.array([[math.hypot(hyps[j]['x'] - g['x'], hyps[j]['y'] - g['y']) for j in rest_h]
                              for g in rest_g])
                cost = np.where(d <= thr, d, 1e6)
                r, c = linear_sum_assignment(cost)
                for i, k in zip(r, c):
                    if cost[i, k] < 1e6:
                        pairs[rest_g[i]['name']] = rest_h[k]
                        used.add(rest_h[k])
            by_name = {g['name']: g for g in people}
            a.n_gt += len(must)
            a.frames += 1
            for g in must:
                a.gt_count[g['name']] += 1
                rb = _range_bin(g['range'], R)
                a.range_counts[rb][1] += 1
                a.role_counts[roles.get(g['name'], '?')][1] += 1
                a.tracked[g['name']][1] += 1
            for name, j in pairs.items():
                h = hyps[j]
                g = by_name[name]
                if name not in must_names:
                    continue  # don't care
                a.tp += 1
                a.dist += math.hypot(h['x'] - g['x'], h['y'] - g['y'])
                a.hyp_count[h['id']] += 1
                a.pairs[(name, h['id'])] += 1
                a.tracked[name][0] += 1
                a.role_counts[roles.get(name, '?')][0] += 1
                a.range_counts[_range_bin(g['range'], R)][0] += 1
                if name in a.last and a.last[name] != h['id']:
                    a.idsw += 1
                a.last[name] = h['id']
                walking = math.hypot(g['vx'], g['vy']) > params['moving_speed']
                a.moving_conf[int(walking), int(h['moving'])] += 1
                if walking:
                    a.vel_err.append(math.hypot(h['vx'] - g['vx'], h['vy'] - g['vy']))
                if key == 'all':
                    matched_ids.add(h['id'])
            matched_must = {n for n, j in pairs.items() if n in must_names}
            a.fn += len(must_names - matched_must)
            for name in must_names:
                now = name in matched_must
                if a.was_tracked.get(name) is False and now and name in a.last:
                    a.frag[name] += 1
                a.was_tracked[name] = now
            for j, h in enumerate(hyps):
                if j in used:
                    continue
                if math.hypot(h['x'] - lx, h['y'] - ly) > R:
                    continue
                a.fp += 1
                a.hyp_count[h['id']] += 1
                if key == 'all':
                    spurious_ids[h['id']] += 1
            if key == 'all':
                # Time to first track after someone comes into view; and,
                # after a short occlusion (0.3-3 s), whether the first match
                # within 1 s of reappearing has the identity from before
                for g in people:
                    n = g['name']
                    if not visible[n]:
                        continue
                    matched = n in matched_must
                    tid = hyps[pairs[n]]['id'] if matched else None
                    if n in last_visible and 0.3 <= t - last_visible[n] <= 3.0 and n in last_id_before_gap:
                        pending[n] = (last_id_before_gap.pop(n), t + 1.0)
                    if n in pending:
                        expected, deadline = pending[n]
                        if matched or t > deadline:
                            gap_kept[1] += 1
                            gap_kept[0] += int(matched and tid == expected)
                            del pending[n]
                    if n not in first_seen or t - last_visible.get(n, -1e9) > 3.0:
                        first_seen[n] = t
                    if matched and first_seen.get(n) is not None:
                        latency.append(t - first_seen[n])
                        first_seen[n] = None
                    last_visible[n] = t
                    if matched:
                        last_id_before_gap[n] = tid
    minutes = len(times) / 10.0 / 60.0
    out = {k: a.summary(minutes) for k, a in acc.items()}
    # In a subset every unmatched track still counts as a false positive, so
    # the measures that use false positives are only given for 'all'
    for k in out:
        if k != 'all':
            for m in ('mota', 'precision', 'fp', 'fp_per_frame', 'idf1', 'idp'):
                out[k][m] = float('nan')
    spurious = sum(1 for i in spurious_ids if i not in matched_ids)
    out['all'].update(
        spurious_person_tracks=int(spurious),
        spurious_person_tracks_per_min=spurious / minutes if minutes else float('nan'),
        false_moving_per_min=false_moving / 10.0 / minutes if minutes else float('nan'),
        time_to_track_s=dict(mean=float(np.mean(latency)) if latency else float('nan'),
                             median=float(np.median(latency)) if latency else float('nan'),
                             events=len(latency)),
        id_kept_through_occlusion=gap_kept[0] / gap_kept[1] if gap_kept[1] else float('nan'),
        occlusion_events=gap_kept[1],
        clouds_scored=len(times), clouds_without_output=dropped,
    )
    return out


def evaluate_candidates(gt, frames, cands, params):
    """Single-cloud detection: the tracker's step-4 candidates vs visible people."""
    thr, R = params['match_threshold'], params['max_range']
    tp = fp = fn = 0
    for t in sorted(gt):
        if t < params['warmup'] or t not in cands:
            continue
        lx, ly = _lidar_xy(frames[t])
        must = [g for g in gt[t] if g['points'] >= params['min_points'] and g['range'] <= R]
        hidden = [g for g in gt[t] if g not in must]
        c = [p for p in cands[t] if math.hypot(p[0] - lx, p[1] - ly) <= R]
        if must and c:
            d = np.array([[math.hypot(p[0] - g['x'], p[1] - g['y']) for p in c] for g in must])
            r, k = linear_sum_assignment(np.where(d <= thr, d, 1e6))
            hit = [(i, j) for i, j in zip(r, k) if d[i, j] <= thr]
        else:
            hit = []
        tp += len(hit)
        fn += len(must) - len(hit)
        used = {j for _, j in hit}
        for j, p in enumerate(c):
            if j in used:
                continue
            if any(math.hypot(p[0] - g['x'], p[1] - g['y']) <= thr for g in hidden):
                continue
            fp += 1
    return dict(tp=tp, fp=fp, fn=fn, recall=tp / (tp + fn) if tp + fn else float('nan'),
                precision=tp / (tp + fp) if tp + fp else float('nan'))


def _clean(o):
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, (np.floating, float)):
        return None if not math.isfinite(float(o)) else round(float(o), 4)
    if isinstance(o, np.integer):
        return int(o)
    return o


def evaluate_run(out_dir, world_dir=None, **overrides):
    params = dict(DEFAULTS, **overrides)
    gt = load_gt(out_dir)
    frames = load_frames(out_dir)
    with open(os.path.join(out_dir, 'run.yaml')) as f:
        run = yaml.safe_load(f)
    scenario = {}
    if world_dir and os.path.exists(os.path.join(world_dir, 'scenario.yaml')):
        with open(os.path.join(world_dir, 'scenario.yaml')) as f:
            scenario = yaml.safe_load(f)
    roles = {p['name']: p['role'] for p in scenario.get('people', [])}
    res = dict(world=run['world'], run_name=os.path.basename(os.path.normpath(out_dir)), params=params,
               trackers={}, candidates={}, watch={})
    truth = visitors(gt, frames, params['warmup'], params['min_points'])
    for key in run['trackers']:
        tracks = load_tracks(os.path.join(out_dir, f'tracks_{key}.csv'))
        name = key[4:] if key.startswith('trk_') else key
        res['trackers'][name] = evaluate_tracker(gt, frames, tracks, roles, params)
        res['watch'][name] = evaluate_watch(gt, frames, tracks, truth, params)
        res['candidates'][name] = evaluate_candidates(
            gt, frames, load_candidates(os.path.join(out_dir, f'candidates_{key}.csv')), params)
    if scenario:
        res['scenario'] = dict(family=scenario['family'], factors=dict(scenario['factors'],
                                                                     **run.get('factors_override', {})),
                               people=scenario['counts']['people'], roles=scenario['counts']['roles'],
                               robot_mode=scenario['robot']['mode'])
    # Visibility of the people over the scored clouds
    vis = [g['points'] >= params['min_points'] and g['range'] <= params['max_range']
           for t in gt if t >= params['warmup'] for g in gt[t]]
    res['visible_fraction'] = float(np.mean(vis)) if vis else float('nan')
    res['run'] = dict(rtf=run.get('rtf'), clouds=run.get('clouds'), wall_time_s=run.get('wall_time_s'))
    res = _clean(res)
    with open(os.path.join(out_dir, 'metrics.yaml'), 'w') as f:
        yaml.safe_dump(res, f, sort_keys=False)
    return res
