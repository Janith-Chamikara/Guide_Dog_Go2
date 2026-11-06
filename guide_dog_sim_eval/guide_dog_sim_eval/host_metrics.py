"""Scores host mission trials (run_host_trial) and pools them.

A trial's engagements are WATCH's choices: each WATCH -> ORIENT transition
in host_fsm's log, with the track the log names for it ("WATCH: track N
..."), at the time of ORIENT's "Is someone there?" on /announce. Its
person is whoever is within 0.7 m of that track then (else nobody: an
object or a ghost). The greeting is GREET's /speak ("Hello ... follow me");
the greeted person is that of the engagement that reached GREET.

Results:
  greet / greet_first trials: success (the visitor, the first visitor),
    wrong_person (someone else), wrong_order (the second visitor first),
    missed (no greeting; why: never engaged, or engaged and lost)
  none trials: success (no greeting), false_greet
Each trial also gives the time from the visitor stopping to the greeting,
the name said, the engagements and camera rejections, how close the robot
came to anyone, and wall collisions.
"""

import csv
import math
import os
import re

import numpy as np
import yaml

from . import paths as P

MATCH_M = 0.7
STATES_MOVING = ('ORIENT', 'APPROACH', 'ALIGN', 'IDENTIFY', 'GREET', 'GUIDE')
TRANSITION = re.compile(r"State machine transitioning '(\w+)' : '(\w+)' --> '(\w+)'")
ORIENT_QUOTE = 'Is someone there?'  # ORIENT's line on entering from WATCH (quotes.hpp kOrientQuote)
WATCH_QUOTE = 'I am at my place.'  # start of WATCH's line on arriving at the station (kWatchQuote)


def _events(out):
    with open(os.path.join(out, 'events.csv')) as f:
        return [(float(r['t']), r['kind'], r['text']) for r in csv.DictReader(f)]


def _tracks(out):
    by_t = {}
    with open(os.path.join(out, 'tracks.csv')) as f:
        for r in csv.DictReader(f):
            by_t.setdefault(float(r['t']), {})[int(r['id'])] = (float(r['x']), float(r['y']))
    return sorted(by_t), by_t


def _fsm_log(out):
    """host_fsm's lines in order: ('T', (state, outcome, next)) for yasmin's
    transitions, ('L', text) for the node's own lines (WATCH choices, reasons)."""
    path = os.path.join(out, 'logs', 'host_fsm.log')
    if not os.path.exists(path):
        return []
    lines = []
    with open(path, errors='replace') as f:
        for ln in f:
            m = TRANSITION.search(ln)
            if m:
                lines.append(('T', m.groups()))
                continue
            m = re.search(r'\]: (.*)$', ln.strip())
            if m:
                lines.append(('L', m.group(1)))
    return lines


def _track_at(times, by_t, tid, t, window=1.0):
    i = int(np.searchsorted(times, t))
    for j in sorted(range(max(0, i - 15), min(len(times), i + 15)), key=lambda j: abs(times[j] - t)):
        if abs(times[j] - t) <= window and tid in by_t[times[j]]:
            return by_t[times[j]][tid]
    return None


def _person_at(paths, names, xy, t):
    best = (math.inf, None)
    for n in names:
        x, y = (float(v) for v in paths[n].xy(t))
        best = min(best, (math.hypot(x - xy[0], y - xy[1]), n))
    return best[1] if best[0] <= MATCH_M else None


def score_trial(out, trial):
    with open(os.path.join(trial, 'scenario.yaml')) as f:
        sc = yaml.safe_load(f)
    paths = P.load(os.path.join(trial, 'paths.csv'))
    people = {p['name']: p for p in sc['people']}
    names = list(people)
    ev = _events(out)
    times, by_t = _tracks(out)
    log = _fsm_log(out)

    start = next((t for t, k, _ in ev if k == 'start'), None)
    # WATCH's arrival from /announce or /fsm_viewer, whichever came first
    t_watch = min([t for t, k, s in ev if (k == 'state' and s == 'WATCH') or
                   (k == 'announce' and s.startswith(WATCH_QUOTE))], default=None)
    reasons = [ln for kind, ln in log if kind == 'L' and re.match(
        r'(ORIENT|APPROACH|ALIGN|IDENTIFY): .*(gone|ignoring|not faced|lost|walking away|too far from|timed out|'
        r'aborted|left|not centred)', ln, re.I)]
    # The states from host_fsm's log: /fsm_viewer (4 Hz) misses states shorter
    # than 0.25 s, as WATCH -> ORIENT -> ALIGN when the camera already sees the
    # person. A choice's time is ORIENT's line on entering from WATCH, which
    # /announce gives in sim time (ORIENT says nothing when re-entered from
    # ALIGN or IDENTIFY with a confirmed person).
    orient_t = [t for t, k, text in ev if k == 'announce' and text == ORIENT_QUOTE]
    engagements, cur, pick, greeted_k = [], None, '', None
    for kind, item in log:
        if kind == 'L':
            if item.startswith('WATCH: track '):
                pick = item
            continue
        src, outcome, dst = item
        if src == 'WATCH' and dst == 'ORIENT':
            m = re.match(r'WATCH: track (\d+) (.*?): ([\d.]+) m', pick)
            k = len(engagements)
            cur = dict(t=round(orient_t[k], 2) if k < len(orient_t) else None, track=int(m.group(1)) if m else None,
                       rule=m.group(2) if m else '', states=[], ended=None)
            engagements.append(cur)
            pick = ''
        elif cur is not None:
            if dst in ('WATCH', 'RETURN') and cur['ended'] is None:
                cur['ended'] = f'{src} {outcome}'
            if dst == 'WATCH':
                cur = None
                continue
            cur['states'].append(dst)
            if dst == 'GREET' and greeted_k is None:
                greeted_k = len(engagements) - 1
    for e in engagements:
        xy = _track_at(times, by_t, e['track'], e['t']) if e['track'] is not None and e['t'] is not None else None
        e['person'] = _person_at(paths, names, xy, e['t']) if xy else None
        e['role'] = people[e['person']]['role'] if e['person'] else 'nobody'
    timing_ok = len(orient_t) == len(engagements)

    greet = next(((t, text) for t, k, text in ev if k == 'speak' and text.startswith('Hello') and
                  'follow me' in text), None)
    greeted = engagements[greeted_k] if greet and greeted_k is not None else None
    visitors = sorted([p for p in sc['people'] if p['role'] == 'visitor'], key=lambda p: p.get('order', 1))
    first = visitors[0] if visitors else None

    # Robot: distance walked, nearest anyone came, wall collisions
    rob = np.genfromtxt(os.path.join(out, 'robot.csv'), delimiter=',', names=True)
    rob = rob[rob['t'] >= (start or 0.0)] if rob.size > 1 else rob
    walked = float(np.hypot(np.diff(rob['x']), np.diff(rob['y'])).sum()) if rob.size > 1 else 0.0
    nearest = math.inf
    for n in names:
        qx, qy = paths[n].xy(rob['t'])
        d = np.hypot(qx - rob['x'], qy - rob['y'])
        nearest = min(nearest, float(d.min()))
    with open(os.path.join(out, 'run.yaml')) as f:
        run = yaml.safe_load(f)
    # The greeted person then: how far, how fast, coming or going
    greeted_at = None
    if greet and greeted and greeted['person']:
        q = paths[greeted['person']]
        i = min(int(np.searchsorted(rob['t'], greet[0])), rob.size - 1)
        rx, ry = float(rob['x'][i]), float(rob['y'][i])
        x0, y0 = (float(v) for v in q.xy(greet[0] - 0.5))
        x1, y1 = (float(v) for v in q.xy(greet[0]))
        d0, d1 = math.hypot(x0 - rx, y0 - ry), math.hypot(x1 - rx, y1 - ry)
        speed, radial = math.hypot(x1 - x0, y1 - y0) / 0.5, (d1 - d0) / 0.5
        greeted_at = dict(distance_m=round(d1, 2), speed=round(speed, 2),
                          moving='still' if speed < 0.2 else 'away' if radial > 0.2 else
                          'towards' if radial < -0.2 else 'across')

    expect = sc['expect']
    detail = {}
    if expect in ('greet', 'greet_first'):
        if greet and greeted and greeted['person'] == first['name']:
            result = 'success'
        elif greet and greeted and greeted['person'] in [v['name'] for v in visitors]:
            result = 'wrong_order'
        elif greet:
            result = 'wrong_person'
        else:
            result = 'missed'
            mine = [e for e in engagements if e['person'] == first['name']]
            detail['why'] = ('never engaged' if not mine else
                             'engaged, then ' + '/'.join(e['ended'] or 'trial ended' for e in mine))
        if first:
            detail['visitor_arrived'] = first['t_arrive']
            if greet:
                detail['time_to_greet_s'] = round(greet[0] - first['t_arrive'], 2)
            mine = [e for e in engagements if e['person'] == first['name']]
            if mine:
                detail['time_to_engage_s'] = round(mine[0]['t'] - first['t_arrive'], 2)
                detail['engage_rule'] = mine[0]['rule']
    else:
        result = 'success' if not greet else 'false_greet'
    name_said = None
    if greet:
        said = re.match(r'Hello (\w+)!', greet[1])
        name_said = said.group(1) if said else ''
        g = people.get(greeted['person']) if greeted and greeted['person'] else None
        want = (g or {}).get('face_name', '')
        detail['name'] = ('right name' if want and name_said == want else
                          'no name, not enrolled' if not want and not name_said else
                          'no name, enrolled' if want and not name_said else 'wrong name')
    if start is None or t_watch is None:
        result = 'setup_failure'
        detail['why'] = 'never reached WATCH' if start else 'never started'
    elif first and t_watch > first['t_arrive'] - 5.0:
        result = 'late_start'
    summary = (f'{result}' + (f', greeted {greeted["person"] or "nobody"} after '
                              f'{detail.get("time_to_greet_s", "?")} s' if greet and greeted else '') +
               f', {len(engagements)} engagements ({sum(e["person"] is None for e in engagements)} on nobody)')
    o = dict(world=sc['world'], kind=sc['kind'], expect=expect, result=result, summary=summary,
             station=sc['station'], t_start=start, t_watch=t_watch,
             greeting=dict(t=round(greet[0], 2), text=greet[1], person=greeted['person'] if greeted else None,
                           role=greeted['role'] if greeted else None, then=greeted_at) if greet else None,
             engagements=engagements, reasons=reasons[:20], detail=detail,
             robot=dict(walked_m=round(walked, 2), nearest_person_m=round(nearest, 2),
                        collisions=run.get('collisions', 0)),
             rtf=run.get('rtf'), timing_ok=timing_ok)
    with open(os.path.join(out, 'outcome.yaml'), 'w') as f:
        yaml.safe_dump(o, f, sort_keys=False)
    return o


def wilson(k, n, z=1.96):
    """95 % interval of a proportion k / n."""
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


GREET_KINDS = ('walk_up', 'from_side', 'far_stop', 'busy', 'two_visitors')
VALID = ('success', 'wrong_person', 'wrong_order', 'missed', 'false_greet')


def report(results, out=None, trials=None):
    """Re-scores every finished trial under results and writes the tables."""
    import glob
    from collections import Counter
    outcomes = []
    for st_path in sorted(glob.glob(os.path.join(results, 'h*', 'status.yaml'))):
        run = os.path.dirname(st_path)
        with open(st_path) as f:
            st = yaml.safe_load(f) or {}
        if not st.get('ok'):
            outcomes.append(dict(world=os.path.basename(run), kind=os.path.basename(run).split('_', 1)[1],
                                 result='run_failed', detail=dict(why=st.get('error', '?'))))
            continue
        trial = os.path.join(trials, os.path.basename(run)) if trials else st['trial_dir']
        outcomes.append(score_trial(run, trial))
    out = out or os.path.join(results, '_summary')
    os.makedirs(out, exist_ok=True)
    kinds = [k for k in GREET_KINDS + ('pass_by', 'standing') if any(o['kind'] == k for o in outcomes)]
    rows = []
    for k in kinds + ['all visitor trials', 'all no-visitor trials']:
        sel = [o for o in outcomes if (o['kind'] == k or (k == 'all visitor trials' and o['kind'] in GREET_KINDS) or
                                       (k == 'all no-visitor trials' and o['kind'] not in GREET_KINDS))]
        valid = [o for o in sel if o['result'] in VALID]
        ok = sum(o['result'] == 'success' for o in valid)
        lo, hi = wilson(ok, len(valid))
        res = Counter(o['result'] for o in sel if o['result'] != 'success')
        ttg = [o['detail']['time_to_greet_s'] for o in valid if o['result'] == 'success' and
               'time_to_greet_s' in o.get('detail', {})]
        eng = [len(o.get('engagements', [])) for o in valid]
        nobody = [sum(e['person'] is None for e in o.get('engagements', [])) for o in valid]
        names = Counter(o['detail'].get('name') for o in valid if o['result'] == 'success' and 'name' in o['detail'])
        rows.append(dict(kind=k, trials=len(sel), scored=len(valid), success=ok,
                         rate=ok / len(valid) if valid else math.nan, ci_low=lo, ci_high=hi,
                         other=', '.join(f'{r} {n}' for r, n in sorted(res.items())),
                         time_to_greet_median_s=float(np.median(ttg)) if ttg else math.nan,
                         engagements_per_trial=float(np.mean(eng)) if eng else math.nan,
                         on_nobody_per_trial=float(np.mean(nobody)) if nobody else math.nan,
                         names=', '.join(f'{n} {c}' for n, c in sorted(names.items()))))
    with open(os.path.join(out, 'by_kind.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else ['kind'])
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(out, 'trials.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['world', 'kind', 'result', 'greeted', 'greeted_role', 'time_to_greet_s', 'time_to_engage_s',
                    'engage_rule', 'name', 'why', 'engagements', 'on_nobody', 'greeted_distance_m', 'greeted_moving',
                    'walked_m', 'nearest_person_m', 'collisions', 'rtf'])
        for o in outcomes:
            d = o.get('detail', {})
            g = o.get('greeting') or {}
            e = o.get('engagements', [])
            r = o.get('robot', {})
            w.writerow([o['world'], o['kind'], o['result'], g.get('person'), g.get('role'), d.get('time_to_greet_s'),
                        d.get('time_to_engage_s'), d.get('engage_rule'), d.get('name'), d.get('why'), len(e),
                        sum(x['person'] is None for x in e), (g.get('then') or {}).get('distance_m'),
                        (g.get('then') or {}).get('moving'), r.get('walked_m'), r.get('nearest_person_m'),
                        r.get('collisions'), o.get('rtf')])

    def pct(v):
        return '-' if v != v else f'{100 * v:.0f}'
    md = [f'# Host mission on floor_15\n\n{len(outcomes)} trials. Success: the visitor greeted (visitor trials), '
          'nobody greeted (no-visitor trials). Interval: 95 % Wilson. Run failures and late starts are not scored.\n',
          '| Scenario | Trials | Scored | Success | % | 95 % interval | Other results | Time to greet (s, median) | '
          'Engagements / trial | On nobody / trial | Names (successes) |',
          '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        ttg = r['time_to_greet_median_s']
        ttg = '-' if ttg != ttg else f'{ttg:.1f}'
        md.append(f'| {r["kind"]} | {r["trials"]} | {r["scored"]} | {r["success"]} | {pct(r["rate"])} | '
                  f'{pct(r["ci_low"])}-{pct(r["ci_high"])} | {r["other"] or "-"} | {ttg} | '
                  f'{r["engagements_per_trial"]:.1f} | {r["on_nobody_per_trial"]:.2f} | {r["names"] or "-"} |')
    wrong = [o for o in outcomes if o['result'] in ('wrong_person', 'wrong_order', 'false_greet')]
    if wrong:
        md += ['', '## Greetings to someone else', '',
               '| Trial | Result | Greeted | Engaged by | Then: distance (m) | Speed (m/s) | Moving |',
               '|---|---|---|---|---|---|---|']
        for o in wrong:
            g = o['greeting']
            then = g.get('then') or {}
            rule = next((e['rule'] for e in o['engagements'] if e['person'] == g['person']), '-')
            md.append(f'| {o["world"]} | {o["result"]} | {g["role"] or "nobody"} | {rule} | '
                      f'{then.get("distance_m", "-")} | {then.get("speed", "-")} | {then.get("moving", "-")} |')
    with open(os.path.join(out, 'host_results.md'), 'w') as f:
        f.write('\n'.join(md) + '\n')
    return out
