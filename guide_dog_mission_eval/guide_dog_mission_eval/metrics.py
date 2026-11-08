"""A run's metrics: outcome, time in each FSM state, detection, alignment, guiding, the robot's
path, localization, tilt, real-time factor and CPU. Times are sim seconds; the mission starts
when the FSM enters PATROL (bringup's auto_start)."""
import math
import re

import numpy as np

MISSION_STATES = ['PATROL', 'SCAN', 'ALIGN', 'GREET', 'GUIDE', 'ARRIVE']


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _r(v, nd=2):
    return None if v is None or (isinstance(v, float) and math.isnan(v)) else round(float(v), nd)


def path_length(x, y):
    return float(np.hypot(np.diff(x), np.diff(y)).sum()) if len(x) > 1 else 0.0


def compute(run, cfg, occ_map, person):
    """Metrics of one Run (data.Run) as a dict; person is the person's (x, y) or None."""
    odom, segs = run.odom, run.mission_segments()
    m = {'world': run.meta.get('world'), 'run': run.meta.get('run'), 'end_reason': run.meta.get('end_reason')}
    dest = np.array(cfg['mission']['destination'], float)
    t0 = segs[0][1] if segs else None
    states_seen = [s for s, _, _ in segs]
    m['states'] = ' > '.join(states_seen)
    arrived = 'ARRIVE' in states_seen
    if run.fell_t is not None:
        m['outcome'] = 'fell'
    elif arrived:
        m['outcome'] = 'arrived'
    elif t0 is None:
        m['outcome'] = 'not started'
    elif states_seen[-1] == 'IDLE' and len(states_seen) > 1:
        m['outcome'] = f'aborted in {states_seen[-2]}'    # the FSM gave up and went back to IDLE
    else:
        m['outcome'] = f'timed out in {states_seen[-1]}'
    m['success'] = bool(arrived and run.fell_t is None)
    m['fell_at_s'] = _r(run.fell_t - t0 if (run.fell_t is not None and t0 is not None) else run.fell_t, 1)

    # time in each state (the first visit; PATROL also counts loops back to it)
    first = {}
    for s, a, b in segs:
        first.setdefault(s, (a, b))
    for s in MISSION_STATES:
        m[f'{s.lower()}_s'] = _r(sum(b - a for st, a, b in segs if st == s), 1) if s in first else None
    m['total_s'] = _r(first['ARRIVE'][0] - t0, 1) if (arrived and t0 is not None) else None
    m['mission_end_s'] = _r(segs[-1][1] - t0, 1) if (segs and states_seen[-1] == 'IDLE') else None
    m['detect_s'] = _r(first['ALIGN'][0] - t0, 1) if ('ALIGN' in first and t0 is not None) else None

    if odom and len(odom['t']):
        # tilt over the whole run (stand-up included)
        m['max_tilt_deg'] = _r(np.degrees(np.maximum(np.abs(odom['roll']), np.abs(odom['pitch']))).max(), 1)
    cpu = run.cpu
    if cpu and len(cpu.get('wall', [])):
        m['cpu_total_pct'] = _r(np.mean(cpu['total']), 0)
        m['cpu_perception_pct'] = _r(np.mean(cpu['perception']), 0)
        m['cpu_gazebo_pct'] = _r(np.mean(cpu['gazebo']), 0)
    if not odom or not len(odom['t']) or t0 is None:
        return m
    t, x, y, yaw = odom['t'], odom['x'], odom['y'], odom['yaw']
    after = t >= t0
    in_state = np.array(run.state_at(t), dtype=object)

    def at(tq):
        return float(np.interp(tq, t, x)), float(np.interp(tq, t, y)), float(np.interp(tq, t, np.unwrap(yaw)))

    # detection and alignment
    faces = run.faces
    if faces and len(faces['t']):
        fa = faces['t'] >= t0
        m['detections'] = int(fa.sum())
        if fa.any():
            tf = float(faces['t'][fa][0])
            m['first_detection_s'] = _r(tf - t0, 1)
            m['first_detection_conf'] = _r(faces['confidence'][fa][0])
            if person is not None:
                px, py, _ = at(tf)
                m['detection_distance_m'] = _r(math.hypot(person[0] - px, person[1] - py))
    if person is not None and 'ALIGN' in first:
        ax, ay, ayaw = at(first['ALIGN'][1])
        bearing = math.atan2(person[1] - ay, person[0] - ax)
        m['align_heading_error_deg'] = _r(abs(math.degrees(_wrap(bearing - ayaw))), 1)
        m['greet_distance_m'] = _r(math.hypot(person[0] - ax, person[1] - ay))

    # guiding: path, speed, passing the person, final error
    g = in_state == 'GUIDE'
    if g.any():
        gx, gy = x[g], y[g]
        m['guide_path_m'] = _r(path_length(gx, gy))
        straight = math.hypot(dest[0] - gx[0], dest[1] - gy[0])
        m['guide_straight_m'] = _r(straight)
        m['guide_efficiency'] = _r(straight / m['guide_path_m'] if m['guide_path_m'] else None)
        m['guide_mean_speed'] = _r(m['guide_path_m'] / m['guide_s'] if m.get('guide_s') else None)
        if person is not None:
            m['guide_min_person_distance_m'] = _r(np.hypot(gx - person[0], gy - person[1]).min())
    if arrived:
        fx, fy, fyaw = at(first['ARRIVE'][0])
        m['final_error_m'] = _r(math.hypot(dest[0] - fx, dest[1] - fy))
        m['final_yaw_error_deg'] = _r(abs(math.degrees(_wrap(0.0 - fyaw))), 1)
        radius = cfg['mission'].get('arrive_radius_m', 1.0)
        if m['outcome'] == 'arrived' and m['final_error_m'] > radius:
            m['outcome'] = f"arrived {m['final_error_m']:.1f} m off"     # the FSM's ARRIVE, in the wrong place
            m['success'] = False
    m['path_m'] = _r(path_length(x[after], y[after]))
    clr = occ_map.clearance(x[after], y[after])
    m['min_clearance_m'] = _r(np.nanmin(clr)) if np.isfinite(clr).any() else None

    # localization: AMCL's estimate against the ground truth
    am = run.amcl
    if am and len(am['t']):
        sel = (am['t'] >= t0) & (am['t'] <= t[-1])
        if sel.any():
            ex = am['x'][sel] - np.interp(am['t'][sel], t, x)
            ey = am['y'][sel] - np.interp(am['t'][sel], t, y)
            e = np.hypot(ex, ey)
            eyaw = np.abs(np.degrees(_wrap(am['yaw'][sel] - np.interp(am['t'][sel], t, np.unwrap(yaw)))))
            m['amcl_error_mean_m'] = _r(e.mean(), 3)
            m['amcl_error_max_m'] = _r(e.max(), 3)
            m['amcl_yaw_error_max_deg'] = _r(eyaw.max(), 1)

    # real-time factor over the mission
    ck = run.clock
    if ck and len(ck['t']) > 2:
        s = ck['t'] >= t0
        if s.sum() > 2:
            m['rtf'] = _r((ck['t'][s][-1] - ck['t'][s][0]) / (ck['wall'][s][-1] - ck['wall'][s][0]))

    # events from the logs
    lg = run.log
    if lg and len(lg.get('t', [])):
        msgs = list(zip(lg['t'], lg['node'], lg['msg']))
        m['patrol_goals_sent'] = sum(1 for _, n, s in msgs
                                     if n == 'guide_dog_mission_node' and 'Patrol heading' in s)
        m['nav2_recoveries'] = sum(1 for _, n, s in msgs
                                   if n == 'behavior_server' and re.search(r'Running (spin|backup|wait)', s))
        m['nav2_failed_goals'] = sum(1 for _, n, s in msgs
                                     if n == 'bt_navigator' and re.search(r'failed|aborted', s, re.I))
        speech = [(tt, s) for tt, n, s in msgs if n == 'tts_node' and s.startswith('Speaking')]
        m['phrases_spoken'] = len(speech)
        # Nav2 accepting goals: the navigation lifecycle manager's nodes active (before that the
        # FSM's patrol goals are rejected)
        nav_up = next((tt for tt, n, s in msgs
                       if n == 'lifecycle_manager_navigation' and 'nodes are active' in s), None)
        m['nav2_active_after_start_s'] = _r(nav_up - t0, 1) if nav_up is not None else None
        # errors before the run was stopped (stopping the stack logs its own)
        stop = run.meta.get('stop_wall', float('inf'))
        m['errors_logged'] = sum(1 for lv, w in zip(lg['level'], lg['wall']) if lv >= 40 and w < stop)
    return m
