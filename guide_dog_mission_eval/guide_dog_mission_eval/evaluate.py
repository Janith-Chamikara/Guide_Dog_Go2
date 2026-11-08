"""Evaluating one run folder (metrics.yaml, path.png, timeline.png) and a whole evaluation
folder (report/: runs.csv, summary.md, paths.png, phase_times.png)."""
import csv
import glob
import os

import numpy as np
import yaml

from .config import person_of, world_files
from .data import OccupancyMap, Run
from .metrics import compute
from .plots import path_figure, paths_grid, phase_bars, timeline_figure


def evaluate_run(run_dir, cfg, plots=True):
    run = Run(run_dir)
    world = run.meta['world']
    occ_map = OccupancyMap(run.meta.get('map') or world_files(world)[1])
    person = person_of(cfg, world)
    m = compute(run, cfg, occ_map, person)
    with open(os.path.join(run_dir, 'metrics.yaml'), 'w') as f:
        yaml.safe_dump(m, f, sort_keys=False)
    if plots:
        path_figure(os.path.join(run_dir, 'path.png'), run, occ_map, cfg, person, m)
        timeline_figure(os.path.join(run_dir, 'timeline.png'), run, cfg, person, m)
    return m


# The columns of runs.csv and of the per-world summary
RUN_COLUMNS = ['world', 'run', 'outcome', 'end_reason', 'detect_s', 'align_s', 'greet_s', 'guide_s', 'total_s',
               'detection_distance_m', 'align_heading_error_deg', 'greet_distance_m', 'guide_path_m',
               'guide_efficiency', 'guide_mean_speed', 'guide_min_person_distance_m', 'final_error_m',
               'min_clearance_m', 'amcl_error_mean_m', 'amcl_error_max_m', 'max_tilt_deg', 'rtf',
               'cpu_total_pct', 'cpu_perception_pct', 'cpu_gazebo_pct', 'nav2_active_after_start_s',
               'patrol_goals_sent', 'nav2_recoveries',
               'nav2_failed_goals', 'errors_logged', 'states']
SUMMARY = [('detect_s', 'Detected (s)'), ('align_s', 'Align (s)'), ('greet_s', 'Greet (s)'),
           ('guide_s', 'Guide (s)'), ('total_s', 'Total (s)'), ('final_error_m', 'End error (m)'),
           ('guide_min_person_distance_m', 'Passed Sophie at (m)'), ('min_clearance_m', 'Min clearance (m)'),
           ('amcl_error_max_m', 'AMCL max error (m)'), ('max_tilt_deg', 'Max tilt (°)'), ('rtf', 'Real-time factor'),
           ('cpu_perception_pct', 'Perception CPU (%)')]


def _median(vals):
    vals = [v for v in vals if v is not None]
    return float(np.median(vals)) if vals else None


def _fmt(v):
    if v is None:
        return '–'
    return f'{v:.0f}' if abs(v) >= 100 else f'{v:.2f}' if abs(v) < 10 else f'{v:.1f}'


def report(eval_dir, cfg):
    out = os.path.join(eval_dir, 'report')
    os.makedirs(out, exist_ok=True)
    worlds = [w for w in cfg['worlds'] if os.path.isdir(os.path.join(eval_dir, w))]
    metrics, runs, maps, persons = {}, {}, {}, {}
    for w in worlds:
        dirs = sorted(glob.glob(os.path.join(eval_dir, w, 'run_*')))
        metrics[w] = [yaml.safe_load(open(os.path.join(d, 'metrics.yaml'))) for d in dirs
                      if os.path.exists(os.path.join(d, 'metrics.yaml'))]
        runs[w] = [Run(d) for d in dirs if os.path.exists(os.path.join(d, 'metrics.yaml'))]
        maps[w] = OccupancyMap(world_files(w)[1])
        persons[w] = person_of(cfg, w)
    with open(os.path.join(out, 'runs.csv'), 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(RUN_COLUMNS)
        for w in worlds:
            for m in metrics[w]:
                wr.writerow(['' if m.get(c) is None else m.get(c) for c in RUN_COLUMNS])
    titles, labels, medians = {}, {}, {}
    lines = ['# Mission evaluation', '',
             f'{sum(len(v) for v in metrics.values())} runs in {len(worlds)} worlds. A run succeeds when the FSM '
             'reaches ARRIVE within 1 m of the destination and the robot has not fallen over. Times are sim seconds from the mission start '
             '(PATROL); the medians are over the successful runs.', '',
             '| World | Arrived | Outcomes | ' + ' | '.join(h for _, h in SUMMARY) + ' |',
             '|---|---|---|' + '---|' * len(SUMMARY)]
    for w in worlds:
        ms = metrics[w]
        ok = [m for m in ms if m.get('success')]
        titles[w] = f'{w}: {len(ok)}/{len(ms)} arrived'
        labels[w] = f'{w} ({len(ok)}/{len(ms)})'
        outcomes = ', '.join(sorted({m['outcome'] for m in ms if m['outcome'] != 'arrived'})) or '–'
        vals = [_fmt(_median([m.get(k) for m in ok])) for k, _ in SUMMARY]
        lines.append(f'| {w} | {len(ok)}/{len(ms)} | {outcomes} | ' + ' | '.join(vals) + ' |')
        if ok:
            medians[w] = {ph: _median([m.get(ph.lower() + '_s') for m in ok])
                          for ph in ('PATROL', 'ALIGN', 'GREET', 'GUIDE')}
    lines += ['', 'Per run: `runs.csv`. Paths: `paths.png`. Time in each state: `phase_times.png`.', '']
    with open(os.path.join(out, 'summary.md'), 'w') as f:
        f.write('\n'.join(lines))
    paths_grid(os.path.join(out, 'paths.png'), worlds, runs, maps, cfg, persons, titles)
    phase_bars(os.path.join(out, 'phase_times.png'), worlds, medians, labels)
    return out
