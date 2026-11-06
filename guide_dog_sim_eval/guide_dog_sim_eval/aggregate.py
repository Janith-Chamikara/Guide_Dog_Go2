"""Pools the runs' metrics into tables and plots for the paper.

Metrics are pooled over runs from their counts (MOTA from summed misses,
false positives and switches over summed ground-truth detections, IDF1 from
summed identity matches, and so on), not averaged per run, so long and busy
runs weigh more, as in the MOTChallenge benchmarks. Per-world numbers are in
per_world.csv. With compare=(a, b), the differences b - a come with 95 %
intervals from a paired bootstrap over worlds (both variants saw the same
clouds, so a world's difference carries no scene-to-scene variance).
"""

import csv
import glob
import math
import os
import statistics
from collections import defaultdict

import yaml

# Tracker variants in a fixed order and colour (categorical slots of the
# validated default palette; the same variant always has the same colour)
VARIANT_ORDER = ['full', 'no_split', 'no_still', 'no_map_match', 'no_occlusion_rule', 'no_fade', 'host_mode']
# host_mode: palette slot 8 (red); slot 7 (violet) failed the validator next to full's blue
COLORS = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300', '#e34948']
FACTOR_ORDER = {
    'robot_mode': ['static', 'rotate', 'patrol', 'guide'],
    'density': ['low', 'medium', 'high'],
    'loc_error': ['none', 'low', 'medium', 'high'],
    'map_change': ['none', 'some', 'many'],
}
COLUMNS = ['runs', 'gt', 'mota', 'motp', 'idf1', 'recall', 'precision', 'idsw', 'idsw_per_min',
           'fp_per_frame', 'mt', 'ml', 'frag', 'vel_rmse', 'id_kept_occl', 'false_moving_per_min',
           'false_tracks_per_min', 'det_recall', 'det_precision']
# The host mission's WATCH replayed on each tracker (watch.py)
WATCH_COLUMNS = ['watch_visitors', 'watch_visitor_recall', 'watch_recall_stopped', 'watch_recall_coming',
                 'watch_recall_far_stop', 'watch_checks_per_min', 'watch_false_per_min', 'watch_repeat_per_min',
                 'watch_latency_s']
WATCH_RULES = {1: 'stopped', 2: 'coming', 3: 'far_stop'}  # watch_state.cpp's rules
PCT = ('mota', 'idf1', 'recall', 'precision', 'id_kept_occl', 'det_recall', 'det_precision', 'watch_visitor_recall',
       'watch_recall_stopped', 'watch_recall_coming', 'watch_recall_far_stop')


def load(results):
    runs = []
    for path in sorted(glob.glob(os.path.join(results, '*', 'metrics.yaml'))):
        with open(path) as f:
            m = yaml.safe_load(f)
        if m and m.get('trackers'):
            runs.append(m)
    return runs


def variants(runs):
    names = {v for r in runs for v in r['trackers']}
    return [v for v in VARIANT_ORDER if v in names] + sorted(names - set(VARIANT_ORDER))


def color(v):
    return COLORS[VARIANT_ORDER.index(v)] if v in VARIANT_ORDER else '#6250d6'


def pool(runs, variant, subset='all'):
    s = defaultdict(float)
    n = 0
    latency = []
    for r in runs:
        if variant not in r['trackers'] or subset not in r['trackers'][variant]:
            continue  # e.g. a run scored before the subset existed
        m = {k: (0 if v is None else v) for k, v in r['trackers'][variant][subset].items()}
        a = r['trackers'][variant]['all']
        n += 1
        minutes = a.get('clouds_scored', 0) / 600.0
        s['gt'] += m['gt_detections']
        s['tp'] += m['tp']
        s['fp'] += m['fp']
        s['fn'] += m['fn']
        s['idsw'] += m['id_switches']
        s['dist'] += (m['motp'] or 0.0) * m['tp']
        s['idtp'] += m['idtp']
        s['id_gt'] += m['id_gt_detections']
        s['id_hyp'] += m['id_hyp_detections']
        s['mt'] += m['mostly_tracked']
        s['ml'] += m['mostly_lost']
        s['frag'] += m['fragmentations']
        s['vsq'] += m['velocity_sq_sum']
        s['vn'] += m['velocity_n']
        s['minutes'] += minutes
        s['frames'] += a.get('clouds_scored', 0)
        if subset == 'all':
            ev = a.get('occlusion_events') or 0
            s['occl_events'] += ev
            s['occl_kept'] += (a.get('id_kept_through_occlusion') or 0.0) * ev
            s['false_moving'] += (a.get('false_moving_per_min') or 0.0) * minutes
            # Distinct tracks never matched to a person: each is a camera check the mission may make
            s['false_tracks'] += a.get('spurious_person_tracks') or 0
            c = r['candidates'].get(variant, {})
            s['det_tp'] += c.get('tp', 0)
            s['det_fp'] += c.get('fp', 0)
            s['det_fn'] += c.get('fn', 0)
            w = (r.get('watch') or {}).get(variant)
            if w:
                s['w_minutes'] += minutes
                for k in ('engagements', 'false_alarm', 'repeat', 'visitors', 'visitors_engaged'):
                    s['w_' + k] += w[k]
                latency += w['latency_s']
                for rule, (hit, total) in w['visitors_by_rule'].items():
                    s[f'w_hit_{rule}'] += hit
                    s[f'w_total_{rule}'] += total

    def div(a, b):
        return a / b if b else float('nan')
    out = dict(runs=n, gt=int(s['gt']),
               mota=1 - div(s['fn'] + s['fp'] + s['idsw'], s['gt']),
               motp=div(s['dist'], s['tp']),
               idf1=div(2 * s['idtp'], s['id_gt'] + s['id_hyp']),
               recall=div(s['tp'], s['gt']), precision=div(s['tp'], s['tp'] + s['fp']),
               idsw=int(s['idsw']), idsw_per_min=div(s['idsw'], s['minutes']),
               fp_per_frame=div(s['fp'], s['frames']),
               mt=int(s['mt']), ml=int(s['ml']), frag=int(s['frag']),
               vel_rmse=math.sqrt(div(s['vsq'], s['vn'])) if s['vn'] else float('nan'),
               id_kept_occl=div(s['occl_kept'], s['occl_events']),
               false_moving_per_min=div(s['false_moving'], s['minutes']),
               false_tracks_per_min=div(s['false_tracks'], s['minutes']),
               det_recall=div(s['det_tp'], s['det_tp'] + s['det_fn']),
               det_precision=div(s['det_tp'], s['det_tp'] + s['det_fp']),
               watch_visitors=int(s['w_visitors']),
               watch_visitor_recall=div(s['w_visitors_engaged'], s['w_visitors']),
               watch_checks_per_min=div(s['w_engagements'], s['w_minutes']),
               watch_false_per_min=div(s['w_false_alarm'], s['w_minutes']),
               watch_repeat_per_min=div(s['w_repeat'], s['w_minutes']),
               watch_latency_s=float(statistics.median(latency)) if latency else float('nan'),
               **{f'watch_recall_{name}': div(s[f'w_hit_{rule}'], s[f'w_total_{rule}'])
                  for rule, name in WATCH_RULES.items()})
    if subset != 'all':
        for k in ['id_kept_occl', 'false_moving_per_min', 'false_tracks_per_min', 'det_recall',
                  'det_precision'] + WATCH_COLUMNS:
            out[k] = float('nan')
    return out


def pooled_counts(runs, variant, key):
    acc = defaultdict(lambda: [0, 0])
    for r in runs:
        if variant in r['trackers']:
            for k, (m, t) in r['trackers'][variant]['all'].get(key, {}).items():
                acc[k][0] += m
                acc[k][1] += t
    return acc


def fmt(v, k=''):
    if isinstance(v, float):
        if math.isnan(v):
            return '-'
        if k in PCT:
            return f'{100 * v:.1f}'
        return f'{v:.2f}'
    return str(v)


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def md_table(header, rows):
    out = ['| ' + ' | '.join(header) + ' |', '|' + '|'.join('---' for _ in header) + '|']
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out)


def tex_table(caption, label, header, rows):
    cols = 'l' * 1 + 'r' * (len(header) - 1)
    body = ' \\\\\n'.join(' & '.join(str(c).replace('_', '\\_') for c in r) for r in rows)
    head = ' & '.join(h.replace('_', '\\_').replace('%', '\\%') for h in header)
    return (f'\\begin{{table}}[t]\n\\centering\n\\caption{{{caption}}}\n\\label{{{label}}}\n'
            f'\\begin{{tabular}}{{{cols}}}\n\\toprule\n{head} \\\\\n\\midrule\n{body} \\\\\n'
            f'\\bottomrule\n\\end{{tabular}}\n\\end{{table}}\n')


def compare(runs, a, b, samples=2000, seed=0):
    """Pooled b - a per measure, with a 95 % paired bootstrap interval over runs."""
    import numpy as np
    keys = ['recall', 'precision', 'mota', 'idf1', 'idsw_per_min', 'false_tracks_per_min', 'false_moving_per_min',
            'vel_rmse', 'id_kept_occl', 'det_recall'] + WATCH_COLUMNS[1:-1]  # latency: steps of one cloud
    pa, pb = pool(runs, a), pool(runs, b)
    rng = np.random.default_rng(seed)
    boot = defaultdict(list)
    for _ in range(samples):
        rs = [runs[i] for i in rng.integers(0, len(runs), len(runs))]
        ra, rb = pool(rs, a), pool(rs, b)
        for k in keys:
            boot[k].append(rb[k] - ra[k])
    rows = []
    for k in keys:
        lo, hi = np.nanpercentile(boot[k], [2.5, 97.5]) if not all(map(math.isnan, boot[k])) else (math.nan,) * 2
        rows.append([k, pa[k], pb[k], pb[k] - pa[k], float(lo), float(hi)])
    return rows


def aggregate(results, out=None, compare_variants=None):
    runs = load(results)
    if not runs:
        raise SystemExit(f'no metrics.yaml under {results}')
    out = out or os.path.join(results, '_summary')
    os.makedirs(out, exist_ok=True)
    vs = variants(runs)
    md = [f'# Simulation results\n\n{len(runs)} runs, tracker variants: {", ".join(vs)}. '
          'MOTA, IDF1, recall, precision and detection numbers in %; pooled over runs.\n']
    tex = []
    show = ['runs', 'gt', 'mota', 'motp', 'idf1', 'recall', 'precision', 'idsw_per_min', 'fp_per_frame',
            'mt', 'ml', 'vel_rmse', 'id_kept_occl', 'false_moving_per_min', 'false_tracks_per_min', 'det_recall',
            'det_precision']

    # Overall, walking / standing people, and by how much of them is hidden.
    # Subsets: only the measures on the people's side (every unmatched track
    # would count as a false positive in each subset)
    show_sub = ['runs', 'gt', 'recall', 'motp', 'idsw_per_min', 'mt', 'ml', 'frag', 'vel_rmse']
    for subset in ('all', 'walking', 'standing', 'upper_visible', 'partly_hidden'):
        cols = show if subset == 'all' else show_sub
        rows = [[v] + [fmt(pool(runs, v, subset)[k], k) for k in cols] for v in vs]
        write_csv(os.path.join(out, f'overall_{subset}.csv'), ['variant'] + cols,
                  [[v] + [pool(runs, v, subset)[k] for k in cols] for v in vs])
        md.append(f'## Overall ({subset} people)\n\n' + md_table(['variant'] + cols, rows) + '\n')
        if subset == 'all':
            hdr = ['Variant', 'MOTA', 'IDF1', 'Rec.', 'Prec.', 'IDSW/min', 'FP/frame', 'MOTP (m)']
            keys = ['mota', 'idf1', 'recall', 'precision', 'idsw_per_min', 'fp_per_frame', 'motp']
            tex.append(tex_table('Person tracking over all simulated worlds (pooled).', 'tab:sim_overall', hdr,
                                 [[v] + [fmt(pool(runs, v)[k], k) for k in keys] for v in vs]))
            if any(r.get('watch') for r in runs):
                write_csv(os.path.join(out, 'watch.csv'), ['variant'] + WATCH_COLUMNS,
                          [[v] + [pool(runs, v)[k] for k in WATCH_COLUMNS] for v in vs])
                md.append('## Host mission WATCH, replayed on the tracks\n\n'
                          'Visitors: people the engage rules pick with perfect tracking; recall: the share of them '
                          'the tracker gets engaged, overall and by the rule that picks them (walked up and stopped, '
                          'coming towards the robot, stopped further away). Checks: track IDs that qualify (a turn '
                          'and a camera check), false: with nobody within 1 m, repeat: a person engaged again under a '
                          'new track ID; per minute. Latency: median s after the perfect-tracking engagement. See '
                          'watch.py.\n\n' +
                          md_table(['variant'] + WATCH_COLUMNS,
                                   [[v] + [fmt(pool(runs, v)[k], k) for k in WATCH_COLUMNS] for v in vs]) + '\n')
    if compare_variants:
        a, b = compare_variants
        if a in vs and b in vs:
            rows = compare(runs, a, b)
            write_csv(os.path.join(out, f'compare_{a}_{b}.csv'), ['measure', a, b, 'diff', 'ci_low', 'ci_high'],
                      rows)
            scale = lambda k: 100 if k in PCT else 1  # noqa: E731
            md.append(f'## {b} vs {a}, paired\n\n{b} - {a} over the same {len(runs)} runs; 95 % interval from a '
                      'paired bootstrap over runs (percentage points for %).\n\n' +
                      md_table(['measure', a, b, 'difference', '95 % interval'],
                               [[k, fmt(x, k), fmt(y, k), f'{scale(k) * d:+.2f}',
                                 f'[{scale(k) * lo:+.2f}, {scale(k) * hi:+.2f}]'] for k, x, y, d, lo, hi in rows]) +
                      '\n')

    # By family and by factor, per variant
    groups = {'family': lambda r: r.get('scenario', {}).get('family', '?')}
    for fac in FACTOR_ORDER:
        groups[fac] = lambda r, fac=fac: r.get('scenario', {}).get('factors', {}).get(fac, '?')
    by = {}
    for gname, key in groups.items():
        levels = defaultdict(list)
        for r in runs:
            levels[key(r)].append(r)
        order = FACTOR_ORDER.get(gname) or sorted(levels)
        order = [lv for lv in order if lv in levels]
        by[gname] = (order, levels)
        rows, csv_rows = [], []
        for lv in order:
            for v in vs:
                p = pool(levels[lv], v)
                rows.append([lv, v] + [fmt(p[k], k) for k in show])
                csv_rows.append([lv, v] + [p[k] for k in show])
        write_csv(os.path.join(out, f'by_{gname}.csv'), [gname, 'variant'] + show, csv_rows)
        note = '' if gname == 'family' else (
            'Each level has different worlds (layout, crowd, robot path), so this table mixes the factor with '
            'everything else; variants within a row are comparable (same clouds). For the factor itself, run '
            'a controlled sweep (run_batch --loc-error sweep).\n\n')
        md.append(f'## By {gname}\n\n' + note + md_table([gname, 'variant'] + show, rows) + '\n')
        hdr = [gname.replace('_', ' ').capitalize()] + [f'{v} MOTA' for v in vs] + ['full IDF1']
        tex.append(tex_table(f'MOTA (\\%) by {gname.replace("_", " ")}.', f'tab:sim_{gname}', hdr,
                             [[lv] + [fmt(pool(levels[lv], v)['mota'], 'mota') for v in vs] +
                              [fmt(pool(levels[lv], vs[0])['idf1'], 'idf1')] for lv in order]))

    # Recall by role and range (pooled counts)
    for key, title in (('counts_by_role', 'role'), ('counts_by_range', 'range')):
        cats = sorted({k for v in vs for k in pooled_counts(runs, v, key)},
                      key=lambda s: (float(s.split('-')[0]) if title == 'range' else 0, s))
        rows = []
        for c in cats:
            row = [c]
            for v in vs:
                m, t = pooled_counts(runs, v, key).get(c, (0, 0))
                row.append(fmt(m / t if t else float('nan'), 'recall'))
            rows.append(row)
        write_csv(os.path.join(out, f'recall_by_{title}.csv'), [title] + vs, rows)
        md.append(f'## Recall (%) by {title}\n\n' + md_table([title] + vs, rows) + '\n')

    # Per world
    rows = []
    for r in runs:
        sc = r.get('scenario', {})
        f = sc.get('factors', {})
        row = [r.get('run_name', r['world']), sc.get('family', ''), sc.get('people', ''), f.get('robot_mode', ''),
               f.get('density', ''), f.get('loc_error', ''), f.get('map_change', ''),
               fmt(r.get('visible_fraction', float('nan')), 'recall'), (r.get('run') or {}).get('rtf')]
        for v in vs:
            a = r['trackers'].get(v, {}).get('all', {})
            row += [fmt(a.get('mota') if a.get('mota') is not None else float('nan'), 'mota'),
                    fmt(a.get('idf1') if a.get('idf1') is not None else float('nan'), 'idf1')]
        rows.append(row)
    hdr = ['run', 'family', 'people', 'robot', 'density', 'loc_error', 'map_change', 'visible %', 'rtf']
    hdr += [f'{v} {k}' for v in vs for k in ('MOTA', 'IDF1')]
    write_csv(os.path.join(out, 'per_world.csv'), hdr, rows)
    md.append('## Per world\n\n' + md_table(hdr, rows) + '\n')

    with open(os.path.join(out, 'results.md'), 'w') as f:
        f.write('\n'.join(md))
    with open(os.path.join(out, 'tables.tex'), 'w') as f:
        f.write('% Needs \\usepackage{booktabs}\n' + '\n'.join(tex))
    plots(runs, vs, by, out)
    return out


def _style(ax):
    ax.spines[['top', 'right']].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color('#9a9993')
    ax.tick_params(colors='#52514e', labelsize=8)
    ax.yaxis.grid(True, color='#e4e3df', lw=0.8)
    ax.set_axisbelow(True)


def _bars(ax, groups, vs, value, ylabel, floor=None):
    """Grouped bars; with floor, bars below it are cut there and labelled with their value
    (one world at -1300 % MOTA otherwise flattens every other bar)."""
    n = len(vs)
    width = 0.8 / n
    clipped = False
    for i, v in enumerate(vs):
        xs = [g + (i - (n - 1) / 2) * width for g in range(len(groups))]
        ys = [value(g, v) for g in groups]
        ys = [0 if math.isnan(y) else y for y in ys]
        ax.bar(xs, [max(y, floor) if floor is not None else y for y in ys], width * 0.9, color=color(v),
               label=v, edgecolor='#fcfcfb', linewidth=1.0)
        for x, y in zip(xs, ys):
            if floor is not None and y < floor:
                ax.text(x, floor, f'{y:.0f}', rotation=90, ha='center', va='top', fontsize=6, color='#52514e')
                clipped = True
    if clipped:
        ax.set_ylim(bottom=floor * 1.35)
    ax.set_xticks(range(len(groups)))
    ax.set_xticklabels([g.removeprefix('bld_') for g in groups], rotation=35 if len(groups) > 12 else 30,
                       ha='right')
    ax.set_ylabel(ylabel, color='#52514e', fontsize=9)
    _style(ax)


def plots(runs, vs, by, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plt.rcParams.update({'font.size': 9, 'figure.facecolor': '#fcfcfb', 'axes.facecolor': '#fcfcfb',
                         'savefig.facecolor': '#fcfcfb'})
    # MOTA and IDF1 by family: two panels on one x axis, never two y scales
    order, levels = by['family']
    fig, axes = plt.subplots(2, 1, figsize=(max(7.2, 1.5 + 0.42 * len(order)), 5.2), sharex=True)
    _bars(axes[0], order, vs, lambda g, v: 100 * pool(levels[g], v)['mota'], 'MOTA (%)', floor=-200)
    _bars(axes[1], order, vs, lambda g, v: 100 * pool(levels[g], v)['idf1'], 'IDF1 (%)')
    axes[0].legend(ncol=min(4, len(vs)), fontsize=8, frameon=False, loc='lower left', bbox_to_anchor=(0, 1.0))
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'mota_idf1_by_family.png'), dpi=200)
    fig.savefig(os.path.join(out, 'mota_idf1_by_family.pdf'))
    plt.close(fig)

    # MOTA by each factor: small multiples
    facs = [f for f in FACTOR_ORDER if f in by]
    fig, axes = plt.subplots(1, len(facs), figsize=(3.0 * len(facs), 3.0), sharey=True)
    for ax, fac in zip(axes, facs):
        order, levels = by[fac]
        _bars(ax, order, vs, lambda g, v, levels=levels: 100 * pool(levels[g], v)['mota'],
              'MOTA (%)' if ax is axes[0] else '', floor=-200)
        ax.set_title(fac.replace('_', ' '), fontsize=9, color='#0b0b0b')
    axes[0].legend(fontsize=7, frameon=False, loc='lower left')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'mota_by_factor.png'), dpi=200)
    fig.savefig(os.path.join(out, 'mota_by_factor.pdf'))
    plt.close(fig)

    # Recall by range: lines, direct-labelled at the end
    fig, ax = plt.subplots(figsize=(4.6, 3.2))
    for v in vs:
        acc = pooled_counts(runs, v, 'counts_by_range')
        bins = sorted(acc, key=lambda s: float(s.split('-')[0]))
        xs = [float(b.split('-')[0]) + 1.0 for b in bins]
        ys = [100 * acc[b][0] / acc[b][1] if acc[b][1] else float('nan') for b in bins]
        ax.plot(xs, ys, '-o', color=color(v), lw=2, ms=4, label=v)
    ax.set_xlabel('distance from the LiDAR (m, bin centre)', color='#52514e', fontsize=9)
    ax.set_ylabel('recall (%)', color='#52514e', fontsize=9)
    ax.legend(fontsize=7, frameon=False)
    _style(ax)
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'recall_by_range.png'), dpi=200)
    fig.savefig(os.path.join(out, 'recall_by_range.pdf'))
    plt.close(fig)
