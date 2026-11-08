"""Figures of a run (the path on the map, the state timeline) and of a whole evaluation.

Colours: the FSM states use the dataviz reference palette in an order validated (adjacent
pairs, in the order the states follow each other: PATROL SCAN ALIGN GREET GUIDE ARRIVE, the
same without SCAN, and PATROL ALIGN GREET GUIDE for the stacked bars) for colour-vision
deficiency and normal vision. GUIDE, the longest stretch of every path, has blue for contrast
on the light map. SCAN's magenta and ARRIVE's yellow are below 3:1 on the surface, so states
are always labelled (legend and direct labels) and the numbers are in the tables too."""
import math

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

STATE_COLORS = {'PATROL': '#008300', 'SCAN': '#e87ba4', 'ALIGN': '#6250d6', 'GREET': '#eb6834',
                'GUIDE': '#2a78d6', 'ARRIVE': '#eda100'}
OTHER = '#9a9893'          # before the mission and any other state
SURFACE = '#fcfcfb'
INK = '#0b0b0b'
INK2 = '#52514e'
GRID = '#e6e5e1'
MAP_FREE, MAP_UNKNOWN, MAP_WALL = (252, 252, 251), (233, 232, 228), (120, 119, 114)

plt.rcParams.update({
    'font.size': 9, 'axes.titlesize': 10, 'axes.labelsize': 9, 'axes.edgecolor': '#c3c2bd',
    'axes.labelcolor': INK2, 'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK,
    'axes.facecolor': SURFACE, 'figure.facecolor': SURFACE, 'savefig.facecolor': SURFACE,
    'axes.titlecolor': INK, 'legend.frameon': False,
})


def state_color(s):
    return STATE_COLORS.get(s, OTHER)


def map_rgb(occ_map):
    img = np.empty(occ_map.image.shape + (3,), np.uint8)
    img[:] = MAP_UNKNOWN
    img[occ_map.free] = MAP_FREE
    img[occ_map.occupied] = MAP_WALL
    return img


def crop_of(points, margin=2.5):
    pts = np.array([p for p in points if p is not None], float)
    x0, y0 = pts.min(axis=0) - margin
    x1, y1 = pts.max(axis=0) + margin
    return x0, x1, y0, y1


def draw_map(ax, occ_map, crop):
    ax.imshow(map_rgb(occ_map), extent=occ_map.extent, origin='upper', interpolation='nearest', zorder=0)
    ax.set_xlim(crop[0], crop[1])
    ax.set_ylim(crop[2], crop[3])
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')


def draw_path(ax, run, t0=None, lw=1.8, alpha=1.0):
    """The ground-truth path coloured by FSM state; returns the states drawn."""
    o = run.odom
    if not o or len(o['t']) < 2:
        return set()
    x, y = o['x'], o['y']
    states = run.state_at(o['t'])
    pts = np.column_stack([x, y])
    segs = np.stack([pts[:-1], pts[1:]], axis=1)
    cols = [state_color(s) for s in states[:-1]]
    ax.add_collection(LineCollection(segs, colors=cols, linewidths=lw, alpha=alpha, capstyle='round', zorder=3))
    return {s for s in states if s}


def draw_points(ax, cfg, person, label=True):
    dest = cfg['mission']['destination']
    ax.plot(*dest, marker='X', ms=9, color=INK, mec=SURFACE, mew=1.2, zorder=6, ls='none')
    if person is not None:
        ax.plot(*person, marker='o', ms=9, color=INK, mec=SURFACE, mew=1.2, zorder=6, ls='none')
    ax.annotate('', xy=(0.9, 0), xytext=(0, 0), zorder=6,
                arrowprops=dict(arrowstyle='-|>', color=INK, lw=1.6, mutation_scale=12))
    if label:
        ax.annotate('destination', dest, xytext=(6, 6), textcoords='offset points', color=INK, fontsize=8, zorder=7)
        if person is not None:
            ax.annotate('Sophie', person, xytext=(6, 6), textcoords='offset points', color=INK, fontsize=8, zorder=7)
        ax.annotate('start', (0, 0), xytext=(-6, -12), textcoords='offset points', color=INK, fontsize=8,
                    ha='right', zorder=7)


def state_legend(ax, states, extra=(), loc='upper left', **kw):
    """The states' legend on ax (an axes, or the figure with bbox_to_anchor to place it outside)."""
    order = [s for s in list(STATE_COLORS) if s in states]
    handles = [Line2D([], [], color=state_color(s), lw=2.4, label=s) for s in order]
    if any(s not in STATE_COLORS for s in states):
        handles.insert(0, Line2D([], [], color=OTHER, lw=2.4, label='before start'))
    handles += list(extra)
    ax.legend(handles=handles, loc=loc, fontsize=8, handlelength=1.6, ncol=1, borderaxespad=0.6,
              facecolor=SURFACE, framealpha=0.9, frameon=True, edgecolor=GRID, **kw)


def run_title(m):
    t = f"{m.get('world')} · run {m.get('run')} · {m.get('outcome')}"
    if m.get('total_s') is not None:
        t += f" in {m['total_s']:.0f} s"
    return t


def path_figure(path, run, occ_map, cfg, person, m):
    o = run.odom
    pts = [(0, 0), tuple(cfg['mission']['destination']), person]
    if o and len(o['t']):
        pts += list(zip(o['x'], o['y']))
    fig, ax = plt.subplots(figsize=(7.5, 6))
    draw_map(ax, occ_map, crop_of(pts))
    states = draw_path(ax, run)
    am = run.amcl
    extra = []
    if am and len(am['t']):
        ax.plot(am['x'], am['y'], color=INK2, lw=0.9, ls=(0, (3, 2)), zorder=4)
        extra.append(Line2D([], [], color=INK2, lw=0.9, ls=(0, (3, 2)), label='AMCL estimate'))
    draw_points(ax, cfg, person)
    ax.set_title(run_title(m), loc='left')
    state_legend(ax, states, extra)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def timeline_figure(path, run, cfg, person, m):
    segs = run.segments()
    t0 = next((a for s, a, _ in segs if s == 'PATROL'), segs[0][1] if segs else 0.0)
    if len(run.mission_segments()):
        segs = [g for g in segs if g[1] <= run.mission_segments()[-1][1]]    # the first mission only
    o = run.odom
    rows = 2 + (person is not None) + bool(run.amcl and len(run.amcl['t']))
    fig, axes = plt.subplots(rows, 1, figsize=(8, 1.2 + 1.5 * rows), sharex=True,
                             gridspec_kw={'height_ratios': [0.55] + [1] * (rows - 1)})
    ax = axes[0]
    for s, a, b in segs:
        ax.broken_barh([(a - t0, b - a)], (0, 1), facecolors=state_color(s), edgecolor=SURFACE, linewidth=1.5)
        if b - a > 0.06 * max(1.0, segs[-1][2] - t0):
            ax.text((a + b) / 2 - t0, 0.5, s, ha='center', va='center', fontsize=7.5,
                    color='#ffffff' if s in ('PATROL', 'ALIGN', 'GUIDE') else INK)
    if o and len(o['t']):
        ax.broken_barh([(o['t'][0] - t0, (segs[0][1] if segs else o['t'][-1]) - o['t'][0])], (0, 1),
                       facecolors=OTHER, edgecolor=SURFACE, linewidth=1.5)
    ax.set_yticks([])
    ax.set_title(run_title(m), loc='left', pad=22)
    present = [s for s in STATE_COLORS if any(seg[0] == s for seg in segs)]
    handles = [Line2D([], [], color=OTHER, lw=6, label='before start / IDLE')] + \
        [Line2D([], [], color=STATE_COLORS[s], lw=6, label=s) for s in present]
    ax.legend(handles=handles, loc='lower left', bbox_to_anchor=(0, 1.0), ncol=len(handles), fontsize=7.5,
              handlelength=1.2, columnspacing=1.0, borderaxespad=0.1)
    k = 1
    tt = o['t'] - t0 if o and len(o['t']) else np.array([])
    if person is not None and len(tt):
        axes[k].plot(tt, np.hypot(o['x'] - person[0], o['y'] - person[1]), color=INK, lw=1.4)
        axes[k].set_ylabel('to Sophie (m)')
        k += 1
    if len(tt):
        v = np.convolve(o['v'], np.ones(20) / 20, mode='same')
        axes[k].plot(tt, v, color=INK, lw=1.4)
        axes[k].set_ylabel('speed (m/s)')
        k += 1
    am = run.amcl
    if am and len(am['t']) and len(tt):
        e = np.hypot(am['x'] - np.interp(am['t'], o['t'], o['x']), am['y'] - np.interp(am['t'], o['t'], o['y']))
        axes[k].plot(am['t'] - t0, e, color=INK, lw=1.2, marker='.', ms=3)
        axes[k].set_ylabel('AMCL error (m)')
    for a in axes[1:]:
        a.grid(axis='y', color=GRID, lw=0.8)
        a.set_axisbelow(True)
        for sp in ('top', 'right'):
            a.spines[sp].set_visible(False)
    axes[-1].set_xlabel('sim time from the mission start (s)')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def paths_grid(path, worlds, runs_by_world, maps, cfg, persons, titles):
    n = len(worlds)
    cols = 4 if n > 4 else n
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 3.9 * rows), squeeze=False)
    seen = set()
    for k, w in enumerate(worlds):
        ax = axes[k // cols][k % cols]
        pts = [(0, 0), tuple(cfg['mission']['destination']), persons[w]]
        for r in runs_by_world.get(w, []):
            if r.odom and len(r.odom['t']):
                pts += list(zip(r.odom['x'], r.odom['y']))
        draw_map(ax, maps[w], crop_of(pts, 2.0))
        for r in runs_by_world.get(w, []):
            seen |= draw_path(ax, r, lw=1.5, alpha=0.85)
        draw_points(ax, cfg, persons[w], label=False)
        ax.set_title(titles[w], loc='left')
        ax.set_xlabel('')
        ax.set_ylabel('')
    for k in range(n, rows * cols):
        axes[k // cols][k % cols].axis('off')
    lax = axes[-1][-1] if n < rows * cols else None
    extra = [Line2D([], [], marker='o', color=INK, ls='none', ms=7, label='Sophie'),
             Line2D([], [], marker='X', color=INK, ls='none', ms=7, label='destination')]
    if lax is not None:
        state_legend(lax, seen, extra, loc='center')
    else:      # no spare panel: outside, right of the panels, so that it covers no path
        fig.tight_layout()
        state_legend(fig, seen, extra, loc='center left', bbox_to_anchor=(1.0, 0.5))
    fig.tight_layout()
    fig.savefig(path, dpi=110, bbox_inches='tight')
    plt.close(fig)


def phase_bars(path, worlds, medians, labels):
    """Horizontal stacked bars of the median time in each state per world (successful runs)."""
    phases = ['PATROL', 'ALIGN', 'GREET', 'GUIDE']
    fig, ax = plt.subplots(figsize=(8, 0.55 * len(worlds) + 1.4))
    ys = np.arange(len(worlds))[::-1]
    for y, w in zip(ys, worlds):
        md = medians.get(w)
        if not md:
            ax.text(0, y, '  no successful run', va='center', color=INK2, fontsize=8)
            continue
        left = 0.0
        for ph in phases:
            v = md.get(ph) or 0.0
            if v > 0:
                ax.barh(y, v, left=left, height=0.6, color=STATE_COLORS[ph], edgecolor=SURFACE, linewidth=2)
            left += v
        ax.text(left, y, f'  {left:.0f} s', va='center', color=INK, fontsize=8)
    ax.set_yticks(ys)
    ax.set_yticklabels([labels[w] for w in worlds])
    ax.set_xlabel('median sim time in each state, successful runs (s)')
    ax.grid(axis='x', color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for sp in ('top', 'right'):
        ax.spines[sp].set_visible(False)
    ax.legend(handles=[Line2D([], [], color=STATE_COLORS[p], lw=6, label=p) for p in phases],
              loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
