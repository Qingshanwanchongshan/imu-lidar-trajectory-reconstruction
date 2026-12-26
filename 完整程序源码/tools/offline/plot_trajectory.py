#!/usr/bin/env python3
"""Plot a TUM-format trajectory offline as PNG figures and one standalone HTML page.

TUM rows are `t x y z qx qy qz qw` in seconds and meters.  Everything is
recentered on the first estimated pose, so the optional comparison trajectory
and point map share the same origin.  Only measured geometry is reported; no
accuracy claim is computed here.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys
import os

ROOT = Path(__file__).resolve().parents[2]
_DEPS = ROOT / 'tmp' / 'offline_deps'
if _DEPS.is_dir() and str(_DEPS) not in sys.path:
    sys.path.insert(0, str(_DEPS))
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / 'tmp' / 'matplotlib_cache'))

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

DPI = 200
MAX_MAP_POINTS = 20000
PNG_NAMES = ('trajectory_xy.png', 'trajectory_3d.png', 'height_time.png')


def read_tum(path):
    """Return an Nx8 float array; reject bad rows instead of filtering them."""
    rows = []
    path = Path(path)
    with path.open(encoding='utf-8-sig') as stream:
        for number, line in enumerate(stream, 1):
            text = line.strip()
            if not text or text.startswith('#'):
                continue
            fields = text.split()
            if len(fields) != 8:
                raise ValueError(f'{path}:{number}: expected 8 fields, got {len(fields)}')
            try:
                values = [float(field) for field in fields]
            except ValueError:
                raise ValueError(f'{path}:{number}: non-numeric field') from None
            if not all(math.isfinite(value) for value in values):
                raise ValueError(f'{path}:{number}: non-finite value')
            if not any(values[4:8]):
                raise ValueError(f'{path}:{number}: zero quaternion')
            if rows and values[0] <= rows[-1][0]:
                raise ValueError(f'{path}:{number}: time must increase strictly')
            rows.append(values)
    if not rows:
        raise ValueError(f'{path}: no poses found')
    return np.asarray(rows, dtype=float)


def read_map(path):
    """Return a finite Nx3 point array from a .npy file."""
    data = np.load(Path(path), allow_pickle=False)
    if not isinstance(data, np.ndarray) or data.ndim != 2 or data.shape[1] != 3:
        raise ValueError(f'{path}: map must be a Nx3 array')
    data = data.astype(float, copy=False)
    if not np.isfinite(data).all():
        raise ValueError(f'{path}: map contains non-finite points')
    return data


def thin_map(points):
    """Keep at most MAX_MAP_POINTS points using an evenly spaced index stride."""
    if len(points) <= MAX_MAP_POINTS:
        return points
    index = np.linspace(0, len(points) - 1, MAX_MAP_POINTS).round().astype(int)
    return points[index]


def _summary(tum, label, digest):
    xyz = tum[:, 1:4]
    steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1) if len(xyz) > 1 else []
    return {
        'poses': int(len(tum)),
        'duration_s': float(tum[-1, 0] - tum[0, 0]),
        'path_length_m': float(np.sum(steps)),
        'displacement_m': float(np.linalg.norm(xyz[-1] - xyz[0])),
        'label': label,
        'input_sha256': digest,
    }


def _legend_below(ax, handles=None):
    handles = handles if handles is not None else ax.get_legend_handles_labels()[0]
    if handles:
        ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=3,
                  frameon=False, fontsize=9)


def _save(fig, path):
    fig.patch.set_facecolor('white')
    fig.savefig(path, dpi=DPI, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def _style(ax, title):
    ax.set_title(title, fontsize=12, fontweight='bold', pad=10)
    ax.set_facecolor('white')
    ax.grid(True, color='#d9dde3', linewidth=0.6, alpha=0.9)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)


def _equal_xy(ax, arrays):
    """Square view keeping the true extents; origin (0, 0) stays visible."""
    points = np.vstack([np.zeros((1, 2))] + arrays)
    low = points.min(axis=0)
    high = points.max(axis=0)
    span = max(float((high - low).max()), 1.0) * 1.1
    center = (low + high) / 2.0
    ax.set_xlim(center[0] - span / 2.0, center[0] + span / 2.0)
    ax.set_ylim(center[1] - span / 2.0, center[1] + span / 2.0)
    ax.set_aspect('equal', adjustable='box')


def _draw_xy(ax, label, xyz, compare, points):
    if points is not None:
        ax.scatter(points[:, 0], points[:, 1], s=1, c='#b0b7c3', alpha=0.5,
                   linewidths=0, label='map points')
    if compare is not None:
        ax.plot(compare[:, 0], compare[:, 1], '--', color='#ff7f0e', linewidth=1.8,
                label=f'comparison: {len(compare)} poses')
    ax.plot(xyz[:, 0], xyz[:, 1], '-', color='#1f77b4', linewidth=2.0,
            label=f'estimated trajectory ({label})')
    ax.plot(xyz[0, 0], xyz[0, 1], 'o', color='green', markersize=9, zorder=5,
            label='start')
    ax.plot(xyz[-1, 0], xyz[-1, 1], 'o', color='red', markersize=9, zorder=5,
            label='end')
    _style(ax, f'Estimated trajectory (XY), {label}')
    ax.set_xlabel('x (m, recentered)')
    ax.set_ylabel('y (m, recentered)')
    _legend_below(ax)
    arrays = [xyz[:, :2]] + ([compare[:, :2]] if compare is not None else [])
    if points is not None and len(points):
        arrays.append(points[:, :2])
    _equal_xy(ax, arrays)


def _draw_3d(ax, label, xyz, compare, points):
    if points is not None:
        ax.scatter(points[:, 0], points[:, 1], points[:, 2], s=1, c='#b0b7c3',
                   alpha=0.4, linewidths=0, label='map points')
    if compare is not None:
        ax.plot(compare[:, 0], compare[:, 1], compare[:, 2], '--',
                color='#ff7f0e', linewidth=1.8, label='comparison')
    ax.plot(xyz[:, 0], xyz[:, 1], xyz[:, 2], '-', color='#1f77b4', linewidth=2.0,
            label=f'estimated trajectory ({label})')
    ax.scatter(*xyz[0], color='green', s=50, depthshade=False, label='start')
    ax.scatter(*xyz[-1], color='red', s=50, depthshade=False, label='end')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_zlabel('z (m)')
    ax.set_title(f'Estimated trajectory (3D), {label}', fontsize=12,
                 fontweight='bold', pad=10)
    ax.set_facecolor('white')
    arrays = [xyz] + ([compare] if compare is not None else [])
    if points is not None and len(points):
        arrays.append(points)
    stacked = np.vstack([np.zeros((1, 3))] + arrays)
    low = stacked.min(axis=0)
    high = stacked.max(axis=0)
    extents = np.maximum(high - low, 1.0)  # never collapse or divide by zero
    center = (low + high) / 2.0
    for setter, value, size in ((ax.set_xlim, center[0], extents[0]),
                                (ax.set_ylim, center[1], extents[1]),
                                (ax.set_zlim, center[2], extents[2])):
        setter(value - size / 2.0, value + size / 2.0)
    try:  # box aspect follows physical extents, so slopes read truthfully
        ax.set_box_aspect(tuple(extents), zoom=1.2)
    except (AttributeError, TypeError):
        pass
    ax.legend(loc='upper left', fontsize=8, frameon=False)


def _draw_height(ax, label, tum, compare):
    t = tum[:, 0] - tum[0, 0]
    if compare is not None:  # compare is (time since its own first sample, z)
        ax.plot(compare[:, 0], compare[:, 1], '--', color='#ff7f0e',
                linewidth=1.8, label='comparison')
    ax.plot(t, tum[:, 3], '-', color='#1f77b4', linewidth=2.0,
            label=f'estimated trajectory ({label})')
    ax.plot(t[0], tum[0, 3], 'o', color='green', markersize=9, label='start')
    ax.plot(t[-1], tum[-1, 3], 'o', color='red', markersize=9, label='end')
    if t[-1] > 0:
        ax.set_xlim(0, float(t[-1]))
    _style(ax, f'Height over time, {label}')
    ax.set_xlabel('time since first sample (s)')
    ax.set_ylabel('z (m)')
    _legend_below(ax)


def _write_html(path, label, tum, compare, points):
    from plotly.subplots import make_subplots
    import plotly.graph_objects as go

    figures = make_subplots(
        rows=1, cols=2, specs=[[{'type': 'xy'}, {'type': 'scene'}]],
        subplot_titles=(f'XY, {label}', f'3D, {label}'))
    if points is not None:
        figures.add_trace(go.Scatter(x=points[:, 0], y=points[:, 1], mode='markers',
                                     marker={'size': 2, 'color': '#b0b7c3'},
                                     name='map points', hoverinfo='skip'),
                          row=1, col=1)
        figures.add_trace(go.Scatter3d(x=points[:, 0], y=points[:, 1], z=points[:, 2],
                                       mode='markers',
                                       marker={'size': 2, 'color': '#b0b7c3'},
                                       name='map points (3D)', hoverinfo='skip'),
                          row=1, col=2)
    if compare is not None:
        figures.add_trace(go.Scatter(x=compare[:, 0], y=compare[:, 1], mode='lines',
                                     name='comparison',
                                     line={'color': '#ff7f0e', 'dash': 'dash'}),
                          row=1, col=1)
        figures.add_trace(go.Scatter3d(x=compare[:, 0], y=compare[:, 1],
                                       z=compare[:, 2], mode='lines',
                                       name='comparison (3D)',
                                       line={'color': '#ff7f0e', 'dash': 'dash'}),
                          row=1, col=2)
    hover = [f't={value:.3f} s' for value in tum[:, 0] - tum[0, 0]]
    figures.add_trace(go.Scatter(x=tum[:, 1], y=tum[:, 2], mode='lines',
                                 name=f'estimated trajectory ({label})',
                                 line={'color': '#1f77b4', 'width': 3},
                                 text=hover, hoverinfo='text+x+y'), row=1, col=1)
    figures.add_trace(go.Scatter3d(x=tum[:, 1], y=tum[:, 2], z=tum[:, 3],
                                   mode='lines',
                                   name=f'estimated trajectory 3D ({label})',
                                   line={'color': '#1f77b4', 'width': 5},
                                   text=hover, hoverinfo='text+x+y+z'),
                      row=1, col=2)
    for index, color, name in ((0, 'green', 'start'), (-1, 'red', 'end')):
        marker = {'size': 10, 'color': color}
        note = [f'{name}: t={tum[index, 0]:.3f} s']
        figures.add_trace(go.Scatter(x=[tum[index, 1]], y=[tum[index, 2]],
                                     mode='markers', name=name, marker=marker,
                                     hovertext=note), row=1, col=1)
        figures.add_trace(go.Scatter3d(x=[tum[index, 1]], y=[tum[index, 2]],
                                       z=[tum[index, 3]], mode='markers',
                                       name=f'{name} (3D)', marker=marker,
                                       hovertext=note), row=1, col=2)
    figures.update_layout(
        title={'text': f'Estimated trajectory, {label}', 'x': 0.5},
        paper_bgcolor='white', width=1400, height=720,
        legend={'orientation': 'h', 'y': -0.08},
        annotations=[{'text': 'Units: meters. Recentered on the first estimate.',
                      'showarrow': False, 'xref': 'paper', 'yref': 'paper',
                      'x': 0.5, 'y': -0.16, 'font': {'size': 11, 'color': '#555'}}],
        scene={'xaxis': {'title': 'x (m)', 'backgroundcolor': 'white'},
               'yaxis': {'title': 'y (m)', 'backgroundcolor': 'white'},
               'zaxis': {'title': 'z (m)', 'backgroundcolor': 'white'},
               'aspectmode': 'data'})
    figures.update_xaxes(title_text='x (m, recentered)', gridcolor='#d9dde3',
                         zeroline=True, zerolinecolor='#9aa3b0', row=1, col=1)
    figures.update_yaxes(title_text='y (m, recentered)', gridcolor='#d9dde3',
                         zeroline=True, zerolinecolor='#9aa3b0',
                         scaleanchor='x', scaleratio=1, row=1, col=1)
    figures.write_html(path, include_plotlyjs=True, full_html=True,
                       config={'responsive': True})


def plot_trajectory(trajectory_path, output_dir, compare=None, label='Odometry',
                    map_file=None):
    """Validate all inputs, then write figures, HTML and summary.json."""
    tum = read_tum(trajectory_path)
    digest = hashlib.sha256(Path(trajectory_path).read_bytes()).hexdigest()
    other = read_tum(compare) if compare is not None else None
    points = thin_map(read_map(map_file)) if map_file is not None else None
    summary = _summary(tum, label, digest)
    if other is not None:
        summary['compare_poses'] = int(len(other))
    if points is not None:
        summary['map_points_plotted'] = int(len(points))

    out = Path(output_dir)
    if out.exists():
        raise FileExistsError(f'output directory already exists: {out}')
    out.mkdir(parents=True)
    try:
        _render(out, label, tum, other, points)
        (out / 'summary.json').write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + '\n',
            encoding='utf-8')
    except Exception:
        for leftover in out.iterdir():
            leftover.unlink()
        out.rmdir()
        raise
    return summary


def _render(out, label, tum, other, points):
    """Draw all figures and the HTML page into an existing directory."""
    origin = tum[0, 1:4]  # single shared origin, always the first estimate
    xyz = tum[:, 1:4] - origin
    t = tum[:, 0] - tum[0, 0]
    compare_local = compare_heights = None
    if other is not None:
        compare_local = other[:, 1:4] - origin
        compare_heights = np.column_stack((other[:, 0] - tum[0, 0],
                                          compare_local[:, 2]))
    local_points = points - origin if points is not None else None

    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    _draw_xy(ax, label, xyz, compare_local, local_points)
    _save(fig, out / PNG_NAMES[0])

    fig = plt.figure(figsize=(8.5, 7.0))
    _draw_3d(fig.add_subplot(111, projection='3d'), label, xyz, compare_local,
             local_points)
    _save(fig, out / PNG_NAMES[1])

    fig, ax = plt.subplots(figsize=(8.0, 4.5))
    _draw_height(ax, label, np.column_stack((tum[:, 0], xyz)), compare_heights)
    _save(fig, out / PNG_NAMES[2])

    _write_html(out / 'trajectory.html', label, np.column_stack((tum[:, 0], xyz)),
                compare_local, local_points)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Plot a TUM trajectory offline (PNG figures + standalone HTML).')
    parser.add_argument('--trajectory', required=True, help='TUM poses: t x y z qx qy qz qw')
    parser.add_argument('--output-dir', help='new directory, must not exist (defaults to results/plot_<timestamp>)')
    parser.add_argument('--label', default='Odometry', help='name shown for the estimated path')
    parser.add_argument('--compare', help='optional TUM trajectory to overlay')
    parser.add_argument('--map', help='optional Nx3 .npy point map to overlay')
    args = parser.parse_args(argv)
    output_dir = args.output_dir or (
        ROOT / 'results' / ('plot_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    )
    try:
        summary = plot_trajectory(args.trajectory, output_dir,
                                  compare=args.compare, label=args.label,
                                  map_file=args.map)
    except Exception as error:  # noqa: BLE001 - report every failure to the user
        print(f'error: {error}', file=sys.stderr)
        return 1
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
