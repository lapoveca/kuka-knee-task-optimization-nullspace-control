#!/usr/bin/env python3
"""Offline selected-knee-run evaluation. No ROS imports or robot commands.
Dependencies: numpy, scipy, matplotlib; pillow only for --gif.
Run: python3 analyze_selected_knee_run.py --run-dir RUN --plan-dir PLAN
"""
import argparse
import base64
from collections import Counter
from datetime import datetime, timezone
import hashlib
import html
import json
from pathlib import Path
import textwrap
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator, ScalarFormatter
import numpy as np
import csv
from scipy.spatial.transform import Rotation, Slerp

J = [f'lbr_A{i}' for i in range(1, 8)]
COLORS = [
    '#0072B2', '#D55E00', '#009E73', '#CC79A7',
    '#E69F00', '#56B4E9', '#555555',
]
plt.rcParams.update({
    'font.size': 10,
    'axes.titlesize': 12,
    'axes.labelsize': 10,
    'legend.fontsize': 9,
    'figure.dpi': 110,
    'savefig.dpi': 160,
    'axes.spines.top': False,
    'axes.spines.right': False,
    'axes.grid': True,
    'grid.alpha': .22,
    'lines.linewidth': 1.35,
    'axes.prop_cycle': plt.cycler(color=COLORS),
})


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def read_json(p):
    return json.loads(p.read_text()) if p.is_file() else {}


def clean(x):
    if isinstance(x, dict):
        return {str(k): clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    if isinstance(x, np.ndarray):
        return clean(x.tolist())
    if isinstance(x, (np.floating, float)):
        return float(x) if np.isfinite(x) else None
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x


def csv_read_columns(path):
    with Path(path).open(newline='', encoding='utf-8-sig') as stream:
        reader = csv.DictReader(stream)
        names = reader.fieldnames
        if not names or len(set(names)) != len(names):
            raise ValueError('Missing or duplicate CSV headers')
        columns = {name: [] for name in names}
        for line, row in enumerate(reader, 2):
            if None in row or any(v is None for v in row.values()):
                raise ValueError(f'Malformed CSV row {line}')
            for name in names:
                columns[name].append(row[name])
    return {
        name: np.asarray(v, dtype=str)
        for name, v in columns.items()
    }


def csv_nrows(columns):
    return len(next(iter(columns.values()))) if columns else 0


def csv_numeric(columns, names, coerce=False):
    def number(v, name, index):
        try:
            return float(v)
        except (ValueError, TypeError):
            if coerce:
                return np.nan
            raise ValueError(
                f'Invalid numeric value in {name}, row {index + 2}: {v!r}'
            )

    return np.column_stack([
        np.asarray(
            [number(v, name, i) for i, v in enumerate(columns[name])],
            dtype=float,
        )
        for name in names
    ])


def csv_write_records(path, records):
    records = list(records)
    names = list(dict.fromkeys(k for row in records for k in row))
    with Path(path).open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=names)
        writer.writeheader()
        writer.writerows(records)


def csv_write_columns(path, columns):
    names = list(columns)
    if len({len(columns[n]) for n in names}) > 1:
        raise ValueError('Unequal CSV column lengths')
    with Path(path).open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(names)
        writer.writerows(zip(*(columns[n] for n in names)))


def pose(df, prefix):
    p = csv_numeric(df, [f'{prefix}_position_{a}' for a in 'xyz'])
    q = csv_numeric(df, [f'{prefix}_quaternion_{a}' for a in 'xyzw'])
    if (
        not np.isfinite(p).all()
        or not np.isfinite(q).all()
        or np.any(np.linalg.norm(q, axis=1) < 1e-8)
    ):
        raise ValueError(
            f'Invalid position/quaternion in {prefix}; '
            'refusing misleading pose metrics.'
        )
    return p, Rotation.from_quat(q)


def stats(y, t):
    y = np.asarray(y, float)
    ok = np.isfinite(y)
    if not ok.any():
        return {'valid_samples': 0}
    v, tt = y[ok], np.asarray(t)[ok]
    sample_rms = float(np.sqrt(np.mean(v * v)))

    # Integrate only adjacent valid observations, never bridge missing-data holes.
    dt = np.diff(t)
    pairs = ok[:-1] & ok[1:] & (dt > 0)
    covered = float(dt[pairs].sum())

    def integ(z):
        if not covered:
            return None
        return float(
            np.sum(.5 * (z[:-1][pairs] + z[1:][pairs]) * dt[pairs])
            / covered
        )

    mean = integ(y)
    ms = integ(y * y)
    imax = np.flatnonzero(ok)[np.argmax(v)]
    return {
        'valid_samples': int(ok.sum()),
        'sample_mean': float(v.mean()),
        'sample_rms': sample_rms,
        'sample_p95': float(np.percentile(v, 95)),
        'time_weighted_mean': mean,
        'time_weighted_rms': np.sqrt(ms) if ms is not None else None,
        'integration_coverage_s': covered,
        'min': float(v.min()),
        'max': float(v.max()),
        'max_at_task_s': float(t[imax]),
        'final_valid': float(v[-1]),
    }


def interp_pose(t, rt, X):
    p = np.column_stack([
        np.interp(t, rt, X[:, a, 3]) for a in range(3)
    ])
    r = Slerp(rt, Rotation.from_matrix(X[:, :3, :3]))(t)
    return p, r


def equal3d(ax, arrays):
    p = np.vstack(arrays)
    lo, hi = np.nanmin(p, axis=0), np.nanmax(p, axis=0)
    c, radius = (lo + hi) / 2, max(float(np.max(hi - lo)) * .55, .015)
    ax.set(
        xlim=(c[0] - radius, c[0] + radius),
        ylim=(c[1] - radius, c[1] + radius),
        zlim=(c[2] - radius, c[2] + radius),
    )
    ax.set_box_aspect((1, 1, 1))
    ax.set(
        xlabel='Base x [m]',
        ylabel='Base y [m]',
        zlabel='Base z [m]',
    )


class Model:
    """Minimal URDF serial-chain FK; only fixed/revolute/continuous supported."""

    def __init__(self, path, base, ee):
        root = ET.parse(path).getroot()
        bychild = {
            x.find('child').get('link'): x
            for x in root.findall('joint')
        }
        chain, cur = [], ee
        while cur != base:
            if cur not in bychild:
                raise ValueError(f'No URDF chain {base} -> {ee}')
            x = bychild[cur]
            chain.append(x)
            cur = x.find('parent').get('link')
        self.chain = []
        self.limits = {}
        for x in reversed(chain):
            typ, name = x.get('type'), x.get('name')
            if typ not in ('fixed', 'revolute', 'continuous'):
                raise ValueError(f'Unsupported URDF joint {typ}')
            o = x.find('origin')
            A = np.eye(4)
            if o is not None:
                A[:3, 3] = np.fromstring(o.get('xyz', '0 0 0'), sep=' ')
                A[:3, :3] = Rotation.from_euler(
                    'xyz',
                    np.fromstring(o.get('rpy', '0 0 0'), sep=' '),
                ).as_matrix()
            axis = x.find('axis')
            axis = np.fromstring(
                axis.get('xyz', '1 0 0') if axis is not None else '1 0 0',
                sep=' ',
            )
            axis /= np.linalg.norm(axis)
            if typ != 'fixed' and name not in J:
                raise ValueError(f'Unexpected active joint {name}')
            self.chain.append((name, typ, A, axis))
            lim = x.find('limit')
            if name in J and lim is not None:
                self.limits[name] = {
                    k: (
                        float(lim.get(k))
                        if lim.get(k) is not None
                        else np.nan
                    )
                    for k in ('lower', 'upper', 'velocity', 'effort')
                }
        if set(
            n for n, ty, _, _ in self.chain if ty != 'fixed'
        ) != set(J):
            raise ValueError(
                'Expected seven named robot joints in base-to-EE chain'
            )

    def fk(self, q):
        X = np.eye(4)
        pts = [X[:3, 3].copy()]
        origins = []
        axes = []
        for name, typ, A, axis in self.chain:
            X = X @ A
            if typ != 'fixed':
                origins.append(X[:3, 3].copy())
                axes.append(X[:3, :3] @ axis)
                R = np.eye(4)
                R[:3, :3] = Rotation.from_rotvec(
                    axis * q[J.index(name)]
                ).as_matrix()
                X = X @ R
            pts.append(X[:3, 3].copy())
        jac = np.vstack((
            np.array([
                np.cross(a, X[:3, 3] - o)
                for a, o in zip(axes, origins)
            ]).T,
            np.array(axes).T,
        ))
        return X, np.array(pts), jac


def main():
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument('--run-dir', required=True)
    ap.add_argument(
        '--plan-dir',
        required=True,
        help='Explicit: legacy manifest plan_dir can be incorrect',
    )
    ap.add_argument('--out', help='Default RUN/analysis')
    ap.add_argument(
        '--start', type=float, help='Inclusive task-time crop [s]'
    )
    ap.add_argument(
        '--end', type=float, help='Inclusive task-time crop [s]'
    )
    ap.add_argument(
        '--urdf',
        help='Default exported models/med14_runtime.urdf, if available',
    )
    ap.add_argument('--base-frame', default='lbr_link_0')
    ap.add_argument('--ee-frame', default='lbr_link_ee')
    ap.add_argument(
        '--length-scale',
        type=float,
        default=.35,
        help='Explicit angular Jacobian scaling length [m]',
    )
    ap.add_argument(
        '--model-step',
        type=int,
        default=10,
        help='Model diagnostics subsampling; default every 10 logged samples',
    )
    ap.add_argument(
        '--effort-limits',
        type=float,
        nargs=7,
        help=(
            'Verified controller effort limits A1..A7 [Nm]; '
            'no guessed defaults'
        ),
    )
    ap.add_argument('--gif', action='store_true')
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--animation-seconds', type=float, default=20)
    args = ap.parse_args()
    if (
        args.fps <= 0
        or args.model_step <= 0
        or args.length_scale <= 0
        or args.animation_seconds <= 0
    ):
        ap.error(
            'fps, model-step, length-scale and animation-seconds '
            'must be positive'
        )
    run = Path(args.run_dir).resolve()
    plan_dir = Path(args.plan_dir).resolve()
    out = Path(args.out).resolve() if args.out else run / 'analysis'
    out.mkdir(parents=True, exist_ok=True)
    manifest = read_json(run / 'manifest.json')
    plan = read_json(plan_dir / 'plan.json')
    report = read_json(run / 'baseline_report.json')
    warnings = []
    if not plan:
        raise ValueError('Missing or empty plan.json')
    if (
        manifest.get('design_id')
        and plan.get('design_id') != manifest['design_id']
    ):
        raise ValueError('Manifest and plan design IDs disagree')
    refpath = plan_dir / 'reference.npz'
    refhash = digest(refpath)
    expected = plan.get('generated', {}).get('reference_npz')
    if expected and expected != refhash:
        raise ValueError('Reference hash does not match plan.json')
    if not expected:
        warnings.append(
            'Plan does not provide a reference hash; '
            'provenance match is incomplete.'
        )
    csvpath = run / 'knee_task_baseline_log.csv'
    df = csv_read_columns(csvpath)
    if csv_nrows(df) < 2:
        raise ValueError('Need at least two CSV rows')
    t_all = csv_numeric(df, ['task_time_s'])[:, 0]
    if not np.isfinite(t_all).all() or np.any(np.diff(t_all) <= 0):
        raise ValueError(
            'Task timestamps must be finite and strictly increasing; '
            'inspect duplicates/resets before evaluation.'
        )
    keep = np.ones(len(t_all), dtype=bool)
    if args.start is not None:
        keep &= t_all >= args.start
    if args.end is not None:
        keep &= t_all <= args.end
    df = {key: values[keep] for key, values in df.items()}
    if csv_nrows(df) < 2:
        raise ValueError('Crop contains fewer than two rows')
    t = csv_numeric(df, ['task_time_s'])[:, 0]
    sim = csv_numeric(df, ['simulation_time_s'])[:, 0]
    if np.any(np.diff(sim) <= 0):
        warnings.append(
            'CSV simulation timestamps are not strictly increasing.'
        )
    phase = (
        df['phase_id'] if 'phase_id' in df else np.full(len(t), 'unknown')
    )
    segments = []
    starts = np.r_[0, np.flatnonzero(phase[1:] != phase[:-1]) + 1]
    stops = np.r_[starts[1:], len(t)]
    for a, b in zip(starts, stops):
        segments.append((int(a), int(b), str(phase[a])))
    with np.load(refpath, allow_pickle=False) as ar:
        ref = {k: ar[k].copy() for k in ar.files}
    rt = np.asarray(ref['time_ee_s'], float).reshape(-1)
    if np.any(np.diff(rt) <= 0):
        raise ValueError('Reference timestamps are not strictly increasing')
    if t[0] < rt[0] - 1e-8 or t[-1] > rt[-1] + 1e-8:
        raise ValueError(
            'CSV time outside reference bounds; '
            'refusing endpoint extrapolation'
        )
    tc = np.clip(t, rt[0], rt[-1])
    A = np.asarray(ref['A_X_ET'], float)
    p, r = pose(df, 'actual_ee')
    pr, rr = pose(df, 'reference_ee')
    pfk, rfk = pose(df, 'actual_tibia')
    pt, rtb = interp_pose(tc, rt, ref['X_BT_task'])

    # Two different recorded sources: controller pose and joint-FK tibia.
    pc = p + r.apply(A[:3, 3])
    rc = r * Rotation.from_matrix(A[:3, :3])
    ptr = pr + rr.apply(A[:3, 3])
    rtr = rr * Rotation.from_matrix(A[:3, :3])
    ep = (p - pr) * 1000
    er = (r * rr.inv()).as_rotvec() * 180 / np.pi
    et = (pfk - pt) * 1000
    ert = (rfk * rtb.inv()).as_rotvec() * 180 / np.pi
    ec = (pc - ptr) * 1000
    alignment = (pc - pfk) * 1000
    exp_p, exp_r = interp_pose(tc, rt, ref['X_BE_task'])
    published_schedule = (pr - exp_p) * 1000
    published_rot = np.degrees((rr * exp_r.inv()).magnitude())
    q = csv_numeric(df, J, coerce=True)

    def optional(cols):
        return (
            csv_numeric(df, cols, coerce=True)
            if set(cols) <= set(df)
            else np.full((csv_nrows(df), len(cols)), np.nan)
        )

    qd = optional([f'{j}_velocity' for j in J])
    qplan = optional([f'{j}_reference' for j in J])
    room = optional([f'{j}_room_rad' for j in J])
    tau = optional([f'commanded_torque_{i}' for i in range(1, 8)])
    ns = optional([f'secondary_torque_{i}' for i in range(1, 8)])
    metrics_series = {
        'ee_position_mm': np.linalg.norm(ep, axis=1),
        'ee_orientation_deg': np.linalg.norm(er, axis=1),
        'tibia_fk_position_mm': np.linalg.norm(et, axis=1),
        'tibia_fk_orientation_deg': np.linalg.norm(ert, axis=1),
        'tibia_controller_derived_mm': np.linalg.norm(ec, axis=1),
        'controller_vs_fk_tibia_mm': np.linalg.norm(alignment, axis=1),
        'published_vs_scheduled_ee_mm': np.linalg.norm(
            published_schedule, axis=1
        ),
        'published_vs_scheduled_orientation_deg': published_rot,
    }
    metrics = {k: stats(v, t) for k, v in metrics_series.items()}
    phase_rows = []
    for a, b, name in segments:
        row = {
            'phase': name,
            'start_s': t[a],
            'last_sample_s': t[b - 1],
            'samples': b - a,
        }
        for k, v in metrics_series.items():
            s = stats(v[a:b], t[a:b])
            row[k + '_rms'] = s.get('time_weighted_rms')
            row[k + '_max'] = s.get('max')
        phase_rows.append(row)
    phase_table = {
        k: np.asarray([row.get(k, np.nan) for row in phase_rows])
        for k in phase_rows[0]
    }
    csv_write_records(out / 'phase_metrics.csv', phase_rows)
    csv_write_columns(
        out / 'sample_metrics.csv',
        {'task_time_s': t, 'phase': phase, **metrics_series},
    )
    events = []
    if (run / 'events.jsonl').is_file():
        for line in (run / 'events.jsonl').read_text().splitlines():
            if line.strip():
                events.append(json.loads(line))
    flags = Counter()
    if 'fault_flags' in df:
        for raw in df['fault_flags']:
            flags.update(
                x.strip()
                for x in str(raw).split(';')
                if x.strip() and x.strip().lower() not in ('nan', 'none')
            )
    dt = np.diff(t)
    timing = {
        'window_start_s': t[0],
        'window_end_s': t[-1],
        'window_duration_s': t[-1] - t[0],
        'samples': len(t),
        'observed_samples_per_task_second': (len(t) - 1) / (t[-1] - t[0]),
        'median_interval_ms': np.median(dt) * 1000,
        'p95_interval_ms': np.percentile(dt, 95) * 1000,
        'max_interval_ms': dt.max() * 1000,
        'max_interval_after_task_s': t[np.argmax(dt)],
        'requested_duration_s': manifest.get('duration_s'),
        'full_csv_end_s': t_all[-1],
        'full_csv_start_s': t_all[0],
    }
    figures = []

    def save(fig, name, title, caption):
        fig.suptitle(title, fontsize=16)
        fig.savefig(out / (name + '.png'), bbox_inches='tight')
        plt.close(fig)
        figures.append((name + '.png', title, caption))

    def timeaxes(ax):
        ax.set_xlabel('Task time [s]')
        ax.set_xlim(t[0], t[-1])
        ax.xaxis.set_major_locator(MaxNLocator(7))
        fmt = ScalarFormatter(useOffset=False)
        fmt.set_scientific(False)
        ax.yaxis.set_major_formatter(fmt)

    def tracking(name, actual, desired, errors, rot, title):
        fig, axs = plt.subplots(
            3, 2, figsize=(13, 10), layout='constrained'
        )
        for k, axis in enumerate('xyz'):
            axs[k, 0].plot(
                t,
                desired[:, k],
                ls='--',
                color=COLORS[0],
                label='Reference',
            )
            axs[k, 0].plot(
                t, actual[:, k], color=COLORS[1], label='Actual'
            )
            axs[k, 0].set(
                title=f'Base {axis}: position',
                ylabel='Position [m]',
            )
            axs[k, 0].legend(loc='best')
            axs[k, 1].plot(
                t,
                errors[:, k],
                color=COLORS[k],
                label=f'Actual minus reference: {axis}',
            )
            axs[k, 1].axhline(0, color='black', lw=.6)
            axs[k, 1].set(
                title=f'Base {axis}: signed error',
                ylabel='Error [mm]',
            )
            axs[k, 1].legend()
        for ax in axs.flat:
            timeaxes(ax)
        save(
            fig,
            name,
            title,
            'Position components use base-frame coordinates. '
            'All raw logged samples are retained; no smoothing.',
        )

    tracking(
        '01_ee_components',
        p,
        pr,
        ep,
        er,
        'End-effector position tracking | '
        'commanded reference vs controller pose',
    )
    tracking(
        '02_tibia_components',
        pfk,
        pt,
        et,
        ert,
        'Tibia-origin tracking | '
        'scheduled reference vs joint-FK estimate',
    )
    fig, axs = plt.subplots(3, 1, figsize=(13, 10), layout='constrained')
    for ax, key, label in zip(
        axs,
        [
            'ee_position_mm',
            'ee_orientation_deg',
            'tibia_fk_position_mm',
        ],
        [
            'EE position error [mm]',
            'EE orientation error [deg]',
            'Tibia-origin error [mm]',
        ],
    ):
        v = metrics_series[key]
        s = metrics[key]
        ax.plot(t, v, label=label)
        i = np.argmax(v)
        ax.scatter(t[i], v[i], color=COLORS[1], zorder=3)
        ax.annotate(
            f'Max {v[i]:.3f} at {t[i]:.2f} s',
            xy=(t[i], v[i]),
            xytext=(12, 8),
            textcoords='offset points',
            fontsize=9,
        )
        ax.set(title=label, ylabel=label)
        ax.legend(
            title=f"Time-weighted RMS: {s['time_weighted_rms']:.3f}"
        )
        timeaxes(ax)
    save(
        fig,
        '03_tracking_summary',
        'Tracking error magnitudes and worst instants',
        'No acceptance limits are invented. '
        'Reported peaks are from raw samples, not fitted curves.',
    )
    fig, axs = plt.subplots(2, 1, figsize=(13, 8), layout='constrained')
    for k, a in enumerate('xyz'):
        axs[0].plot(t, er[:, k], label=a)
        axs[1].plot(t, ert[:, k], label=a)
    for ax, title in zip(
        axs,
        [
            'EE rotation-error vector (base coordinates)',
            'Tibia rotation-error vector (base coordinates)',
        ],
    ):
        ax.set(
            title=title,
            ylabel='Rotation-vector component [deg]',
        )
        ax.legend(ncol=3)
        timeaxes(ax)
    save(
        fig,
        '04_orientation',
        'Orientation tracking without Euler-angle ambiguity',
        'Vector = log(R_actual R_reference^-1), expressed in base '
        'coordinates; vector norm is geodesic orientation error.',
    )

    # Error distribution: do not mix units or time axes with categorical axes.
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.8), layout='constrained')
    for ax, key, unit in zip(
        axs,
        [
            'ee_position_mm',
            'ee_orientation_deg',
            'tibia_fk_position_mm',
        ],
        ['mm', 'deg', 'mm'],
    ):
        v = np.sort(metrics_series[key])
        ax.plot(
            v,
            100 * np.arange(1, len(v) + 1) / len(v),
            label='Empirical cumulative distribution',
        )
        ax.set(
            title=key.replace('_', ' '),
            xlabel=f'Error [{unit}]',
            ylabel='Logged samples at or below error [%]',
            ylim=(0, 101),
        )
        ax.legend(fontsize=8)
    save(
        fig,
        '05_error_distributions',
        'Tracking-error distributions',
        'Sample-weighted empirical distributions; '
        'time-weighted RMS is reported separately. '
        'Sampling density is not uniform.',
    )

    # Chronological horizontal phase bars, separate axes and units.
    fig, axs = plt.subplots(
        1, 3, figsize=(18, max(7, len(segments) * .32)),
        layout='constrained',
    )
    labels = [
        f'{i + 1:02d}  {n.replace("_", " ")}  '
        f'[{t[a]:.0f}-{t[b - 1]:.0f}s]'
        for i, (a, b, n) in enumerate(segments)
    ]
    for k, (ax, key, unit) in enumerate(
        zip(
            axs,
            [
                'ee_position_mm',
                'ee_orientation_deg',
                'tibia_fk_position_mm',
            ],
            ['mm', 'deg', 'mm'],
        )
    ):
        y = np.arange(len(segments))
        rms = phase_table[key + '_rms']
        peak = phase_table[key + '_max']
        ax.barh(
            y,
            rms,
            label='Time-weighted RMS',
            color=COLORS[k],
            height=.65,
        )
        ax.scatter(
            peak, y, marker='|', color='black', label='Maximum', zorder=3
        )
        ax.set_yticks(y, labels if k == 0 else [''] * len(y))
        ax.invert_yaxis()
        ax.set(
            title=key.replace('_', ' '),
            xlabel=f'Error [{unit}]',
        )
        ax.legend(loc='lower right')
    save(
        fig,
        '06_phase_comparison',
        'Phase-by-phase tracking | chronological order',
        'Each row is a contiguous recorded phase. '
        'No shared categorical/time axes; '
        'transition phases remain separate.',
    )
    fig, ax = plt.subplots(figsize=(14, 3.5), layout='constrained')
    phase_kind = []
    for a, b, n in segments:
        transfer = n.startswith('transfer')
        color = COLORS[1] if transfer else COLORS[0]
        end = t[b] if b < len(t) else t[-1]
        ax.broken_barh([(t[a], end - t[a])], (0, 1), facecolors=color)
        ax.text(
            (t[a] + end) / 2,
            .5,
            str(len(phase_kind) + 1),
            ha='center',
            va='center',
            color='white',
            fontsize=8,
        )
        phase_kind.append(n)
    ax.set(
        yticks=[],
        title='Phase numbers map to the phase-comparison chart',
    )
    timeaxes(ax)
    from matplotlib.patches import Patch

    ax.legend(
        handles=[
            Patch(color=COLORS[0], label='Assessment / other'),
            Patch(color=COLORS[1], label='Transfer'),
        ],
        loc='upper center',
        bbox_to_anchor=(.5, -.3),
        ncol=2,
    )
    save(
        fig,
        '07_phase_timeline',
        'Task chronology',
        'Intervals are inferred from logged phase transitions; '
        'exact boundary times lie between adjacent samples.',
    )

    def jointplot(
        name, values, ylabel, title, other=None, limits=None, zero=False
    ):
        fig, axs = plt.subplots(
            4, 2, figsize=(14, 12), layout='constrained'
        )
        for j, ax in enumerate(axs.flat[:7]):
            finite = np.isfinite(values[:, j])
            if finite.any():
                ax.plot(
                    t, values[:, j], color=COLORS[j], label='Recorded'
                )
            else:
                ax.text(
                    .5,
                    .5,
                    'Not recorded / no finite samples',
                    transform=ax.transAxes,
                    ha='center',
                )
            if other is not None:
                ax.plot(
                    t,
                    other[:, j],
                    '--',
                    color='black',
                    alpha=.7,
                    label='Optimizer posture (not CIC setpoint)',
                )
            if limits is not None:
                for lim in limits[j]:
                    if np.isfinite(lim):
                        ax.axhline(
                            lim,
                            ls=':',
                            color='crimson',
                            label='Model / supplied limit',
                        )
            if zero:
                ax.axhline(0, lw=.7, color='black')
            ax.set(title=f'A{j + 1}', ylabel=ylabel)
            timeaxes(ax)
            if finite.any():
                ax.legend(fontsize=8)
            if finite.any() and np.ptp(values[finite, j]) < 1e-4:
                c = float(np.median(values[finite, j]))
                ax.set_ylim(c - .05, c + .05)
                ax.text(
                    .02,
                    .05,
                    'Effectively constant',
                    transform=ax.transAxes,
                    fontsize=9,
                )
        axs.flat[7].axis('off')
        axs.flat[7].text(
            0,
            .8,
            textwrap.fill(title, 45)
            + '\n\nSeparate plots avoid double y-axes.\n'
            'No smoothing or automatic baseline subtraction.',
            transform=axs.flat[7].transAxes,
            va='top',
        )
        save(
            fig,
            name,
            title,
            'Seven joints, readable 4 x 2 layout. '
            'Each panel has its own explicit units and legend.',
        )

    model = None
    urdf = (
        Path(args.urdf)
        if args.urdf
        else plan_dir / 'models' / 'med14_runtime.urdf'
    )
    if urdf.is_file():
        try:
            model = Model(urdf, args.base_frame, args.ee_frame)
        except Exception as exc:
            warnings.append(f'Model diagnostics skipped: {exc}')
    else:
        warnings.append(
            'No exported URDF found: '
            'model-based diagnostics and joint-limit overlays unavailable.'
        )
    lower = upper = vel = eff = None
    if model:
        lower = np.array([
            model.limits.get(j, {}).get('lower', np.nan) for j in J
        ])
        upper = np.array([
            model.limits.get(j, {}).get('upper', np.nan) for j in J
        ])
        vel = np.array([
            model.limits.get(j, {}).get('velocity', np.nan) for j in J
        ])
        eff = np.array([
            model.limits.get(j, {}).get('effort', np.nan) for j in J
        ])
    jointplot(
        '08_joint_positions',
        np.degrees(q),
        'Position [deg]',
        'Executed posture vs optimizer posture | '
        'Cartesian control does not command q_ref',
        np.degrees(qplan),
        (
            np.column_stack((np.degrees(lower), np.degrees(upper)))
            if model
            else None
        ),
    )
    jointplot(
        '09_joint_velocities',
        qd,
        'Velocity [rad/s]',
        'Recorded joint velocities',
        limits=(
            np.column_stack((-vel, vel)) if model else None
        ),
    )
    jointplot(
        '10_joint_room',
        np.degrees(room),
        'Nearest-limit room [deg]',
        'Recorded signed joint-limit margins | '
        'negative means outside logged model limit',
        zero=True,
    )
    jointplot(
        '11_commanded_torque',
        tau,
        'Commanded torque [Nm]',
        'Commanded torque | '
        'not measured joint effort or external knee load',
        zero=True,
    )
    jointplot(
        '12_secondary_torque',
        ns,
        'Secondary torque [Nm]',
        'Recorded secondary / null-space torque',
        zero=True,
    )
    jointplot(
        '13_posture_deviation',
        np.degrees(q - qplan),
        'Actual minus optimizer [deg]',
        'Redundancy evolution | '
        'posture deviation is not Cartesian tracking failure',
        zero=True,
    )
    supplied = np.array(args.effort_limits) if args.effort_limits else None
    if supplied is not None and (
        not np.isfinite(supplied).all() or np.any(supplied <= 0)
    ):
        raise ValueError('Effort limits must be finite and positive')
    utilization_limits = supplied if supplied is not None else eff
    if utilization_limits is not None:
        valid_limits = np.isfinite(utilization_limits) & (
            utilization_limits > 0
        )
        util = np.full_like(tau, np.nan)
        util[:, valid_limits] = (
            100
            * np.abs(tau[:, valid_limits])
            / utilization_limits[valid_limits]
        )
        jointplot(
            '14_torque_utilization',
            util,
            'Absolute torque / limit [%]',
            'Torque utilization | '
            + (
                'user-supplied controller limits'
                if supplied is not None
                else 'URDF nominal effort limits; '
                'not verified controller clipping'
            ),
            limits=np.tile([100.], (7, 1)),
        )
    joint_rows = []
    for j in range(7):
        row = {'joint': J[j]}
        for key, vals in [
            ('position_deg', np.degrees(q[:, j])),
            ('velocity_abs_rad_s', np.abs(qd[:, j])),
            ('margin_deg', np.degrees(room[:, j])),
            ('command_abs_Nm', np.abs(tau[:, j])),
            ('secondary_abs_Nm', np.abs(ns[:, j])),
            (
                'posture_deviation_abs_deg',
                np.abs(np.degrees(q[:, j] - qplan[:, j])),
            ),
        ]:
            row.update({
                key + '_' + k: v
                for k, v in stats(vals, t).items()
                if not isinstance(v, dict)
            })
        joint_rows.append(row)
    csv_write_records(out / 'joint_metrics.csv', joint_rows)
    fig, axs = plt.subplots(3, 1, figsize=(13, 9), layout='constrained')
    for ax, arr, title in zip(
        axs,
        [
            metrics_series['tibia_fk_position_mm'],
            metrics_series['tibia_controller_derived_mm'],
            metrics_series['controller_vs_fk_tibia_mm'],
        ],
        [
            'Scheduled tibia vs joint-FK tibia',
            'Command-derived tibia vs controller-derived tibia',
            'Controller-derived tibia vs joint-FK tibia (consistency)',
        ],
    ):
        ax.plot(t, arr, label=title)
        ax.set(title=title, ylabel='Distance [mm]')
        ax.legend()
        timeaxes(ax)
    save(
        fig,
        '15_pose_source_consistency',
        'Tibia evaluation: separate tracking from pose-source consistency',
        'The runner records EE pose from CIC, but tibia pose from FK of a '
        'later joint sample. The difference is not automatically physical '
        'tibia tracking error.',
    )
    fig, axs = plt.subplots(2, 1, figsize=(13, 7), layout='constrained')
    axs[0].plot(
        t,
        np.linalg.norm(published_schedule, axis=1),
        label='Published EE vs interpolated exported schedule',
    )
    axs[0].set(ylabel='Position discrepancy [mm]')
    axs[0].legend()
    axs[1].plot(
        t,
        published_rot,
        label='Published orientation vs interpolated exported schedule',
    )
    axs[1].set(ylabel='Orientation discrepancy [deg]')
    axs[1].legend()
    for ax in axs:
        timeaxes(ax)
    save(
        fig,
        '16_reference_schedule_consistency',
        'Was the published task consistent with the exported schedule?',
        'Small differences can result from nearest-index reference '
        'publication versus continuous interpolation. Large differences '
        'require checking rate/index mapping and plan identity.',
    )
    fig, axs = plt.subplots(2, 1, figsize=(13, 7), layout='constrained')
    axs[0].plot(
        t[1:],
        dt * 1000,
        label='Task-time spacing between logged rows',
    )
    axs[0].set(ylabel='Interval [ms]')
    axs[0].legend()
    timeaxes(axs[0])
    axs[1].hist(
        dt * 1000, bins=60, color=COLORS[0], label='Logged intervals'
    )
    axs[1].set(xlabel='Interval [ms]', ylabel='Count')
    axs[1].legend()
    save(
        fig,
        '17_sampling',
        'Logging cadence | not a controller-loop timing measurement',
        'CSV rows are assembled sequentially, not synchronized telemetry. '
        'Lower effective logging rate does not prove a slow real-time '
        'control loop. Reference age intentionally omitted.',
    )

    # Task-specific coordinates without assuming an unverified anatomical Euler sequence.
    if 'X_BF' in ref:
        F = np.asarray(ref['X_BF'], float)
        Rf = Rotation.from_matrix(F[:3, :3])
        errF = Rf.inv().apply((pfk - pt) * 1000)
        rel = rtb.inv() * rfk
        rv = rel.as_rotvec() * 180 / np.pi
        fig, axs = plt.subplots(2, 1, figsize=(13, 8), layout='constrained')
        for k, a in enumerate('xyz'):
            axs[0].plot(t, errF[:, k], label=f'Femur {a}')
            axs[1].plot(t, rv[:, k], label=f'Reference tibia {a}')
        axs[0].set(
            title='Tibia-origin position error in fixed femur coordinates',
            ylabel='Error [mm]',
        )
        axs[1].set(
            title='Orientation-error vector in reference tibia coordinates',
            ylabel='Error [deg]',
        )
        for ax in axs:
            ax.legend(ncol=3)
            timeaxes(ax)
        save(
            fig,
            '18_task_frame_errors',
            'Knee-task coordinates | no invented anatomical angle convention',
            'Tibia +x is the model long axis. Reference-tibia x '
            'rotation-vector component is a local axial-error diagnostic, '
            'not a validated clinical internal/external rotation angle.',
        )

    # Geometry with equal metric scaling and readable 2D projections.
    for tag, a, b, title in [
        ('ee', p, pr, 'End effector'),
        ('tibia', pfk, pt, 'Tibia origin'),
    ]:
        fig = plt.figure(figsize=(11, 9), layout='constrained')
        ax = fig.add_subplot(projection='3d')
        ax.plot(*b.T, '--', label='Reference', color=COLORS[0])
        ax.plot(*a.T, label='Actual', color=COLORS[1])
        ax.scatter(*a[0], marker='o', s=40, label='Actual start')
        ax.scatter(*a[-1], marker='X', s=50, label='Actual end')
        equal3d(ax, [a, b])
        ax.legend(loc='upper left')
        save(
            fig,
            f'19_{tag}_3d',
            title + ' trajectory | equal metric axis scale',
            'Equal axis scale prevents visual exaggeration of small '
            'coordinate excursions. Use component/error figures for '
            'millimetre detail.',
        )
        fig, axs = plt.subplots(
            1, 3, figsize=(15, 5), layout='constrained'
        )
        for ax, (i, jj) in zip(axs, [(0, 1), (0, 2), (1, 2)]):
            ax.plot(b[:, i], b[:, jj], '--', label='Reference')
            ax.plot(a[:, i], a[:, jj], label='Actual')
            ax.set(
                xlabel=f'Base {"xyz"[i]} [m]',
                ylabel=f'Base {"xyz"[jj]} [m]',
                title=f'{"xyz"[i]}-{"xyz"[jj]} projection',
            )
            ax.set_aspect('equal', adjustable='datalim')
            ax.legend()
        save(
            fig,
            f'20_{tag}_projections',
            title + ' | orthogonal projections',
            'Equal aspect in each projection. No perspective ambiguity.',
        )
    model_summary = {}
    if model and np.isfinite(q).all():
        ids = np.unique(
            np.r_[np.arange(0, len(t), args.model_step), len(t) - 1]
        )
        fk = []
        sigma = []
        cond = []
        manip = []
        axeserr = []
        for i in ids:
            X, _, jac = model.fk(q[i])
            fk.append(X)
            js = jac.copy()
            js[3:] *= args.length_scale
            sv = np.linalg.svd(js, compute_uv=False)
            sigma.append(sv[-1])
            cond.append(
                sv[0] / sv[-1] if sv[-1] > 1e-12 else np.nan
            )
            manip.append(
                np.prod(np.linalg.svd(jac[:3], compute_uv=False))
            )
        fk = np.array(fk)
        mt = t[ids]
        csv_write_columns(
            out / 'model_metrics.csv',
            {
                'task_time_s': mt,
                'sigma_min_scaled_m': sigma,
                'condition_scaled': cond,
                'translational_manipulability_m3': manip,
            },
        )
        fig, axs = plt.subplots(3, 1, figsize=(13, 9), layout='constrained')
        for ax, v, title, unit in zip(
            axs,
            [sigma, cond, manip],
            [
                'Scaled Jacobian minimum singular value',
                'Scaled Jacobian condition number',
                'Unweighted translational manipulability',
            ],
            ['m', 'dimensionless', 'm^3'],
        ):
            ax.plot(mt, v, label='Recomputed along measured q')
            ax.set(title=title, ylabel=unit)
            ax.legend()
            timeaxes(ax)
        save(
            fig,
            '21_model_kinematics',
            'Model-derived kinematic diagnostics | angular length scale '
            + str(args.length_scale)
            + ' m',
            'Geometric Jacobian at selected EE, computed from exported '
            'URDF. These are not controller telemetry, force capacity, '
            'collision checks, or clinical safety metrics.',
        )
        discrepancy = 1000 * np.linalg.norm(
            fk[:, :3, 3] - p[ids], axis=1
        )
        model_summary = {
            'urdf': str(urdf),
            'sha256': digest(urdf),
            'base_frame': args.base_frame,
            'ee_frame': args.ee_frame,
            'length_scale_m': args.length_scale,
            'subsample_step': args.model_step,
            'minimum_scaled_singular_value_m': float(np.min(sigma)),
            'recomputed_fk_vs_controller_pose_mm': stats(discrepancy, mt),
        }

        # Representative configurations: use complete finite rows only.
        finite_room = np.isfinite(room).all(axis=1)
        examples = [
            (
                'Worst EE error',
                int(np.argmax(metrics_series['ee_position_mm'])),
            ),
            (
                'Worst tibia error',
                int(np.argmax(metrics_series['tibia_fk_position_mm'])),
            ),
        ]
        if finite_room.any():
            examples.append(
                (
                    'Smallest logged joint margin',
                    int(
                        np.nanargmin(
                            np.where(
                                finite_room, room.min(axis=1), np.nan
                            )
                        )
                    ),
                )
            )
        if np.isfinite(tau).all(axis=1).any():
            examples.append(
                (
                    'Largest commanded torque norm',
                    int(np.nanargmax(np.linalg.norm(tau, axis=1))),
                )
            )
        fig = plt.figure(figsize=(14, 11), layout='constrained')
        allpts = []
        axes = []
        for k, (title, i) in enumerate(examples[:4]):
            ax = fig.add_subplot(2, 2, k + 1, projection='3d')
            X, pts, _ = model.fk(q[i])
            allpts.append(pts)
            axes.append(ax)
            ax.plot(
                *pts.T,
                'o-',
                label='Measured-q skeleton',
                color=COLORS[0],
            )
            if np.isfinite(qplan[i]).all():
                _, pp, _ = model.fk(qplan[i])
                ax.plot(
                    *pp.T,
                    '--',
                    label='Optimizer skeleton',
                    color=COLORS[1],
                )
                allpts.append(pp)
            ax.scatter(
                *pfk[i], label='Tibia origin', s=40, color=COLORS[2]
            )
            allpts.append(pfk[i:i + 1])
            ax.set_title(
                f'{title}\nt={t[i]:.2f} s | {phase[i]}', fontsize=10
            )
            ax.legend(fontsize=8)
        for ax in axes:
            equal3d(ax, allpts)
        save(
            fig,
            '22_representative_postures',
            'Representative robot configurations | kinematic skeletons',
            'No collision geometry or robot mesh is rendered. '
            'Optimizer posture is a comparison, not the commanded posture.',
        )
    else:
        warnings.append(
            'Model-based kinematics unavailable or joint positions '
            'nonfinite; no singularity/capability claims made.'
        )
    if (
        np.isfinite(ns).any()
        and np.nanmax(np.abs(ns)) > 1e-5
        and manifest.get('secondary_control') == 'off'
    ):
        warnings.append(
            'Nonzero secondary torque recorded although manifest says '
            'secondary control off; inspect telemetry/configuration.'
        )
    if np.isfinite(q).all() and np.ptp(q[:, 6]) < 1e-6:
        warnings.append(
            'A7 is effectively constant in the logged joint state. '
            'Inspect joint state/model/controller configuration; '
            'constancy alone does not identify the cause.'
        )
    warnings += [
        'Controller profiles are recorded manifest settings, '
        'not a complete live parameter dump.',
        'CSV does not include synchronized source timestamps for every '
        'signal; pose/joint/torque rows are not guaranteed simultaneous.',
        'No measured external knee wrench, contact force, collision '
        'clearance, or projector leakage is available in this CSV.',
        'Only replay is sampled in the runner CSV. Homing and holds cannot '
        'receive full time-series tracking evaluation.',
        'No automatically inferred pass/fail or clinical safety judgement '
        'is made. Gravity compensation remains outside this evaluation.',
    ]
    fig, axs = plt.subplots(3, 1, figsize=(13, 9), layout='constrained')
    orientation_lever = (
        r.apply(A[:3, 3]) - rr.apply(A[:3, 3])
    ) * 1000
    axs[0].plot(
        t, np.linalg.norm(ep, axis=1), label='EE translation contribution'
    )
    axs[0].plot(
        t,
        np.linalg.norm(orientation_lever, axis=1),
        label='Attachment lever-arm orientation contribution',
    )
    axs[0].plot(
        t,
        np.linalg.norm(ec, axis=1),
        color='black',
        label='Resulting controller-derived tibia displacement',
    )
    axs[0].set(
        title='Exact rigid-attachment displacement decomposition',
        ylabel='Contribution norm [mm]',
    )
    axs[0].legend()
    for k, a in enumerate('xyz'):
        axs[1].plot(t, orientation_lever[:, k], label=f'Base {a}')
    axs[1].set(
        title='Orientation-induced tibia-origin displacement components',
        ylabel='Displacement [mm]',
    )
    axs[1].legend(ncol=3)
    residual = ec - ep - orientation_lever
    axs[2].plot(
        t,
        np.linalg.norm(residual, axis=1),
        label='Rigid-transform identity residual',
    )
    axs[2].set(
        title='Internal consistency check (should be numerical roundoff)',
        ylabel='Residual [mm]',
    )
    axs[2].legend()
    for ax in axs:
        timeaxes(ax)
    save(
        fig,
        '23_attachment_error_amplification',
        'Why tibia error can exceed EE translation error',
        'Exact decomposition for the same controller pose source: '
        'e_tibia = e_EE + (R_actual - R_reference) a. '
        'Contribution norms do not add; vectors can reinforce or cancel. '
        'No clinical load inference.',
    )
    fig, axs = plt.subplots(2, 1, figsize=(13, 7), layout='constrained')
    for ax, arr, title in zip(
        axs,
        [tau, ns],
        ['Commanded torque vector norm', 'Secondary torque vector norm'],
    ):
        valid = np.isfinite(arr).all(axis=1)
        value = np.full(len(t), np.nan)
        value[valid] = np.linalg.norm(arr[valid], axis=1)
        ax.plot(t, value, label=title)
        ax.set(title=title, ylabel='Vector norm [Nm]')
        ax.legend()
        timeaxes(ax)
    save(
        fig,
        '24_torque_norms',
        'Control effort overview | recorded commanded signals',
        'Norms combine the seven recorded components. These are not '
        'patient knee moments, mechanical work, or measured actuator energy.',
    )
    for key, tag in [
        ('ee_position_mm', 'ee'),
        ('tibia_fk_position_mm', 'tibia'),
    ]:
        i = int(np.argmax(metrics_series[key]))
        mask = np.abs(t - t[i]) <= 8
        fig, axs = plt.subplots(
            2, 1, figsize=(13, 7), layout='constrained'
        )
        axs[0].plot(
            t[mask],
            metrics_series[key][mask],
            label=key.replace('_', ' '),
        )
        axs[0].axvline(
            t[i], color=COLORS[1], ls='--', label=f'Peak {t[i]:.3f} s'
        )
        axs[0].set(
            ylabel='Error [mm]',
            title=f'Worst observed phase: {phase[i]}',
        )
        axs[0].legend()
        axs[1].plot(
            t[mask],
            metrics_series['ee_orientation_deg'][mask],
            label='EE orientation error',
        )
        axs[1].set(ylabel='Error [deg]')
        axs[1].legend()
        for ax in axs:
            ax.set_xlabel('Task time [s]')
            ax.xaxis.set_major_locator(MaxNLocator(7))
        save(
            fig,
            f'25_{tag}_worst_window',
            f'Worst {tag.upper()} position-error event | +/-8 s window',
            'Raw samples near the peak; '
            'plotted coincidence does not establish a causal diagnosis.',
        )

    # Optional animation with fixed bounds, visible first frame, explicit playback scaling.
    if args.gif:
        from matplotlib.animation import FuncAnimation, PillowWriter

        n = max(2, int(args.animation_seconds * args.fps))
        targets = np.linspace(t[0], t[-1], n)
        ids = np.searchsorted(t, targets).clip(0, len(t) - 1)
        fig = plt.figure(figsize=(10, 8), layout='constrained')
        ax = fig.add_subplot(projection='3d')
        equal3d(ax, [pr, p, pt, pfk])
        ax.view_init(elev=24, azim=-58)
        ax.plot(
            *pr.T, '--', alpha=.35, label='EE reference', color=COLORS[0]
        )
        ax.plot(
            *pt.T, '--', alpha=.35, label='Tibia reference', color=COLORS[2]
        )
        l1, = ax.plot([], [], [], label='EE actual', color=COLORS[1])
        l2, = ax.plot(
            [], [], [], label='Tibia actual (FK)', color=COLORS[3]
        )
        ax.legend(loc='upper left')
        dot, = ax.plot([], [], [], 'o', color=COLORS[1])
        title = ax.set_title('')

        def update(k):
            i = ids[k]
            end = i + 1
            for line, arr in [(l1, p), (l2, pfk)]:
                line.set_data_3d(
                    arr[:end, 0], arr[:end, 1], arr[:end, 2]
                )
            dot.set_data_3d([p[i, 0]], [p[i, 1]], [p[i, 2]])
            title.set_text(
                f'Task {t[i]:.2f} s | {phase[i]}\n'
                f'EE {metrics_series["ee_position_mm"][i]:.2f} mm | '
                f'playback '
                f'{(t[-1] - t[0]) / args.animation_seconds:.1f}x'
            )
            return l1, l2, dot, title

        FuncAnimation(
            fig, update, frames=n, interval=1000 / args.fps
        ).save(
            out / 'motion.gif',
            writer=PillowWriter(fps=args.fps),
            dpi=90,
        )
        plt.close(fig)

    # Source-grounded metadata, no fallback to current script constants.
    inputs = {
        str(pth): digest(pth)
        for pth in [
            csvpath,
            refpath,
            plan_dir / 'plan.json',
            run / 'manifest.json',
        ]
        if pth.is_file()
    }
    summary = {
        'schema': 'knee_single_run_analysis_',
        'generated_utc': datetime.now(timezone.utc).isoformat(),
        'run_dir': str(run),
        'plan_dir': str(plan_dir),
        'inputs_sha256': inputs,
        'reference_hash_verified': bool(expected),
        'status_from_runner_report': report.get('status'),
        'plan': plan,
        'recorded_run_manifest': manifest,
        'initialization_result': read_json(
            run / 'initialization_result.json'
        ),
        'events': events,
        'time': timing,
        'metrics': metrics,
        'fault_flag_sample_counts': dict(flags),
        'joint_metrics': joint_rows,
        'model': model_summary,
        'effort_limit_source': (
            'user supplied controller limits'
            if supplied is not None
            else (
                'exported URDF nominal effort'
                if eff is not None
                else 'unavailable'
            )
        ),
        'effort_limits_Nm': utilization_limits,
        'limitations_and_warnings': warnings,
        'statistical_conventions': {
            'primary_rms': (
                'time-integrated trapezoidal RMS over adjacent finite '
                'observations'
            ),
            'legacy_comparison': (
                'sample_rms is retained for comparison with v1'
            ),
            'orientation': (
                'SO(3) geodesic error, '
                'no quaternion-component interpolation'
            ),
            'tibia_reference': (
                'linear translation + SLERP at logged task_time_s; '
                'no extrapolation'
            ),
        },
        'figures': [x[0] for x in figures],
    }
    (out / 'run_summary_v2.json').write_text(
        json.dumps(clean(summary), indent=2, allow_nan=False) + '\n'
    )

    def f(v):
        return 'unavailable' if v is None else f'{v:.3f}'

    lines = [
        '# Single-run evaluation',
        f'Run: {run.name}',
        f'Task: {plan.get("task_id", "unknown")}',
        f'Design: {plan.get("design_id", "unknown")}',
        (
            f'Selected optimizer path: '
            f'{plan.get("selected_path", "not recorded")}'
        ),
        (
            f'Window: {t[0]:.3f} to {t[-1]:.3f} task seconds; '
            f'{len(t)} rows.'
        ),
        '',
        '## Tracking (sample RMS / time-weighted RMS / maximum)',
        '',
    ]
    for k, s in metrics.items():
        lines.append(
            f'- {k}: {f(s.get("sample_rms"))} / '
            f'{f(s.get("time_weighted_rms"))} / {f(s.get("max"))}; '
            f'peak at {f(s.get("max_at_task_s"))} s'
        )
    lines += [
        '',
        '## Recorded controller settings',
        '```json',
        json.dumps(manifest.get('jic_profile', {}), indent=2),
        json.dumps(manifest.get('cic_profile', {}), indent=2),
        '```',
        'Settings absent from the manifest are unknown; '
        'they are not backfilled from current runner constants.',
        '',
        '## Limitations and findings',
    ] + ['- ' + w for w in warnings]
    (out / 'report.md').write_text('\n'.join(lines) + '\n')

    esc = lambda x: html.escape(str(x))
    body = [
        (
            '<!doctype html><html><head><meta charset="utf-8">'
            '<title>Knee run evaluation</title><style>'
            'body{font:16px system-ui;max-width:1450px;margin:35px auto;'
            'padding:0 25px;color:#17212b}'
            'img{width:100%;height:auto}'
            'section{margin:45px 0;border-top:1px solid #ccc;'
            'padding-top:20px}'
            'pre{white-space:pre-wrap;background:#f3f5f7;padding:18px}'
            'table{border-collapse:collapse}'
            'td,th{padding:9px;border:1px solid #ddd}'
            'p{line-height:1.5}'
            '</style></head><body>'
        ),
        '<h1>Single-run knee-task evaluation</h1>',
        (
            '<p>Offline evaluation only. No robot commands. All distances '
            'are in the named coordinate frame; no clinical acceptance '
            'criteria are assumed.</p>'
        ),
        '<pre>' + esc('\n'.join(lines)) + '</pre>',
        '<h2>Figure index</h2><ul>',
    ]
    body += [
        f'<li><a href="#fig{i}">{esc(title)}</a></li>'
        for i, (_, title, _) in enumerate(figures)
    ]
    body += ['</ul>']
    for i, (name, title, caption) in enumerate(figures):
        encoded = base64.b64encode((out / name).read_bytes()).decode()
        body += [
            (
                f'<section id="fig{i}"><h2>{esc(title)}</h2>'
                f'<p>{esc(caption)}</p>'
                f'<img alt="{esc(title)}" '
                f'src="data:image/png;base64,{encoded}"></section>'
            )
        ]
    if args.gif:
        encoded = base64.b64encode(
            (out / 'motion.gif').read_bytes()
        ).decode()
        body += [
            (
                '<section><h2>Motion playback</h2>'
                f'<img src="data:image/gif;base64,{encoded}" '
                'alt="Motion playback"></section>'
            )
        ]
    body += [
        (
            '<section><h2>Complete source metadata and numeric results</h2>'
            '<pre>'
            + esc(json.dumps(clean(summary), indent=2))
            + '</pre></section></body></html>'
        )
    ]
    (out / 'report.html').write_text('\n'.join(body))
    print(
        f'Analysis complete: {out}\n'
        'Open report.html for the complete self-contained report.'
    )
    for key in [
        'ee_position_mm',
        'ee_orientation_deg',
        'tibia_fk_position_mm',
    ]:
        s = metrics[key]
        print(
            f'{key}: sample RMS={f(s.get("sample_rms"))}, '
            f'time-weighted RMS={f(s.get("time_weighted_rms"))}, '
            f'max={f(s.get("max"))}'
        )
    print(
        f'{len(figures)} figures; '
        f'{len(warnings)} documented limitations/findings.'
    )


if __name__ == '__main__':
    main()