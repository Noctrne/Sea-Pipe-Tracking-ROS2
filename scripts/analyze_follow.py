#!/usr/bin/env python3
"""Analyze the three Day-2 follow runs (CSV -> metrics + plots).

Input : follow_runs.csv with columns
        run_id,t,x,y,z,yaw,offset,visible,cmd_maju,cmd_lateral,cmd_vertikal,...
Output: deviasi_lateral.csv, rekap_run.csv,
        20261216_01_grafik_deviasi.png, 20261216_02_grafik_rmse.png

Lateral deviation is the measured ROV position e_y(t) = y_rov(t) in metres
relative to the straight pipe axis y = 0. The normalized camera offset is
reported separately and is NOT converted to metres without a camera model.
Evaluation window: from control start (t = 0) to the stop condition, same
rule for every run.
"""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def parse_bool(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 'on')


def load_runs(path):
    runs = {}
    order = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rid = row['run_id']
            if rid not in runs:
                runs[rid] = []
                order.append(rid)
            runs[rid].append({
                't': float(row['t']),
                'x': float(row['x']),
                'y': float(row['y']),
                'z': float(row['z']),
                'yaw': float(row['yaw']),
                'offset': float(row['offset']),
                'visible': parse_bool(row['visible']),
            })
    for rid in order:
        runs[rid].sort(key=lambda r: r['t'])
    return order, runs


def convergence_time(times, ys, thresh=0.10, hold=2.0):
    n = len(times)
    for i in range(n):
        t0 = times[i]
        if abs(ys[i]) > thresh or times[-1] < t0 + hold:
            continue
        ok = True
        for j in range(i, n):
            if times[j] > t0 + hold:
                break
            if abs(ys[j]) > thresh:
                ok = False
                break
        if ok:
            return t0
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--input', default='follow_runs.csv')
    ap.add_argument('--out-dir', default='.')
    ap.add_argument('--plot-prefix', default='')
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    order, runs = load_runs(args.input)

    # 1) deviasi_lateral.csv
    dev_path = os.path.join(args.out_dir, 'deviasi_lateral.csv')
    with open(dev_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'run_id', 'y_rov', 'offset', 'visible'])
        for rid in order:
            for r in runs[rid]:
                w.writerow([f"{r['t']:.4f}", rid, f"{r['y']:.5f}",
                            f"{r['offset']:.6f}", str(r['visible'])])

    # 2) rekap_run.csv
    summary = []
    for rid in order:
        rows = runs[rid]
        times = [r['t'] for r in rows]
        ys = [r['y'] for r in rows]
        offs = [r['offset'] for r in rows]
        visible = [r['visible'] for r in rows]
        duration = times[-1] if times else 0.0
        rmse = math.sqrt(sum(y * y for y in ys) / len(ys)) if ys else float('nan')
        max_abs = max(abs(y) for y in ys) if ys else float('nan')
        conv = convergence_time(times, ys, thresh=0.10, hold=2.0)
        final_abs = abs(ys[-1]) if ys else float('nan')
        vis_pct = 100.0 * sum(1 for v in visible if v) / len(visible) if visible else 0.0
        y0 = ys[0] if ys else float('nan')
        valid = (duration >= 20.0) and (vis_pct >= 80.0) and len(rows) >= 10
        status = 'valid' if valid else 'tidak_valid'
        summary.append({
            'run_id': rid,
            'offset_awal_m': y0,
            'durasi_s': duration,
            'rmse_y_m': rmse,
            'max_abs_y_m': max_abs,
            'waktu_konvergen_s': conv,
            'akhir_y_m': final_abs,
            'visible_pct': vis_pct,
            'status': status,
            'offset_first': offs[0] if offs else float('nan'),
            'rows': len(rows),
        })

    rekap_path = os.path.join(args.out_dir, 'rekap_run.csv')
    with open(rekap_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['run_id', 'offset_awal_m', 'durasi_s', 'rmse_y_m',
                    'max_abs_y_m', 'waktu_konvergen_s', 'akhir_y_m',
                    'visible_pct', 'status'])
        for s in summary:
            conv = '' if s['waktu_konvergen_s'] is None else f"{s['waktu_konvergen_s']:.2f}"
            w.writerow([
                s['run_id'], f"{s['offset_awal_m']:.3f}", f"{s['durasi_s']:.2f}",
                f"{s['rmse_y_m']:.4f}", f"{s['max_abs_y_m']:.4f}", conv,
                f"{s['akhir_y_m']:.4f}", f"{s['visible_pct']:.1f}", s['status'],
            ])

    # 3) grafik deviasi lateral
    prefix = args.plot_prefix
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    colors = ['#1f77b4', '#d62728', '#2ca02c', '#9467bd']
    for k, rid in enumerate(order):
        rows = runs[rid]
        t = [r['t'] for r in rows]
        y = [r['y'] for r in rows]
        off = [r['offset'] for r in rows]
        c = colors[k % len(colors)]
        ax1.plot(t, y, label=rid, color=c, linewidth=1.8)
        ax2.plot(t, off, label=rid, color=c, linewidth=1.2)
    ax1.axhline(0.0, color='black', linewidth=1.0, label='sumbu pipa y = 0')
    ax1.axhline(0.10, color='gray', linestyle='--', linewidth=0.8)
    ax1.axhline(-0.10, color='gray', linestyle='--', linewidth=0.8,
                label='ambang |y| = 0,10 m')
    ax1.set_ylabel('y_rov (m)')
    ax1.set_title('Simulasi Pelacakan Pipa — Deviasi Lateral y_rov(t) terhadap Sumbu Pipa')
    ax1.grid(True, alpha=0.35)
    ax1.legend(loc='best', fontsize=9)

    ax2.axhline(0.0, color='black', linewidth=1.0)
    ax2.axhline(0.03, color='gray', linestyle=':', linewidth=0.8)
    ax2.axhline(-0.03, color='gray', linestyle=':', linewidth=0.8,
                label='deadband offset ±0,03')
    ax2.set_xlabel('waktu sejak kontrol mulai, t (s)')
    ax2.set_ylabel('pipe_offset (ternormalisasi)')
    ax2.set_title('Offset Kamera Ternormalisasi (terpisah, bukan konversi ke meter)')
    ax2.grid(True, alpha=0.35)
    ax2.legend(loc='best', fontsize=8)
    fig.tight_layout()
    dev_png = os.path.join(args.out_dir, f'{prefix}20261216_01_grafik_deviasi.png')
    fig.savefig(dev_png, dpi=140)
    plt.close(fig)

    # 4) grafik RMSE dan deviasi maksimum
    fig, ax = plt.subplots(figsize=(9, 5.2))
    x = list(range(len(summary)))
    width = 0.36
    rmse_vals = [s['rmse_y_m'] for s in summary]
    max_vals = [s['max_abs_y_m'] for s in summary]
    b1 = ax.bar([i - width / 2 for i in x], rmse_vals, width,
                label='RMSE e_y (m)', color='#1f77b4')
    b2 = ax.bar([i + width / 2 for i in x], max_vals, width,
                label='maks |e_y| (m)', color='#ff7f0e')
    for bars, vals in ((b1, rmse_vals), (b2, max_vals)):
        for rect, v in zip(bars, vals):
            ax.text(rect.get_x() + rect.get_width() / 2, rect.get_height() + 0.005,
                    f'{v:.3f}', ha='center', va='bottom', fontsize=9)
    ax.set_xticks(x)
    ax.set_xticklabels([s['run_id'] for s in summary], rotation=10)
    ax.set_ylabel('meter (m)')
    ax.set_title('Simulasi Pelacakan Pipa — RMSE dan Deviasi Lateral Maksimum per Run')
    ax.grid(True, axis='y', alpha=0.35)
    ax.legend()
    ax.set_ylim(0, max(max_vals) * 1.2 + 0.02 if max_vals else 1.0)
    fig.tight_layout()
    rmse_png = os.path.join(args.out_dir, f'{prefix}20261216_02_grafik_rmse.png')
    fig.savefig(rmse_png, dpi=140)
    plt.close(fig)

    print('Rekap run (jendela evaluasi: kontrol mulai t=0 sampai stop):')
    print('run_id,offset_awal_m,durasi_s,rmse_y_m,max_abs_y_m,'
          'waktu_konvergen_s,akhir_y_m,visible_pct,status')
    for s in summary:
        conv = '' if s['waktu_konvergen_s'] is None else f"{s['waktu_konvergen_s']:.2f}"
        print(f"{s['run_id']},{s['offset_awal_m']:.3f},{s['durasi_s']:.2f},"
              f"{s['rmse_y_m']:.4f},{s['max_abs_y_m']:.4f},{conv},"
              f"{s['akhir_y_m']:.4f},{s['visible_pct']:.1f},{s['status']}")
    print(f'Wrote: {dev_path}')
    print(f'Wrote: {rekap_path}')
    print(f'Wrote: {dev_png}')
    print(f'Wrote: {rmse_png}')


if __name__ == '__main__':
    main()
