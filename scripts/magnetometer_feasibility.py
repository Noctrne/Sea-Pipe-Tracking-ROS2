#!/usr/bin/env python3
"""Analytical dipole feasibility study for a steel-pipeline magnetometer.

This is an order-of-magnitude feasibility model, NOT acquired field data.
Assumptions are written to asumsi_magnetometer.csv. No magnetometer topic
was found in the available rosbags, so the noise thresholds 0.1/0.5/1.0 uT
are explicitly labelled ASSUMPTIONS (not measured values).

Model:
    B_earth = 45 uT, H = B_earth / mu0
    V_steel ~= pi * D * t * L
    m = chi * H * V  (dipole moment, A m^2)
    B_dipole(r) = (mu0 / 4 pi) * m / r^3 * factor
    factor = 1 (equatorial) .. 2 (axial)
Outputs:
    asumsi_magnetometer.csv, anomali_dipole.csv,
    20261217_02_grafik_anomali_magnet.png,
    20261217_03_tabel_rekap_magnet.png
"""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

MU0 = 4.0 * math.pi * 1e-7
D_PIPE = 0.30          # outer diameter, m
L_PIPE = 10.0          # length, m
T_CHOSEN = 0.010       # wall thickness chosen (range 0.008-0.012), m
T_MIN, T_MAX = 0.008, 0.012
B_EARTH_UT = 45.0      # Earth magnetic field, uT
CHI_VALUES = [50.0, 100.0, 200.0]
NOISE_UT = [0.1, 0.5, 1.0]
Z_PIPE = -2.0          # pipeline centreline depth, m
R_VALUES = [round(0.25 + 0.05 * i, 2) for i in range(56)]  # 0.25..3.00 m


def volume(t):
    return math.pi * D_PIPE * t * L_PIPE


def anomaly_ut(moment, r_m, orientation_factor):
    b_t = (MU0 / (4.0 * math.pi)) * moment / (r_m ** 3) * orientation_factor
    return b_t * 1e6


def threshold_radius(moment, noise_ut, orientation_factor):
    # solve 1e-7 * moment/r^3 * factor * 1e6 = noise
    return ((1e-7 * 1e6) * moment * orientation_factor / noise_ut) ** (1.0 / 3.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out-dir', default='.')
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    V = volume(T_CHOSEN)
    V_min, V_max = volume(T_MIN), volume(T_MAX)
    H = (B_EARTH_UT * 1e-6) / MU0

    # 1) assumptions CSV
    rows_asumsi = [
        ('diameter_luar_pipa', f'{D_PIPE:.2f}', 'm', 'asumsi geometri pipa baja'),
        ('panjang_pipa', f'{L_PIPE:.1f}', 'm', 'asumsi panjang segmen lurus'),
        ('tebal_dinding_rentang', '0.008-0.012', 'm', 'rentang asumsi tebal dinding'),
        ('tebal_dinding_dipilih', f'{T_CHOSEN:.3f}', 'm', 'nilai yang dipakai pada perhitungan'),
        ('volume_baja_dipilih', f'{V:.5f}', 'm^3', 'V = pi * D * t * L'),
        ('volume_baja_rentang', f'{V_min:.5f}-{V_max:.5f}', 'm^3', 'untuk t = 8-12 mm'),
        ('medan_bumi_B', f'{B_EARTH_UT:.1f}', 'uT', 'asumsi medan magnet Bumi'),
        ('H_udara', f'{H:.2f}', 'A/m', 'H = B / mu0'),
        ('mu0', '1.256637e-6', 'T m / A', 'permeabilitas vakum'),
        ('chi_rentang', '50 / 100 / 200', '-', 'asumsi rentang sensitivitas magnetisasi (bukan angka pasti)'),
        ('rumus_momen_dipole', 'm = chi * H * V', 'A m^2', 'momen dipole efektif pipa'),
        ('rumus_medan_dipole', 'B(r) = (mu0/4pi) * m / r^3 * faktor', 'T', 'faktor orientasi 1 (ekuatorial) sampai 2 (aksial)'),
        ('faktor_orientasi', '1-2', '-', '1 = ekuatorial, 2 = aksial'),
        ('posisi_pipa_z', f'{Z_PIPE:.1f}', 'm', 'pusat sumbu pipa di z = -2.0 m'),
        ('jarak_lateral_r', '0.25-3.00', 'm', 'jarak lateral dari sumbu pipa; kedalaman sensor tidak ditambahkan terpisah (penyederhanaan orde besaran)'),
        ('noise_asumsi_1', '0.1', 'uT', 'ASUMSI ambang noise kompas (bukan hasil ukur)'),
        ('noise_asumsi_2', '0.5', 'uT', 'ASUMSI ambang noise kompas (bukan hasil ukur)'),
        ('noise_asumsi_3', '1.0', 'uT', 'ASUMSI ambang noise kompas (bukan hasil ukur)'),
        ('status_data_noise', 'tidak_ada_data_terukur', '-', 'tidak ada topik magnetometer pada rosbag yang tersedia'),
        ('sifat_model', 'analitis_orde_besaran', '-', 'bukan hasil akuisisi; perlu validasi/ukur noise kompas di air'),
    ]
    asumsi_path = os.path.join(args.out_dir, 'asumsi_magnetometer.csv')
    with open(asumsi_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['parameter', 'nilai', 'satuan', 'keterangan'])
        w.writerows(rows_asumsi)

    # 2) dipole anomaly CSV
    anomalies = []
    for chi in CHI_VALUES:
        moment = chi * H * V
        for r in R_VALUES:
            b_eq = anomaly_ut(moment, r, 1.0)
            b_ax = anomaly_ut(moment, r, 2.0)
            anomalies.append({
                'jarak_lateral_m': r, 'chi': chi, 'volume_m3': V,
                'momen_dipole_Am2': moment,
                'dB_ekuatorial_uT': b_eq, 'dB_aksial_uT': b_ax,
            })
    anom_path = os.path.join(args.out_dir, 'anomali_dipole.csv')
    with open(anom_path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['jarak_lateral_m', 'chi', 'volume_m3', 'momen_dipole_Am2',
                    'dB_ekuatorial_uT', 'dB_aksial_uT'])
        for a in anomalies:
            w.writerow([f"{a['jarak_lateral_m']:.2f}", f"{a['chi']:.0f}",
                        f"{a['volume_m3']:.5f}", f"{a['momen_dipole_Am2']:.2f}",
                        f"{a['dB_ekuatorial_uT']:.4f}", f"{a['dB_aksial_uT']:.4f}"])

    # threshold table
    print('Model dipole pipa baja (analitis, orde besaran)')
    print(f'V = {V:.5f} m^3; H = {H:.2f} A/m; B_earth = {B_EARTH_UT:.1f} uT')
    print('Ambang noise 0.1 / 0.5 / 1.0 uT adalah ASUMSI (tidak ada data magnetometer terukur).')
    print('chi | m (A m^2) | r_threshold (m) pada noise 0.1/0.5/1.0 uT')
    table_rows = []
    table_data = []
    for chi in CHI_VALUES:
        moment = chi * H * V
        eq = [threshold_radius(moment, n, 1.0) for n in NOISE_UT]
        ax = [threshold_radius(moment, n, 2.0) for n in NOISE_UT]
        print(f'{chi:.0f} | {moment:.1f} | ekuatorial(1): '
              + ' / '.join(f'{x:.2f}' for x in eq)
              + ' | aksial(2): ' + ' / '.join(f'{x:.2f}' for x in ax))
        table_rows.append((chi, moment, eq, ax))

    # graph
    fig, ax = plt.subplots(figsize=(11, 6.8))
    colors = {50.0: '#1f77b4', 100.0: '#d62728', 200.0: '#2ca02c'}
    for chi in CHI_VALUES:
        sub = [a for a in anomalies if a['chi'] == chi]
        r = [a['jarak_lateral_m'] for a in sub]
        b_eq = [a['dB_ekuatorial_uT'] for a in sub]
        b_ax = [a['dB_aksial_uT'] for a in sub]
        c = colors[chi]
        ax.plot(r, b_eq, color=c, linewidth=1.8,
                label=f'chi={chi:.0f}: ekuatorial (faktor 1)')
        ax.plot(r, b_ax, color=c, linewidth=1.4, linestyle='--',
                label=f'chi={chi:.0f}: aksial (faktor 2)')
        ax.fill_between(r, b_eq, b_ax, color=c, alpha=0.10)
    for n in NOISE_UT:
        ax.axhline(n, color='black', linestyle=':', linewidth=1.1)
        ax.text(2.98, n * 1.08, f'asumsi noise {n:.1f} uT',
                ha='right', va='bottom', fontsize=8.5)
    for r_mark in (0.5, 1.0, 2.0):
        ax.axvline(r_mark, color='gray', linestyle='-.', linewidth=0.8)
        ax.text(r_mark + 0.03, 0.11, f'{r_mark:.1f} m', fontsize=8.5, color='gray')
    ax.set_xlim(0.25, 3.0)
    ax.set_yscale('log')
    ax.set_ylim(0.1, 10000.0)
    ax.set_xlabel('jarak lateral dari sumbu pipa, r (m)')
    ax.set_ylabel('anomali medan magnet ΔB (µT, skala log)')
    ax.set_title('Studi Kelayakan Magnetometer — Anomali Dipole Pipa Baja (Analitis, Simulasi)')
    ax.grid(True, which='both', alpha=0.3)
    ax.legend(fontsize=8, loc='upper right', ncol=2)
    fig.tight_layout()
    graph_path = os.path.join(args.out_dir, '20261217_02_grafik_anomali_magnet.png')
    fig.savefig(graph_path, dpi=140)
    plt.close(fig)

    # summary table image
    fig, ax = plt.subplots(figsize=(12, 3.8))
    ax.axis('off')
    header = ['chi', 'm (A m²)', 'r (m) noise 0.1 µT\nekui / aksial',
              'r (m) noise 0.5 µT\nekui / aksial', 'r (m) noise 1.0 µT\nekui / aksial']
    cells = []
    for chi, moment, eq, axv in table_rows:
        cells.append([
            f'{chi:.0f}', f'{moment:.1f}',
            f'{eq[0]:.2f} / {axv[0]:.2f}',
            f'{eq[1]:.2f} / {axv[1]:.2f}',
            f'{eq[2]:.2f} / {axv[2]:.2f}',
        ])
    table = ax.table(cellText=cells, colLabels=header, loc='center', cellLoc='center')
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1.0, 1.7)
    ax.set_title('Rekap Jarak Lateral Maksimum dengan ΔB > Ambang Noise (Analitis)\n'
                 'V = pi·D·t·L (t = 10 mm); noise 0,1/0,5/1,0 µT = ASUMSI berlabel',
                 fontsize=11)
    fig.tight_layout()
    table_path = os.path.join(args.out_dir, '20261217_03_tabel_rekap_magnet.png')
    fig.savefig(table_path, dpi=140)
    plt.close(fig)

    print(f'Wrote: {asumsi_path}')
    print(f'Wrote: {anom_path}')
    print(f'Wrote: {graph_path}')
    print(f'Wrote: {table_path}')


if __name__ == '__main__':
    main()
