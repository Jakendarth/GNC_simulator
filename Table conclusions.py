import os
import pandas as pd
import numpy as np

def clean_data(df, time_col='t'):
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col])
    return df.reset_index(drop=True)

def compute_cpa(df_own, df_tgt):
    merged = pd.merge_asof(
        df_own[['t', 'x_true', 'y_true']],
        df_tgt[['t', 'x_true', 'y_true']],
        on='t',
        suffixes=('_own', '_tgt'),
        direction='nearest'
    )
    dist = np.hypot(
        merged['x_true_own'] - merged['x_true_tgt'],
        merged['y_true_own'] - merged['y_true_tgt']
    )
    return float(dist.min())

def extract_metrics(run_id):
    output_dir = os.path.join('output', f'run_{run_id}')
    own_path = os.path.join(output_dir, 'Own.csv')
    if not os.path.exists(own_path):
        print(f"Warning: {own_path} not found, skipping run_{run_id}.")
        return None

    df_own = clean_data(pd.read_csv(own_path), 't')
    df_t2 = clean_data(pd.read_csv(os.path.join(output_dir, 'Other2.csv')), 't')
    df_t4 = clean_data(pd.read_csv(os.path.join(output_dir, 'Other4.csv')), 't')

    # 1 & 2. Vessel-to-vessel CPA
    cpa_t2 = compute_cpa(df_own, df_t2)
    cpa_t4 = compute_cpa(df_own, df_t4)

    # 3. Minimum Bank Distance (uses logged dls/dlp; clipped at 0 for grounding)
    if 'dls' in df_own.columns and 'dlp' in df_own.columns:
        min_bank = float(max(0.0, min(df_own['dls'].min(), df_own['dlp'].min())))
    else:
        # Fallback: geometric clearance inside channel (x >= 3000, banks at -2375 and -1625)
        inland = df_own[df_own['x_true'] >= 3000]
        if len(inland) > 0:
            dist_south = inland['y_true'] - (-2375.0)
            dist_north = (-1625.0) - inland['y_true']
            min_bank = float(max(0.0, min(dist_south.min(), dist_north.min())))
        else:
            min_bank = np.nan

    # 4. Max wrapped heading tracking error [deg]
    psi_err = (df_own['psi'] - df_own['psi_d'] + np.pi) % (2 * np.pi) - np.pi
    max_psi_err = float(np.degrees(np.abs(psi_err)).max())

    # 5. Max rudder angle [deg]
    max_rudder = float(np.degrees(np.abs(df_own['delta'])).max()) if 'delta' in df_own.columns else np.nan

    # 6. Peak estimated sideslip [deg]
    est_path = os.path.join(output_dir, 'Own_estimation.csv')
    if os.path.exists(est_path):
        df_est = clean_data(pd.read_csv(est_path), 'timehat')
        peak_beta = float(np.degrees(np.abs(df_est['betahat'])).max())
    else:
        peak_beta = np.nan

    return {
        'cpa_t2': cpa_t2,
        'cpa_t4': cpa_t4,
        'min_bank': min_bank,
        'max_psi_err': max_psi_err,
        'max_rudder': max_rudder,
        'peak_beta': peak_beta
    }

def fmt_cell(val, base_val, is_baseline=False):
    if np.isnan(val):
        return "--"
    if is_baseline:
        return f"{val:.1f}"
    if np.isnan(base_val) or abs(base_val) < 1e-6:
        return f"{val:.1f} (--)"
    pct = ((val - base_val) / abs(base_val)) * 100.0
    sign = "+" if pct > 0.5 else ""
    return f"{val:.1f} ({sign}{pct:.0f}\\%)"

def print_latex_rows(all_metrics, run_ids, label_map):
    base = all_metrics.get(0, {})
    for key, row_label in label_map:
        cells = [fmt_cell(base.get(key, np.nan), base.get(key, np.nan), is_baseline=True)]
        for r in run_ids:
            m = all_metrics.get(r)
            val = m[key] if m is not None else np.nan
            cells.append(fmt_cell(val, base.get(key, np.nan), is_baseline=False))
        print(f"        {row_label:<42} & " + " & ".join(cells) + r" \\")

def main():
    all_metrics = {}
    for run_id in range(0, 16):
        all_metrics[run_id] = extract_metrics(run_id)

    label_map = [
        ('cpa_t2',      r'CPA Target~2 [m]'),
        ('cpa_t4',      r'CPA Target~4 [m]'),
        ('min_bank',    r'Min.\ Bank Dist.\ [m]'),
        ('max_psi_err', r'Max $|\psi - \psi_d|$ [$^\circ$]'),
        ('max_rudder',  r'Max Rudder $|\delta|$ [$^\circ$]'),
        ('peak_beta',   r'Peak Sideslip $|\hat{\beta}|$ [$^\circ$]'),
    ]

    print("\n% --- PART A: Sensor Noise (Baseline + Runs 1-6) ---")
    print_latex_rows(all_metrics, [1, 2, 3, 4, 5, 6], label_map)

    print("\n% --- PART B: Environmental Disturbances (Baseline + Runs 7-15) ---")
    print_latex_rows(all_metrics, [7, 8, 9, 10, 11, 12, 13, 14, 15], label_map)

if __name__ == '__main__':
    main()