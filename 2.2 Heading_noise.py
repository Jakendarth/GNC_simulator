import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

plt.rcParams.update({
    'font.family': 'serif',
    'font.size': 12,
    'axes.labelsize': 12,
    'legend.fontsize': 9.5,
    'lines.linewidth': 1.5,
    'axes.grid': True,
    'grid.alpha': 0.3
})

def clean_data(df, time_col='t'):
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col])
    return df.reset_index(drop=True)

def load_baseline():
    baseline_path = os.path.join('output', 'run_0', 'Own.csv')
    if os.path.exists(baseline_path):
        return clean_data(pd.read_csv(baseline_path), 't')
    print("Waarschuwing: output/run_0/Own.csv niet gevonden. Baseline wordt overgeslagen.")
    return None

def compute_vessel_distance(df_own, df_tgt):
    merged = pd.merge_asof(df_own, df_tgt, on='t', suffixes=('_own', '_tgt'), direction='nearest')
    dist = np.sqrt(
        (merged['x_true_own'] - merged['x_true_tgt'])**2 +
        (merged['y_true_own'] - merged['y_true_tgt'])**2
    )
    return merged['t'], dist

def main():
    runs = ['run_4', 'run_5', 'run_6']
    noise_labels = ['0.1 deg', '1.0 deg', '3.0 deg']
    colors = ['blue', 'orange', 'red']
    line_styles = ['-', '--', '-']
    line_widths = [2.4, 1.8, 1.5]
    dist_widths = [2.4, 1.7, 1.2]

    fig, axs = plt.subplots(1, 3, figsize=(18, 5))
    fig.suptitle('Navigation Performance Comparison (0.1 deg, 1.0 deg, 3.0 deg Heading Noise)', fontsize=16, fontweight='bold')

    rho_s = 10.67 / 2  # Veiligheidsmarge
    df_base = load_baseline()

    yd_plotted = False
    if df_base is not None:
        if 'y_d' in df_base.columns:
            axs[2].plot(df_base['t'], df_base['y_d'], color='dimgray', linestyle='-.',
                        linewidth=1.3, alpha=0.85, zorder=2, label=r'Planned Envelope ($y_d$)')
            yd_plotted = True
        axs[2].plot(df_base['t'], df_base['y_true'], color='black', linestyle=':',
                    linewidth=1.8, zorder=6, label='Baseline Y (Run 0)')

    for i, run_dir in enumerate(runs):
        output_dir = os.path.join('output', run_dir)
        try:
            df_own = clean_data(pd.read_csv(os.path.join(output_dir, 'Own.csv')), 't')
            df_other2 = clean_data(pd.read_csv(os.path.join(output_dir, 'Other2.csv')), 't')
            df_other4 = clean_data(pd.read_csv(os.path.join(output_dir, 'Other4.csv')), 't')
        except FileNotFoundError:
            print(f"Skipping {run_dir}: CSV niet gevonden.")
            continue

        # --- Plot 1: Distance to Vessels ---
        t2, dist_2 = compute_vessel_distance(df_own, df_other2)
        t4, dist_4 = compute_vessel_distance(df_own, df_other4)
        print(f"[Heading {noise_labels[i]:7s}] CPA T2: {dist_2.min():.2f} m | CPA T4: {dist_4.min():.2f} m")

        axs[0].plot(t2, dist_2 - rho_s, label=f'T2 ({noise_labels[i]})',
                    color=colors[i], linestyle='-', linewidth=dist_widths[i], alpha=0.85)
        axs[0].plot(t4, dist_4 - rho_s, label=f'T4 ({noise_labels[i]})',
                    color=colors[i], linestyle='--', linewidth=dist_widths[i], alpha=0.85)

        # --- Plot 2: Heading Tracking (True + Measured band for 3.0 deg) ---
        if i == 2 and 'psi_noisy' in df_own.columns:
            axs[1].plot(
                df_own['t'], np.degrees(df_own['psi_noisy']),
                label=f'Measured ({noise_labels[i]})', color='lightcoral', alpha=0.45, linewidth=0.8, zorder=2
            )
        axs[1].plot(df_own['t'], np.degrees(df_own['psi']), label=f'Actual ({noise_labels[i]})',
                    color=colors[i], linestyle=line_styles[i], linewidth=line_widths[i], alpha=0.9, zorder=3 + i)
        if i == 0:
            axs[1].plot(df_own['t'], np.degrees(df_own['psi_d']), label='Reference',
                        color='black', linestyle=':', linewidth=1.6, zorder=6)

        # --- Plot 3: Path Planning Accuracy ---
        axs[2].plot(df_own['t'], df_own['y_true'], label=f'Actual Y ({noise_labels[i]})',
                    color=colors[i], linestyle=line_styles[i], linewidth=line_widths[i], alpha=0.9, zorder=3 + i)
        if not yd_plotted and i == 0 and 'y_d' in df_own.columns:
            axs[2].plot(df_own['t'], df_own['y_d'], color='dimgray', linestyle='-.',
                        linewidth=1.3, alpha=0.85, zorder=2, label=r'Planned Envelope ($y_d$)')
            yd_plotted = True

    axs[0].set_title('Safety Margin (Distance to Targets 2 & 4)')
    axs[0].set_xlabel('Time (s)')
    axs[0].set_ylabel(r'$d - \rho_s$ (m)')
    axs[0].axhline(0, color='red', linestyle=':', label='Collision Boundary')
    axs[0].legend(ncol=2)

    axs[1].set_title('Heading Tracking')
    axs[1].set_xlabel('Time (s)')
    axs[1].set_ylabel('Heading (degrees)')
    axs[1].legend()

    axs[2].set_title('Path Planning Accuracy (Y-Position)')
    axs[2].set_xlabel('Time (s)')
    axs[2].set_ylabel('Y Position (m)')
    axs[2].legend(loc='best')

    plt.tight_layout()
    os.makedirs('output', exist_ok=True)
    plt.savefig(os.path.join('output', 'Navigation_Comparison_HeadingNoise.png'), dpi=300)
    plt.show()

if __name__ == '__main__':
    main()