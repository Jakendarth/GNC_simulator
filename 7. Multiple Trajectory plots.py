import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

plt.rcParams.update({
    'font.family': 'serif',
    'font.size': 11,
    'axes.labelsize': 12,
    'legend.fontsize': 9,
    'axes.grid': True,
    'grid.linestyle': '--',
    'grid.alpha': 0.5
})

def clean_data(df, time_col='t'):
    """Sorteer chronologisch, verwijder t=0 en NaN/Inf, en reset de index."""
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col, 'x_true', 'y_true'])
    return df.reset_index(drop=True)

def draw_environment(ax):
    """Tekent de landmassa's met een kanaal van 750 m breed rond Y = -2000 m."""
    land_color = '#F5F5DC'
    ax.add_patch(patches.Rectangle((3000, -4000), 1400, 1625, facecolor=land_color, edgecolor='black', zorder=1))
    ax.add_patch(patches.Rectangle((3000, -1625), 1400, 1625, facecolor=land_color, edgecolor='black', zorder=1))
    ax.add_patch(patches.Rectangle((5200, -4000), 800, 1625, facecolor=land_color, edgecolor='black', zorder=1))
    ax.add_patch(patches.Rectangle((5200, -1625), 800, 1625, facecolor=land_color, edgecolor='black', zorder=1))

    # Subtiele overgangslijn bij de kanaalingang (X = 3000 m)
    ax.plot([3000, 3000], [-2375, -1625], color='gray', linestyle=':', linewidth=1.2, alpha=0.8, zorder=2)

def draw_disturbance_indicator(ax, dist_type, dist_vals, dist_angle):
    """Tekent een tweedelige richting- en schaalindicator (Open Water vs. Binnenwater) in de linkerbovenhoek."""
    dt_lower = dist_type.lower()
    if dt_lower not in ['wind', 'current', 'wave']:
        return

    color_map = {
        'wind': '#4A4A4A',
        'current': '#008B8B',
        'wave': '#1E5AA8'
    }
    arrow_color = color_map.get(dt_lower, 'black')

    # Breder kader in de lege linkerbovenhoek voor vergelijking links/rechts
    inset = ax.inset_axes([0.02, 0.75, 0.30, 0.22])
    inset.set_xlim(-2.4, 2.4)
    inset.set_ylim(-1.35, 1.50)
    inset.set_aspect('equal')
    inset.set_facecolor('white')
    inset.patch.set_alpha(0.95)

    inset.set_xticks([])
    inset.set_yticks([])
    for spine in inset.spines.values():
        spine.set_edgecolor('black')
        spine.set_linewidth(0.8)

    # Scheidingslijn tussen Open Water (links) en Binnenwater (rechts)
    inset.axvline(0, ymin=0.05, ymax=0.75, color='#CCCCCC', linestyle='--', linewidth=0.9)

    # Hoofdtitel met bereik
    range_str = f" ({dist_vals[0]} – {dist_vals[-1]})" if len(dist_vals) >= 2 else ""
    inset.text(0, 1.24, f"{dist_type.capitalize()}{range_str}",
               ha='center', va='center', fontsize=9, fontweight='bold', color='black')

    def _draw_arrow(cx, cy, length, angle_deg):
        rad = np.radians(angle_deg)
        dx = length * np.cos(rad)
        dy = length * np.sin(rad)
        inset.annotate(
            '',
            xy=(cx + dx / 2.0, cy + dy / 2.0),
            xytext=(cx - dx / 2.0, cy - dy / 2.0),
            arrowprops=dict(arrowstyle='->,head_width=0.32,head_length=0.40',
                            color=arrow_color, lw=2.0)
        )

    base_len = 1.05

    # --- Linkerhelft: Open Water (X < 3000 m) ---
    inset.text(-1.2, 0.78, "X < 3000 m", ha='center', va='center', fontsize=8, fontweight='bold', color='#333333')
    _draw_arrow(-1.2, -0.10, base_len, dist_angle)
    inset.text(-1.2, -1.05, f"1.0× ({dist_angle}°)", ha='center', va='center', fontsize=8, color='#333333')

    # --- Rechterhelft: Binnenwater (X >= 3000 m) ---
    inset.text(1.2, 0.78, "X ≥ 3000 m", ha='center', va='center', fontsize=8, fontweight='bold', color='#333333')

    if dt_lower == 'wind':
        _draw_arrow(1.2, -0.10, base_len * 0.4, dist_angle)
        inset.text(1.2, -1.05, f"0.4× ({dist_angle}°)", ha='center', va='center', fontsize=8, color='#333333')
    elif dt_lower == 'current':
        _draw_arrow(1.2, -0.10, base_len, 180)
        inset.text(1.2, -1.05, "180° (Parabolic)", ha='center', va='center', fontsize=8, color='#333333')
    elif dt_lower == 'wave':
        inset.text(1.2, -0.10, "0.0 m", ha='center', va='center', fontsize=9, fontweight='bold', color=arrow_color)
        inset.text(1.2, -1.05, "Sheltered", ha='center', va='center', fontsize=8, color='#333333')

def plot_sensitivity_group(run_ids, dist_type='none', dist_vals=[], dist_angle=0, title_prefix="Trajectory"):
    target_names = ['Other2', 'Other4']
    colors = ['blue', 'orange', 'red']

    fig, ax = plt.subplots(figsize=(12, 8))
    draw_environment(ax)

    # Compacte richting- en schaalindicator in de hoek i.p.v. overlappende pijlen
    draw_disturbance_indicator(ax, dist_type, dist_vals, dist_angle)

    for i, run_id in enumerate(run_ids):
        output_dir = os.path.join('output', f'run_{run_id}')
        try:
            df_own = clean_data(pd.read_csv(os.path.join(output_dir, 'Own.csv')))
            targets_data = {}
            for tgt in target_names:
                tgt_path = os.path.join(output_dir, f'{tgt}.csv')
                if os.path.exists(tgt_path):
                    targets_data[tgt] = clean_data(pd.read_csv(tgt_path))
        except Exception as e:
            print(f"Data voor Run {run_id} mist of is incompleet: {e}")
            continue

        run_color = colors[i]
        val_label = f"{dist_vals[i]}" if i < len(dist_vals) else f"Run {run_id}"

        ax.plot(df_own['x_true'], df_own['y_true'], color=run_color, linestyle='-', linewidth=1.2, zorder=3, label=f'Own ({val_label})')
        ax.scatter(df_own['x_true'].iloc[0], df_own['y_true'].iloc[0], color=run_color, marker='X', s=50, zorder=6)

        for tgt_name, df_tgt in targets_data.items():
            l_style = '--' if tgt_name == 'Other2' else ':'
            tgt_label = f"T2 ({val_label})" if tgt_name == 'Other2' else f"T4 ({val_label})"
            ax.plot(df_tgt['x_true'], df_tgt['y_true'], color=run_color, linestyle=l_style, linewidth=1.2, zorder=3, label=tgt_label)
            ax.scatter(df_tgt['x_true'].iloc[0], df_tgt['y_true'].iloc[0], color=run_color, marker='X', s=50, zorder=6)

            merged = pd.merge_asof(df_own, df_tgt, on='t', suffixes=('_own', '_tgt'), direction='nearest')
            merged['dist'] = np.sqrt(
                (merged['x_true_own'] - merged['x_true_tgt'])**2 +
                (merged['y_true_own'] - merged['y_true_tgt'])**2
            )

            t_cpa = merged.loc[merged['dist'].idxmin(), 't']
            idx_o = (df_own['t'] - t_cpa).abs().idxmin()
            idx_t = (df_tgt['t'] - t_cpa).abs().idxmin()

            x_o, y_o = df_own.loc[idx_o, 'x_true'], df_own.loc[idx_o, 'y_true']
            x_t, y_t = df_tgt.loc[idx_t, 'x_true'], df_tgt.loc[idx_t, 'y_true']

            ax.scatter(x_o, y_o, color=run_color, marker='o', s=40, zorder=4)
            ax.scatter(x_t, y_t, color=run_color, marker='o', s=40, zorder=4)

    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.set_xlim(0, 6000)
    ax.set_ylim(-4000, 0)
    ax.set_yticks(np.arange(-4000, 500, 500))
    ax.set_title(title_prefix, fontweight='bold', pad=10)
    ax.legend(loc="lower left", framealpha=1, edgecolor='black', ncol=3, fontsize=8)

    plt.tight_layout()
    save_dir = os.path.join('output', 'analysis_plots')
    os.makedirs(save_dir, exist_ok=True)
    filename = os.path.join(save_dir, f'{dist_type}_grouped_trajectory.png')
    plt.savefig(filename, dpi=300)
    print(f"Opgeslagen: {filename}")
    plt.close(fig)

if __name__ == '__main__':
    # Group 1: GPS Noise (1, 2, 3)
    plot_sensitivity_group([1, 2, 3], dist_type='GPS', dist_vals=['0.1 m', '5.0 m', '10.0 m'], title_prefix="Trajectory Comparison (GPS Noise)")

    # Group 2: Heading Noise (4, 5, 6)
    plot_sensitivity_group([4, 5, 6], dist_type='Heading', dist_vals=['0.1°', '1.0°', '3.0°'], title_prefix="Trajectory Comparison (Heading Noise)")

    # Group 3: Wind (7, 8, 9)
    plot_sensitivity_group([7, 8, 9], dist_type='wind', dist_vals=['5.0 m/s', '10.0 m/s', '15.0 m/s'], dist_angle=90, title_prefix="Trajectory Comparison (Wind at 90°)")

    # Group 4: Current (10, 11, 12)
    plot_sensitivity_group([10, 11, 12], dist_type='current', dist_vals=['0.5 m/s', '1.0 m/s', '1.5 m/s'], dist_angle=90, title_prefix="Trajectory Comparison (Current at 90°)")

    # Group 5: Waves (13, 14, 15)
    plot_sensitivity_group([13, 14, 15], dist_type='wave', dist_vals=['0.5 m', '1.0 m', '2.0 m'], dist_angle=90, title_prefix="Trajectory Comparison (Waves at 90°)")