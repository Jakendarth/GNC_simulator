"""
KPI-gebaseerde gevoeligheidsanalyse voor N=30 direct uit metrics.json
(met automatische CSV-fallback voor mappen zonder metrics.json).

Genereert:
1. Losse Plot (a) voor presentatie:
     <root>/sensitivity_curves/WARRANT_plot_a_<param>_N<n>.png
2. 2-paneels figuur (a & b) voor Hoofdstuk 5:
     <root>/sensitivity_curves/sensitivity_run_<prefix>_<param>_N<n>.png
3. Samenvattende CSV:
     <root>/sensitivity_curves/summary_kpi_stats_N<n>.csv

Gebruik:
    python plot_all_sensitivity_refined.py
    python plot_all_sensitivity_refined.py --only current wave --show
"""
import argparse
import json
import os
import re
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# =============================================================================
# ALGEMENE INSTELLINGEN
# =============================================================================
OUTPUT_ROOT = "output"
RHO_S = 10.67 / 2            # Safe distance threshold = 5.335 m
BANK_LIMIT_M = 375.0         # Halve kanaalbreedte (750 m / 2)
RUDDER_SAT_DEG = 34.5        # Rudder saturation threshold [deg]
INLAND_X_THRESHOLD = 3000.0  # Overgang COLREGs (x < 3000) -> BPR (x >= 3000)

PARAM_SPECS = {
    "gps": {
        "prefix": "1",
        "values": [0.1, 2.0, 4.0, 6.0, 8.0, 10.0],
        "xlabel": r"GPS Position Noise $\sigma_{\mathrm{GPS}}$ [m]",
        "short_title": "GPS Noise",
        "default_b_mode": "sensor_kpi",
        "legend_loc_a": "center right",
    },
    "heading": {
        "prefix": "4",
        "values": [0.1, 1.0, 3.0],
        "xlabel": r"Heading Sensor Noise $\sigma_{\psi}$ [deg]",
        "short_title": "Heading Noise",
        "default_b_mode": "sensor_kpi",
        "legend_loc_a": "best",
    },
    "wind": {
        "prefix": "7",
        "values": [5.0, 10.0, 15.0],
        "xlabel": r"Nominal Crosswind Speed $\overline{V}_w$ [m/s]",
        "short_title": "Crosswind Speed",
        "default_b_mode": "env_kpi",
        "legend_loc_a": "best",
    },
    "current": {
        "prefix": "10",
        "values": [0.5, 1.0, 1.5],
        "xlabel": r"Nominal Current Speed $V_c$ [m/s]",
        "short_title": "Current Speed",
        "default_b_mode": "env_kpi",
        "legend_loc_a": "upper right",
    },
    "wave": {
        "prefix": "13",
        "values": [0.5, 1.0, 2.0],
        "xlabel": r"Significant Wave Height $\overline{H}_s$ [m]",
        "short_title": "Wave Height",
        "default_b_mode": "env_kpi",
        "legend_loc_a": "best",
    },
}


# =============================================================================
# DATA-VERWERKING (JSON PRIMAIR, CSV FALLBACK)
# =============================================================================
def clean_data(df, time_col="t"):
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col, "x_true", "y_true"])
    return df.reset_index(drop=True)


def min_inter_vessel_distance(df_own, df_tgt):
    merged = pd.merge_asof(
        df_own[["t", "x_true", "y_true"]],
        df_tgt[["t", "x_true", "y_true"]],
        on="t",
        suffixes=("_own", "_tgt"),
        direction="nearest",
    )
    dist = np.hypot(
        merged["x_true_own"] - merged["x_true_tgt"],
        merged["y_true_own"] - merged["y_true_tgt"],
    )
    return float(dist.min())


def evaluate_run(run_dir, df_base=None):
    # 1. Primair: lees metrics.json (aanwezig voor alle N=30 seeds)
    json_path = os.path.join(run_dir, "metrics.json")
    if os.path.exists(json_path):
        with open(json_path, "r", encoding="utf-8") as f:
            m = json.load(f)
        return {
            "dmin_colregs": float(m["dmin_colregs"]),
            "dmin_bpr": float(m["dmin_bpr"]),
            "max_abs_dy": float(m["max_abs_dy"]),
            "sat_pct": float(m["sat_pct"]),
            "grounded": float(m.get("grounded", 0)),
        }

    # 2. Fallback: bereken uit CSV-bestanden
    df_own = clean_data(pd.read_csv(os.path.join(run_dir, "Own.csv")), "t")
    df_t2 = clean_data(pd.read_csv(os.path.join(run_dir, "Other2.csv")), "t")
    df_t4 = clean_data(pd.read_csv(os.path.join(run_dir, "Other4.csv")), "t")

    dmin_colregs = min_inter_vessel_distance(df_own, df_t2)
    dmin_bpr = min_inter_vessel_distance(df_own, df_t4)

    delta_deg = np.abs(np.degrees(df_own["delta"]))
    sat_pct = float(100.0 * np.mean(delta_deg >= RUDDER_SAT_DEG))

    if df_base is not None:
        merged_b = pd.merge_asof(
            df_own[["t", "x_true", "y_true"]],
            df_base[["t", "y_true"]],
            on="t",
            suffixes=("", "_base"),
            direction="nearest",
        )
        abs_err = np.abs(merged_b["y_true"] - merged_b["y_true_base"])
        x_vals, y_vals = merged_b["x_true"], merged_b["y_true"]
    else:
        abs_err = np.abs(df_own["y_true"] - (-2000.0))
        x_vals, y_vals = df_own["x_true"], df_own["y_true"]

    grounded = float(np.any((x_vals >= INLAND_X_THRESHOLD) & (np.abs(y_vals - (-2000.0)) >= BANK_LIMIT_M)))

    return {
        "dmin_colregs": dmin_colregs,
        "dmin_bpr": dmin_bpr,
        "max_abs_dy": float(abs_err.max()),
        "sat_pct": sat_pct,
        "grounded": grounded,
    }


def find_run_dirs(run_path):
    """Vindt recursief alle submappen met metrics.json OF volledige CSV-set."""
    csv_req = {"Own.csv", "Other2.csv", "Other4.csv"}
    found = []
    if not os.path.isdir(run_path):
        return found

    for root, _, files in os.walk(run_path):
        fset = set(files)
        if "metrics.json" in fset or csv_req.issubset(fset):
            found.append(root)

    if len(found) > 1 and run_path in found:
        found.remove(run_path)

    def _sort_key(path):
        rel = os.path.relpath(path, run_path)
        nums = [int(n) for n in re.findall(r"\d+", rel)]
        return nums if nums else [999999]

    return sorted(found, key=_sort_key)


def collect_stats(param_name, output_root=OUTPUT_ROOT, df_base=None):
    spec = PARAM_SPECS[param_name]
    prefix = spec["prefix"]

    records = []
    for step_idx, val in enumerate(spec["values"], start=1):
        run_tag = f"run_{prefix}.{step_idx}"
        run_path = os.path.join(output_root, run_tag)
        run_dirs = find_run_dirs(run_path)

        if run_dirs:
            first_rel = os.path.relpath(run_dirs[0], output_root)
            last_rel = os.path.relpath(run_dirs[-1], output_root)
            print(f"  [{run_tag}] {len(run_dirs)} seeds gevonden ({first_rel} ... {last_rel})")
        else:
            print(f"  [{run_tag}] 0 seeds gevonden in {run_path}")
            continue

        per_seed = [evaluate_run(rd, df_base=df_base) for rd in run_dirs]
        df_s = pd.DataFrame(per_seed)

        row = {"param": param_name, "run": run_tag, "x": val, "n_seeds": len(per_seed)}
        for col in df_s.columns:
            row[f"{col}_mean"] = df_s[col].mean()
            row[f"{col}_std"] = df_s[col].std(ddof=0)
            row[f"{col}_min"] = df_s[col].min()
            row[f"{col}_max"] = df_s[col].max()
        records.append(row)

    if not records:
        return pd.DataFrame()
    return pd.DataFrame(records).sort_values("x").reset_index(drop=True)


# =============================================================================
# PLOTFUNCTIES
# =============================================================================
def plot_with_band(ax, x, mean, std, vmin, vmax, color, linestyle, marker, label, clip_min=None, clip_max=None):
    lower = mean - std
    upper = mean + std
    if clip_min is not None:
        lower = np.clip(lower, clip_min, None)
        vmin = np.clip(vmin, clip_min, None)
    if clip_max is not None:
        upper = np.clip(upper, None, clip_max)
        vmax = np.clip(vmax, None, clip_max)

    line, = ax.plot(
        x, mean, color=color, linestyle=linestyle, marker=marker,
        markersize=6, linewidth=2.0, label=label
    )
    if np.any(std > 0):
        ax.fill_between(x, lower, upper, color=color, alpha=0.18, linewidth=0)
        ax.plot(x, vmin, color=color, linestyle=":", linewidth=1.0, alpha=0.75)
        ax.plot(x, vmax, color=color, linestyle=":", linewidth=1.0, alpha=0.75)
    return line


def draw_panel_a(ax, stats, spec, title=None):
    plot_with_band(
        ax, stats["x"], stats["dmin_colregs_mean"], stats["dmin_colregs_std"],
        stats["dmin_colregs_min"], stats["dmin_colregs_max"],
        color="darkblue", linestyle="-", marker="o",
        label=r"COLREGs encounter (mean $\pm 1\sigma$, min–max)", clip_min=0
    )
    plot_with_band(
        ax, stats["x"], stats["dmin_bpr_mean"], stats["dmin_bpr_std"],
        stats["dmin_bpr_min"], stats["dmin_bpr_max"],
        color="mediumvioletred", linestyle="--", marker="s",
        label=r"BPR encounter (mean $\pm 1\sigma$, min–max)", clip_min=0
    )
    ax.axhline(
        RHO_S, color="red", linestyle=":", linewidth=1.8,
        label=rf"Safe distance threshold ($\rho_s = {RHO_S:.3f}$ m)"
    )

    if title:
        ax.set_title(title, fontweight="bold" if len(title) > 4 else "normal")
    ax.set_xlabel(spec["xlabel"])
    ax.set_ylabel(r"Minimum Inter-Vessel Distance $d_{\min}$ [m]")
    ax.set_xticks(stats["x"])
    ymax = max(stats["dmin_colregs_max"].max(), stats["dmin_bpr_max"].max())
    ax.set_ylim(0, max(115, np.ceil(ymax / 10.0) * 10 + 10))
    ax.legend(loc=spec["legend_loc_a"], framealpha=0.95, edgecolor="gray")


def draw_panel_b(ax, stats, spec, plot_b_mode, title="(b)"):
    if plot_b_mode == "sensor_kpi":
        plot_with_band(
            ax, stats["x"], stats["max_abs_dy_mean"], stats["max_abs_dy_std"],
            stats["max_abs_dy_min"], stats["max_abs_dy_max"],
            color="mediumvioletred", linestyle="-", marker="s",
            label=r"Max Cross-Track Deviation $\max|\Delta y|$ (mean $\pm 1\sigma$, min–max)",
            clip_min=0
        )
        ax.axhline(5.0, color="gray", linestyle="--", linewidth=1.3, label="Corridor reference (5 m)")
        ax.set_ylabel(r"Max Cross-Track Deviation $\max|\Delta y|$ [m]")
        ymax = stats["max_abs_dy_max"].max()
        ax.set_ylim(0, max(10, np.ceil(ymax / 5.0) * 5 + 3))
        ax.legend(loc="upper left", framealpha=0.95, edgecolor="gray")
    else:
        # Environmental disturbances: Max |Δy| [m] (left) + Rudder Saturation [%] (right)
        l1 = plot_with_band(
            ax, stats["x"], stats["max_abs_dy_mean"], stats["max_abs_dy_std"],
            stats["max_abs_dy_min"], stats["max_abs_dy_max"],
            color="mediumvioletred", linestyle="--", marker="s",
            label=r"Max Cross-Track Deviation $\max|\Delta y|$ [m]",
            clip_min=0
        )
        ax.set_ylabel(r"Max Cross-Track Deviation $\max|\Delta y|$ [m]", color="mediumvioletred")
        ax.tick_params(axis="y", labelcolor="mediumvioletred")

        ymax_dy = stats["max_abs_dy_max"].max()
        lines = [l1]
        if ymax_dy > 200.0:
            l_bank = ax.axhline(
                BANK_LIMIT_M, color="red", linestyle=":", linewidth=1.6,
                label=rf"Inland bank limit ({BANK_LIMIT_M:g} m)"
            )
            lines.append(l_bank)
            ax.set_ylim(0, max(BANK_LIMIT_M + 50, np.ceil(ymax_dy / 50.0) * 50 + 30))
        else:
            ax.set_ylim(0, max(20, np.ceil(ymax_dy / 10.0) * 10 + 10))

        ax_r = ax.twinx()
        ax_r.grid(False)
        l2 = plot_with_band(
            ax_r, stats["x"], stats["sat_pct_mean"], stats["sat_pct_std"],
            stats["sat_pct_min"], stats["sat_pct_max"],
            color="darkblue", linestyle="-", marker="o",
            label=rf"Rudder Saturation ($|\delta| \geq {RUDDER_SAT_DEG:g}^\circ$) [%]",
            clip_min=0, clip_max=100
        )
        ax_r.set_ylabel(rf"Rudder Saturation ($|\delta| \geq {RUDDER_SAT_DEG:g}^\circ$) [%]", color="darkblue")
        ax_r.tick_params(axis="y", labelcolor="darkblue")
        ymax_sat = stats["sat_pct_max"].max()
        ax_r.set_ylim(0, min(105, max(10, np.ceil(ymax_sat / 5.0) * 5 + 5)))
        lines.append(l2)

        labels = [ln.get_label() for ln in lines]
        ax.legend(lines, labels, loc="upper left", framealpha=0.95, edgecolor="gray")

    ax.set_title(title)
    ax.set_xlabel(spec["xlabel"])
    ax.set_xticks(stats["x"])


def plot_parameter(param_name, output_root, df_base, show_plots=False):
    spec = PARAM_SPECS[param_name]
    print(f"\n=== {param_name.upper()} ===")
    stats = collect_stats(param_name, output_root=output_root, df_base=df_base)
    if stats.empty:
        print(f"[{param_name}] Overgeslagen: geen data gevonden in {output_root}/run_{spec['prefix']}.*")
        return None

    n_runs = int(stats["n_seeds"].min())
    summary_cols = [
        "run", "x", "n_seeds",
        "dmin_colregs_mean", "dmin_colregs_std", "dmin_colregs_min",
        "dmin_bpr_mean", "dmin_bpr_std", "dmin_bpr_min",
        "max_abs_dy_mean", "max_abs_dy_std", "max_abs_dy_max",
        "sat_pct_mean", "sat_pct_std", "sat_pct_max",
    ]
    print(stats[summary_cols].to_string(index=False, float_format=lambda v: f"{v:.2f}"))

    save_dir = os.path.join(output_root, "sensitivity_curves")
    os.makedirs(save_dir, exist_ok=True)

    # 1. Losse Plot (a) voor presentatie
    fig_a, ax_a = plt.subplots(figsize=(7.5, 5.2))
    draw_panel_a(
        ax_a, stats, spec,
        title=f"Minimum Inter-Vessel Distance vs. {spec['short_title']} (N = {n_runs} runs/level)"
    )
    fig_a.tight_layout()
    warrant_path = os.path.join(save_dir, f"WARRANT_plot_a_{param_name}_N{n_runs}.png")
    fig_a.savefig(warrant_path, dpi=300, bbox_inches="tight")
    print(f"  -> WARRANT Plot (a) opgeslagen: {warrant_path}")

    # 2. Volledige 2-paneels figuur (a & b) voor het verslag
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14.0, 5.2))
    draw_panel_a(ax1, stats, spec, title="(a)")
    draw_panel_b(ax2, stats, spec, plot_b_mode=spec["default_b_mode"], title="(b)")
    fig.tight_layout()
    combined_path = os.path.join(save_dir, f"sensitivity_run_{spec['prefix']}_{param_name}_N{n_runs}.png")
    fig.savefig(combined_path, dpi=300, bbox_inches="tight")
    print(f"  -> Verslagfiguur (a & b) opgeslagen: {combined_path}")

    if show_plots:
        plt.show()
    else:
        plt.close(fig_a)
        plt.close(fig)

    return stats


def main():
    parser = argparse.ArgumentParser(description="Genereer N=30 KPI-gebaseerde gevoeligheidsplots uit metrics.json.")
    parser.add_argument("--root", default=OUTPUT_ROOT, help="Hoofdmap met run_X.Y mappen (standaard: output).")
    parser.add_argument("--only", nargs="+", choices=list(PARAM_SPECS.keys()), default=None)
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    plt.rcParams.update({
        "font.family": "serif",
        "font.size": 12,
        "axes.labelsize": 13,
        "axes.titlesize": 13,
        "legend.fontsize": 9.5,
        "axes.grid": True,
        "grid.linestyle": ":",
        "grid.alpha": 0.45,
    })

    base_path = os.path.join(args.root, "run_0", "Own.csv")
    df_base = clean_data(pd.read_csv(base_path), "t") if os.path.exists(base_path) else None

    selected = args.only if args.only is not None else list(PARAM_SPECS.keys())
    all_stats = []
    for param_name in selected:
        st = plot_parameter(param_name, output_root=args.root, df_base=df_base, show_plots=args.show)
        if st is not None:
            all_stats.append(st)

    if all_stats:
        summary_df = pd.concat(all_stats, ignore_index=True)
        n_tag = int(summary_df["n_seeds"].min())
        summary_csv = os.path.join(args.root, "sensitivity_curves", f"summary_kpi_stats_N{n_tag}.csv")
        summary_df.to_csv(summary_csv, index=False)
        print(f"\nAlle N={n_tag} KPI-statistieken opgeslagen in: {summary_csv}")


if __name__ == "__main__":
    main()