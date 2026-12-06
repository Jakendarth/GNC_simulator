"""
Genereert direct (zonder opnieuw te simuleren) uit output/run_<prefix>.<step>/seed_<seed>/:
1. Per parameter een losse, presentatieklare Plot (a) voor WARRANT:
     output/sensitivity_curves/WARRANT_plot_a_<param>.png
2. Per parameter de 2-paneels figuur (a) en (b) voor het verslag (KPI-gebaseerd):
     output/sensitivity_curves/sensitivity_run_<prefix>_<param>_N<n>.png

Gebruik:
    python plot_all_sensitivity_refined.py                          # Alle beschikbare parameters
    python plot_all_sensitivity_refined.py --only current wave      # Alleen stroming & golven
    python plot_all_sensitivity_refined.py --only heading --show    # Plot tonen op scherm
    python plot_all_sensitivity_refined.py --only current --mode env_split
"""
import argparse
import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# =============================================================================
# ALGEMENE INSTELLINGEN
# =============================================================================
OUTPUT_ROOT = "output"
SEEDS = list(range(42, 72))  # N = 30 (seeds 42..71); ontbrekende seeds worden overgeslagen
RHO_S = 10.67 / 2            # Safe distance threshold = 5.335 m
BANK_LIMIT_M = 375.0         # Halve kanaalbreedte (750 m / 2) -> oevergrens
INLAND_X_THRESHOLD = 3000.0  # Overgang COLREGs (x < 3000) -> BPR (x >= 3000)

PARAM_SPECS = {
    "gps": {
        "prefix": "1",
        "values": [0.1, 2.0, 4.0, 6.0, 8.0, 10.0],
        "xlabel": r"GPS Position Noise $\sigma_{\mathrm{GPS}}$ [m]",
        "short_title": "GPS Noise",
        "default_b_mode": "env_split",
        "legend_loc_a": "center right",
    },
    "heading": {
        "prefix": "4",
        "values": [0.1, 1.0, 3.0],
        "xlabel": r"Heading Sensor Noise $\sigma_{\psi}$ [deg]",
        "short_title": "Heading Noise",
        "default_b_mode": "env_split",
        "legend_loc_a": "best",
    },
    "wind": {
        "prefix": "7",
        "values": [5.0, 10.0, 15.0],
        "xlabel": r"Nominal Crosswind Speed $\overline{V}_w$ [m/s]",
        "short_title": "Crosswind Speed",
        "default_b_mode": "cause_effect",
        "legend_loc_a": "best",
    },
    "current": {
        "prefix": "10",
        "values": [0.5, 1.0, 1.5],
        "xlabel": r"Nominal Current Speed $V_c$ [m/s]",
        "short_title": "Current Speed",
        "default_b_mode": "cause_effect",
        "legend_loc_a": "best",
    },
    "wave": {
        "prefix": "13",
        "values": [0.5, 1.0, 2.0],
        "xlabel": r"Significant Wave Height $\overline{H}_s$ [m]",
        "short_title": "Wave Height",
        "default_b_mode": "cause_effect",
        "legend_loc_a": "best",
    },
}


# =============================================================================
# DATA-VERWERKING
# =============================================================================
def clean_data(df, time_col="t"):
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col])
    return df.reset_index(drop=True)


def min_inter_vessel_distance(df_own, df_tgt):
    """Werkelijke minimale afstand d_min [m] tussen twee schepen."""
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
    df_own = clean_data(pd.read_csv(os.path.join(run_dir, "Own.csv")), "t")
    df_t2 = clean_data(pd.read_csv(os.path.join(run_dir, "Other2.csv")), "t")
    df_t4 = clean_data(pd.read_csv(os.path.join(run_dir, "Other4.csv")), "t")

    # 1. Minimale afstanden d_min [m]
    dmin_colregs = min_inter_vessel_distance(df_own, df_t2)
    dmin_bpr = min_inter_vessel_distance(df_own, df_t4)

    # 2. Maximale cross-track afwijking |Δy| [m] t.o.v. Baseline Run 0
    if df_base is not None:
        merged_b = pd.merge_asof(
            df_own[["t", "x_true", "y_true"]],
            df_base[["t", "y_true"]],
            on="t",
            suffixes=("", "_base"),
            direction="nearest",
        )
        abs_err = np.abs(merged_b["y_true"] - merged_b["y_true_base"])
        x_vals = merged_b["x_true"]
    else:
        abs_err = np.abs(df_own["y_true"] - (-2000.0))
        x_vals = df_own["x_true"]

    sea_mask = x_vals < INLAND_X_THRESHOLD
    inland_mask = x_vals >= INLAND_X_THRESHOLD

    max_dy_total = float(abs_err.max())
    max_dy_colregs = float(abs_err[sea_mask].max()) if np.any(sea_mask) else 0.0
    max_dy_bpr = float(abs_err[inland_mask].max()) if np.any(inland_mask) else 0.0

    # 3. Peak geschatte sideslip angle |β̂| [deg]
    est_path = os.path.join(run_dir, "Own_estimation.csv")
    if os.path.exists(est_path):
        df_est = clean_data(pd.read_csv(est_path), "timehat")
        peak_beta_deg = float(np.degrees(np.abs(df_est["betahat"])).max())
    else:
        peak_beta_deg = np.nan

    return {
        "dmin_colregs": dmin_colregs,
        "dmin_bpr": dmin_bpr,
        "max_dy_total": max_dy_total,
        "max_dy_colregs": max_dy_colregs,
        "max_dy_bpr": max_dy_bpr,
        "peak_beta_deg": peak_beta_deg,
    }


def collect_stats(param_name, df_base=None):
    spec = PARAM_SPECS[param_name]
    prefix = spec["prefix"]

    records = []
    for step_idx, val in enumerate(spec["values"], start=1):
        run_tag = f"run_{prefix}.{step_idx}"
        per_seed = []
        for seed in SEEDS:
            seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
            if os.path.exists(os.path.join(seed_dir, "Own.csv")):
                per_seed.append(evaluate_run(seed_dir, df_base=df_base))

        # Fallback als een losse testrun direct in output/run_X.Y/ staat
        if not per_seed:
            direct_dir = os.path.join(OUTPUT_ROOT, run_tag)
            if os.path.exists(os.path.join(direct_dir, "Own.csv")):
                per_seed.append(evaluate_run(direct_dir, df_base=df_base))

        if not per_seed:
            continue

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
def plot_with_band(ax, x, mean, std, vmin, vmax, color, linestyle, marker, label, clip_min=None):
    lower = mean - std
    upper = mean + std
    if clip_min is not None:
        lower = np.clip(lower, clip_min, None)
        vmin = np.clip(vmin, clip_min, None)

    line, = ax.plot(x, mean, color=color, linestyle=linestyle, marker=marker, markersize=6, linewidth=2.0, label=label)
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
        label=r"COLREGs encounter (mean $\pm 1\sigma$, min--max)", clip_min=0
    )
    plot_with_band(
        ax, stats["x"], stats["dmin_bpr_mean"], stats["dmin_bpr_std"],
        stats["dmin_bpr_min"], stats["dmin_bpr_max"],
        color="mediumvioletred", linestyle="--", marker="s",
        label=r"BPR encounter (mean $\pm 1\sigma$, min--max)", clip_min=0
    )
    ax.axhline(
        RHO_S, color="red", linestyle=":", linewidth=1.8,
        label=rf"Safe distance threshold ($\rho_s = {RHO_S:.2f}$ m)"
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
    if plot_b_mode == "env_split":
        # Sensor noise: Max lateral deviation |Δy| [m] in Open Sea vs. Inland
        plot_with_band(
            ax, stats["x"], stats["max_dy_colregs_mean"], stats["max_dy_colregs_std"],
            stats["max_dy_colregs_min"], stats["max_dy_colregs_max"],
            color="darkblue", linestyle="-", marker="o",
            label=r"COLREGs (Open Sea): $\max\vert{}\Delta y\vert{}$", clip_min=0
        )