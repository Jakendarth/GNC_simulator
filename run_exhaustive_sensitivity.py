"""
Exhaustive Multi-Seed Sensitivity Runner & Plotter (alle 5 verstoringen in 1 keer).
- Draait parallel op meerdere CPU-cores zonder Pygame/video-overhead (exact dezelfde fysica).
- Hergebruikt automatisch bestaande seeds (bijv. 42..46) en is op elk moment te pauzeren/hervatten.
- Overschrijft NOOIT output/run_0 t/m run_15.
- Genereert per verstoring:
    1. output/sensitivity_curves/WARRANT_plot_a_<param>_N<N>.png
    2. output/sensitivity_curves/sensitivity_run_<prefix>_<param>_N<N>.png
    3. output/sensitivity_curves/summary_exhaustive_N<N>.csv (incl. mean, std, min, p05, p95, max)

Gebruik:
    python run_exhaustive_sensitivity.py --n-runs 30                # Alle 5 parameters, 30 seeds/niveau
    python run_exhaustive_sensitivity.py --n-runs 50                # Breidt uit naar 50 seeds (hergebruikt 1..30)
    python run_exhaustive_sensitivity.py --n-runs 30 --workers 4    # Zelf aantal parallelle cores kiezen
    python run_exhaustive_sensitivity.py --only current wave        # Alleen specifieke parameters
    python run_exhaustive_sensitivity.py --n-runs 30 --plot-only    # Alleen plots/tabel opnieuw maken
"""
import argparse
import concurrent.futures
import copy
import csv
import json
import os
import subprocess
import sys
import threading
import time
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

# =============================================================================
# CONFIGURATIE
# =============================================================================
OUTPUT_ROOT = "output"
START_SEED = 42
RHO_S = 10.67 / 2            # Veiligheidsdrempel = 5.335 m
RUDDER_SAT_DEG = 34.5        # Roerverzadigingsdrempel [deg]
INLAND_X_THRESHOLD = 3000.0  # Overgang COLREGs (x < 3000) -> BPR (x >= 3000)
CTE_THRESHOLDS_SAVED = [5.0, 10.0, 25.0, 50.0]  # Meerdere drempels opslaan in metrics.json

BASE_CONFIG = {
    "Simulation Time": 2500,
    "Time step": 1,
    "Sensor noise": 0.0,
    "GPS noise": 0.0,
    "Heading noise": 0.0,
    "Wind speed": 0.0,
    "Wind direction": 0.0,
    "Wind speed noise": 0.0,
    "Wind direction noise": 0.0,
    "Current speed": 0.0,
    "Current direction": 0.0,
    "Current noise sigma": 0.0,
    "Wave height": 0.0,
    "Wave direction": 0.0,
    "Wave height noise sigma": 0.0,
    "Wave direction noise sigma": 0.0,
    "scale": 0.2,
    "Waypoint spacing": 250,
    "Lookahead distance": 200
}

# Alle 5 verstoringen + niveaus (exact aansluitend op je bestaande run_X.Y mappen)
PARAM_SPECS = {
    "gps": {
        "prefix": "1",
        "xlabel": r"GPS Position Noise $\sigma_{\mathrm{GPS}}$ [m]",
        "short_title": "GPS Noise",
        "cte_limit": 5.0,
        "default_b_mode": "env_split",
        "legend_loc_a": "center right",
        "cases": [
            (0.1,  {"GPS noise": 0.1}),
            (2.0,  {"GPS noise": 2.0}),
            (4.0,  {"GPS noise": 4.0}),
            (6.0,  {"GPS noise": 6.0}),
            (8.0,  {"GPS noise": 8.0}),
            (10.0, {"GPS noise": 10.0}),
        ],
    },
    "heading": {
        "prefix": "4",
        "xlabel": r"Heading Sensor Noise $\sigma_{\psi}$ [deg]",
        "short_title": "Heading Noise",
        "cte_limit": 5.0,
        "default_b_mode": "env_split",
        "legend_loc_a": "best",
        "cases": [
            (0.1, {"Heading noise": 0.1}),
            (1.0, {"Heading noise": 1.0}),
            (3.0, {"Heading noise": 3.0}),
        ],
    },
    "wind": {
        "prefix": "7",
        "xlabel": r"Nominal Crosswind Speed $\overline{V}_w$ [m/s]",
        "short_title": "Crosswind Speed",
        "cte_limit": 50.0,
        "default_b_mode": "cause_effect",
        "legend_loc_a": "lower left",
        "cases": [
            (5.0,  {"Wind speed": 5.0,  "Wind direction": 90.0, "Wind speed noise": 1.0, "Wind direction noise": 3.0}),
            (10.0, {"Wind speed": 10.0, "Wind direction": 90.0, "Wind speed noise": 1.0, "Wind direction noise": 5.0}),
            (15.0, {"Wind speed": 15.0, "Wind direction": 90.0, "Wind speed noise": 1.0, "Wind direction noise": 5.0}),
        ],
    },
    "current": {
        "prefix": "10",
        "xlabel": r"Nominal Current Speed $V_c$ [m/s]",
        "short_title": "Current Speed",
        "cte_limit": 50.0,
        "default_b_mode": "cause_effect",
        "legend_loc_a": "upper left",
        "cases": [
            (0.5, {"Current speed": 0.5, "Current direction": 90.0, "Current noise sigma": 0.1}),
            (1.0, {"Current speed": 1.0, "Current direction": 90.0, "Current noise sigma": 0.1}),
            (1.5, {"Current speed": 1.5, "Current direction": 90.0, "Current noise sigma": 0.1}),
        ],
    },
    "wave": {
        "prefix": "13",
        "xlabel": r"Significant Wave Height $\overline{H}_s$ [m]",
        "short_title": "Wave Height",
        "cte_limit": 50.0,
        "default_b_mode": "cause_effect",
        "legend_loc_a": "upper left",
        "cases": [
            (0.5, {"Wave height": 0.5, "Wave direction": 90.0, "Wave height noise sigma": 0.3, "Wave direction noise sigma": 0.0}),
            (1.0, {"Wave height": 1.0, "Wave direction": 90.0, "Wave height noise sigma": 0.5, "Wave direction noise sigma": 0.0}),
            (2.0, {"Wave height": 2.0, "Wave direction": 90.0, "Wave height noise sigma": 0.5, "Wave direction noise sigma": 0.0}),
        ],
    },
}


# =============================================================================
# 1. METRIEKEN BEREKENEN (Identiek voor in-memory runs en bestaande CSV's)
# =============================================================================
def clean_data(df, time_col="t"):
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col, "x_true", "y_true"])
    return df.reset_index(drop=True)


def min_inter_vessel_distance(df_own, df_tgt):
    merged = pd.merge_asof(df_own, df_tgt, on="t", suffixes=("_own", "_tgt"), direction="nearest")
    dist = np.sqrt(
        (merged["x_true_own"] - merged["x_true_tgt"])**2 +
        (merged["y_true_own"] - merged["y_true_tgt"])**2
    )
    return float(dist.min())


def compute_metrics_from_dfs(df_own, df_t2, df_t4, df_base=None):
    df_own = clean_data(df_own, "t")
    df_t2 = clean_data(df_t2, "t")
    df_t4 = clean_data(df_t4, "t")

    dmin_colregs = min_inter_vessel_distance(df_own, df_t2)
    dmin_bpr = min_inter_vessel_distance(df_own, df_t4)

    delta_deg = np.abs(np.degrees(df_own["delta"].to_numpy(dtype=float)))
    sat_pct = float(100.0 * np.mean(delta_deg >= RUDDER_SAT_DEG))

    if df_base is not None:
        merged_b = pd.merge_asof(
            df_own[["t", "x_true", "y_true"]], df_base[["t", "y_true"]],
            on="t", suffixes=("", "_base"), direction="nearest"
        )
        abs_err = np.abs(merged_b["y_true"].to_numpy(dtype=float) - merged_b["y_true_base"].to_numpy(dtype=float))
        x_vals = merged_b["x_true"].to_numpy(dtype=float)
        y_vals = merged_b["y_true"].to_numpy(dtype=float)
    else:
        x_vals = df_own["x_true"].to_numpy(dtype=float)
        y_vals = df_own["y_true"].to_numpy(dtype=float)
        abs_err = np.abs(y_vals - (-2000.0))

    sea_mask = x_vals < INLAND_X_THRESHOLD
    inland_mask = x_vals >= INLAND_X_THRESHOLD
    grounding_mask = inland_mask & (np.abs(y_vals - (-2000.0)) >= 375.0)

    metrics = {
        "dmin_colregs": dmin_colregs,
        "dmin_bpr": dmin_bpr,
        "sat_pct": sat_pct,
        "max_abs_dy": float(np.max(abs_err)) if len(abs_err) > 0 else 0.0,
        "grounded": int(np.any(grounding_mask)),
    }

    for thr in CTE_THRESHOLDS_SAVED:
        tag = f"{int(thr)}m"
        exceed_mask = (abs_err > thr) | grounding_mask
        metrics[f"cte_{tag}_total_pct"] = float(100.0 * np.mean(exceed_mask))
        metrics[f"cte_{tag}_colregs_pct"] = float(100.0 * np.mean(exceed_mask[sea_mask])) if np.any(sea_mask) else 0.0
        metrics[f"cte_{tag}_bpr_pct"] = float(100.0 * np.mean(exceed_mask[inland_mask])) if np.any(inland_mask) else 0.0

    return metrics


def vessel_to_df(v):
    log_data = {
        "t": v.log_t,
        "x_true": v.log_x_true,
        "y_true": v.log_y_true,
        "delta": v.log_delta,
    }
    min_len = min(len(val) for val in log_data.values())
    return pd.DataFrame({k: val[:min_len] for k, val in log_data.items()})


# =============================================================================
# 2. ULTRA-SNELLE PURE-NUMPY WORKER (Geen Pygame, geen video, 100% gelijke fysica)
# =============================================================================
def load_navigation_map_once(csv_path):
    """Laadt navigation_map.csv 1x i.p.v. 2500x per run (exact gelijk aan mapper.create_map)."""
    x_data, y_data = [], []
    with open(csv_path, mode="r", newline="", encoding="utf-8") as infile:
        reader = csv.reader(infile)
        next(reader)
        for row in reader:
            x_str = row[1].strip().strip("[]")
            y_str = row[2].strip().strip("[]")
            x_data.append(np.array([float(x.strip()) for x in x_str.split(";")], dtype=float))
            y_data.append(np.array([float(y.strip()) for y in y_str.split(";")], dtype=float))
    min_map_x = float(min(arr.min() for arr in x_data)) if x_data else 0.0
    return x_data, y_data, min_map_x


def update_arrived_fast(vessels, times_to_draw):
    """Pure-NumPy equivalent van helper_utils.draw_vessels -> draw_route (alleen arrived-flag)."""
    for ii, instance in enumerate(vessels):
        if times_to_draw[ii] <= instance.time:
            dx = instance.route[0] - instance.y[3]
            dy = instance.route[1] - instance.y[4]
            k = int(np.argmin(dx * dx + dy * dy))
            instance.arrived = 0 if k < len(instance.route[0]) - 1 else 1


def update_bank_distances_fast(vessels, sim_scale, times_to_draw, map_x, map_y, min_map_x):
    """Pure-NumPy equivalent van helper_utils.calc_bank_distances (zonder Pygame-rendering)."""
    for ii, v in enumerate(vessels):
        if times_to_draw[ii] <= v.time:
            ship_x = sim_scale * v.ontology.x[-1]
            ship_y = -sim_scale * v.ontology.y[-1]
            psi_val = v.ontology.psi[-1]
            cond_3 = (abs(psi_val) < np.pi / 4.0) or (abs(psi_val - np.pi) < np.pi / 4.0)
            cond_4 = (abs(psi_val) >= np.pi / 4.0) or (abs(psi_val - np.pi) >= np.pi / 4.0)
            cond_5 = ship_x >= min_map_x

            for mm in range(len(map_x)):
                mx = map_x[mm]
                my = map_y[mm]
                cond_1 = (ship_x <= mx.max()) and (ship_x >= mx.min())
                cond_2 = (ship_y <= my.max()) and (ship_y >= my.min())
                if cond_1 and cond_3:
                    jj = int(np.argmin(np.abs(my - ship_y)))
                    if my[jj] > ship_y:
                        v.distance_from_bank1 = abs(my[jj] - ship_y) / sim_scale
                    else:
                        v.distance_from_bank2 = -abs(my[jj] - ship_y) / sim_scale
                elif cond_2 and cond_4 and cond_5:
                    jj = int(np.argmin(np.abs(mx - ship_x)))
                    if mx[jj] > ship_x:
                        v.distance_from_bank1 = abs(mx[jj] - ship_x) / sim_scale
                    else:
                        v.distance_from_bank2 = -abs(mx[jj] - ship_x) / sim_scale

            v.ontology.force_switch = [1, 1, 1, 0]


def run_fast_worker(cfg_path, out_dir, save_csv=False, base_csv_path=None):
    current_script_dir = os.path.dirname(os.path.abspath(__file__))
    path_to_src = os.path.join(current_script_dir, "src")
    if path_to_src not in sys.path:
        sys.path.insert(0, path_to_src)
        sys.path.insert(0, os.path.join(path_to_src, "modules"))
        sys.path.insert(0, os.path.join(path_to_src, "pipelines"))

    from owlready2 import get_ontology
    from traffic_planner import PID_controller
    from intel_guidance import Guidance_Reasoner, compute_LOS_ref_adaptive
    from helper_utils import read_vessels, export_simulation_data

    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)

    ontology = get_ontology(os.path.join(current_script_dir, "assets/database.xml")).load()
    vessels = read_vessels(
        os.path.join(current_script_dir, "assets/vessel_traffic.csv"),
        ontology,
        cfg["Sensor noise"], cfg["GPS noise"], cfg["Heading noise"],
        cfg["Wind speed"], cfg["Wind direction"], cfg["Wind speed noise"], cfg["Wind direction noise"],
        cfg["Current speed"], cfg["Current direction"], cfg["Current noise sigma"],
        cfg["Wave height"], cfg["Wave direction"], cfg["Wave height noise sigma"], cfg["Wave direction noise sigma"],
        current_script_dir, seed=cfg["Seed"]
    )

    times_to_draw = []
    with open(os.path.join(current_script_dir, "assets/vessel_traffic.csv"), mode="r", newline="", encoding="utf-8") as infile:
        reader = csv.reader(infile)
        next(reader)
        for row in reader:
            times_to_draw.append(float(row[7]))

    map_x, map_y, min_map_x = load_navigation_map_once(
        os.path.join(current_script_dir, "assets/navigation_map.csv")
    )

    for v in vessels:
        v.ontology.force_switch = [1, 1, 1, 0]

    sim_time = cfg["Simulation Time"]
    sim_scale = cfg["scale"]
    t_step = cfg["Time step"]
    sim_t = 0
    t1_idle = np.linspace(0, t_step, 40)

    while (sim_t < sim_time) and (vessels[0].y[3] <= vessels[0].route[0][-1]):
        for ii in range(len(vessels)):
            instance = vessels[ii]
            other_vessels = [v for v in vessels if v.type != instance.type]
            if (instance.time >= times_to_draw[ii]) and (instance.arrived != 1):
                Dref_route_own, _, _, _, _ = Guidance_Reasoner(
                    sim_t, instance, other_vessels, ontology, sim_scale, current_script_dir
                )
                psi_d = compute_LOS_ref_adaptive(instance, Dref_route_own, current_script_dir)
                instance.u.append(PID_controller(instance, psi_d, t_step))
                t1, y_zeta = instance.differential_algebraic_model(t_step)
            else:
                t1 = t1_idle
                y_zeta = [[instance.state[jj]] * 40 for jj in range(len(instance.state)) if jj != 5]
                psi_d = instance.state[-1]

            instance.dynamic_ontology_update(
                copy.deepcopy(y_zeta), copy.deepcopy(psi_d), copy.deepcopy(t1), copy.deepcopy(sim_t)
            )

        update_arrived_fast(vessels, times_to_draw)
        update_bank_distances_fast(vessels, sim_scale, times_to_draw, map_x, map_y, min_map_x)
        sim_t += t_step

    if save_csv:
        export_simulation_data(vessels, out_dir)

    # Bereken direct alle KPI's in het geheugen en sla op als kleine metrics.json
    by_type = {v.type: v for v in vessels}
    if all(k in by_type for k in ("Own", "Other2", "Other4")):
        df_base = None
        if base_csv_path and os.path.exists(base_csv_path):
            df_base = clean_data(pd.read_csv(base_csv_path), "t")
        metrics = compute_metrics_from_dfs(
            vessel_to_df(by_type["Own"]),
            vessel_to_df(by_type["Other2"]),
            vessel_to_df(by_type["Other4"]),
            df_base=df_base
        )
        metrics["seed"] = cfg["Seed"]
        with open(os.path.join(out_dir, "metrics.json"), "w", encoding="utf-8") as f:
            json.dump(metrics, f, indent=2)


# =============================================================================
# 3. PLOTTEN (Mean +/- 1 std + min-max uitersten voor N=30..50 runs)
# =============================================================================
def collect_stats(param_name, seeds, df_base=None):
    spec = PARAM_SPECS[param_name]
    prefix = spec["prefix"]
    thr_tag = f"{int(spec['cte_limit'])}m"

    records = []
    for step_idx, (val, _) in enumerate(spec["cases"], start=1):
        run_tag = f"run_{prefix}.{step_idx}"
        per_seed = []

        for seed in seeds:
            seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
            metrics_path = os.path.join(seed_dir, "metrics.json")
            own_csv = os.path.join(seed_dir, "Own.csv")

            m = None
            if os.path.exists(metrics_path):
                with open(metrics_path, "r", encoding="utf-8") as f:
                    m = json.load(f)
            elif os.path.exists(own_csv):
                # Automatisch hergebruik van bestaande CSV's uit eerdere runs (bijv. seeds 42..46)
                m = compute_metrics_from_dfs(
                    pd.read_csv(own_csv),
                    pd.read_csv(os.path.join(seed_dir, "Other2.csv")),
                    pd.read_csv(os.path.join(seed_dir, "Other4.csv")),
                    df_base=df_base
                )
                m["seed"] = seed
                with open(metrics_path, "w", encoding="utf-8") as f:
                    json.dump(m, f, indent=2)

            if m is not None:
                per_seed.append({
                    "dmin_colregs": m["dmin_colregs"],
                    "dmin_bpr": m["dmin_bpr"],
                    "sat_pct": m["sat_pct"],
                    "cte_total_pct": m[f"cte_{thr_tag}_total_pct"],
                    "cte_colregs_pct": m[f"cte_{thr_tag}_colregs_pct"],
                    "cte_bpr_pct": m[f"cte_{thr_tag}_bpr_pct"],
                    "max_abs_dy": m.get("max_abs_dy", np.nan),
                    "grounded": m.get("grounded", 0),
                })

        if not per_seed:
            continue

        df_s = pd.DataFrame(per_seed)
        row = {
            "param": param_name,
            "run": run_tag,
            "x": val,
            "n_seeds": len(per_seed),
            "grounded_pct": float(100.0 * df_s["grounded"].mean()),
        }
        for col in ["dmin_colregs", "dmin_bpr", "sat_pct", "cte_total_pct", "cte_colregs_pct", "cte_bpr_pct", "max_abs_dy"]:
            vals = df_s[col].to_numpy(dtype=float)
            row[f"{col}_mean"] = float(np.mean(vals))
            row[f"{col}_std"] = float(np.std(vals, ddof=1 if len(vals) > 1 else 0))
            row[f"{col}_min"] = float(np.min(vals))
            row[f"{col}_p05"] = float(np.percentile(vals, 5))
            row[f"{col}_p95"] = float(np.percentile(vals, 95))
            row[f"{col}_max"] = float(np.max(vals))
        records.append(row)

    if not records:
        return pd.DataFrame()
    return pd.DataFrame(records).sort_values("x").reset_index(drop=True)


def plot_with_band_and_extremes(ax, x, mean, std, vmin, vmax, color, linestyle, marker, label, clip_min=None, clip_max=None):
    lo_std = mean - std
    hi_std = mean + std
    lo_ext = vmin.copy()
    hi_ext = vmax.copy()

    if clip_min is not None:
        lo_std = np.clip(lo_std, clip_min, None)
        lo_ext = np.clip(lo_ext, clip_min, None)
    if clip_max is not None:
        hi_std = np.clip(hi_std, None, clip_max)
        hi_ext = np.clip(hi_ext, None, clip_max)

    # Buitenste zeer lichte band + dunne stippellijn voor min-max extremen
    if np.any(hi_ext > lo_ext):
        ax.fill_between(x, lo_ext, hi_ext, color=color, alpha=0.07, linewidth=0)
        ax.plot(x, lo_ext, color=color, linestyle=":", linewidth=0.9, alpha=0.55)
        ax.plot(x, hi_ext, color=color, linestyle=":", linewidth=0.9, alpha=0.55)

    # Binnenste band voor mean +/- 1 std
    if np.any(std > 0):
        ax.fill_between(x, lo_std, hi_std, color=color, alpha=0.22, linewidth=0)

    # Hoofdlijn (mean)
    ax.plot(x, mean, color=color, linestyle=linestyle, marker=marker, markersize=6, linewidth=2.0, label=label)


def draw_panel_a(ax, stats, spec, title=None):
    plot_with_band_and_extremes(
        ax, stats["x"],
        stats["dmin_colregs_mean"], stats["dmin_colregs_std"],
        stats["dmin_colregs_min"], stats["dmin_colregs_max"],
        color="darkblue", linestyle="-", marker="o",
        label=r"COLREGs encounter (mean $\pm 1\sigma$)", clip_min=0
    )
    plot_with_band_and_extremes(
        ax, stats["x"],
        stats["dmin_bpr_mean"], stats["dmin_bpr_std"],
        stats["dmin_bpr_min"], stats["dmin_bpr_max"],
        color="mediumvioletred", linestyle="--", marker="s",
        label=r"BPR encounter (mean $\pm 1\sigma$)", clip_min=0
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

    handles, labels = ax.get_legend_handles_labels()
    handles.append(Line2D([0], [0], color="gray", linestyle=":", linewidth=1.0, alpha=0.8))
    labels.append("Min–max extremes (outer band)")
    ax.legend(handles, labels, loc=spec["legend_loc_a"], framealpha=0.95, edgecolor="gray")


def draw_panel_b(ax, stats, spec, plot_b_mode, title="(b)"):
    cte_limit = spec["cte_limit"]
    if plot_b_mode == "env_split":
        plot_with_band_and_extremes(
            ax, stats["x"],
            stats["cte_colregs_pct_mean"], stats["cte_colregs_pct_std"],
            stats["cte_colregs_pct_min"], stats["cte_colregs_pct_max"],
            color="darkblue", linestyle="-", marker="o",
            label=rf"COLREGs (Open Sea): $|\Delta y| > {cte_limit:g}$ m", clip_min=0, clip_max=100
        )
        plot_with_band_and_extremes(
            ax, stats["x"],
            stats["cte_bpr_pct_mean"], stats["cte_bpr_pct_std"],
            stats["cte_bpr_pct_min"], stats["cte_bpr_pct_max"],
            color="mediumvioletred", linestyle="--", marker="s",
            label=rf"BPR (Inland): $|\Delta y| > {cte_limit:g}$ m", clip_min=0, clip_max=100
        )
        ax.set_ylabel(rf"Time Exceeding Cross-Track Limit ($|\Delta y| > {cte_limit:g}$ m) [%]")
    else:
        plot_with_band_and_extremes(
            ax, stats["x"],
            stats["cte_total_pct_mean"], stats["cte_total_pct_std"],
            stats["cte_total_pct_min"], stats["cte_total_pct_max"],
            color="mediumvioletred", linestyle="--", marker="s",
            label=rf"Cross-Track Exceedance ($|\Delta y| > {cte_limit:g}$ m)", clip_min=0, clip_max=100
        )
        plot_with_band_and_extremes(
            ax, stats["x"],
            stats["sat_pct_mean"], stats["sat_pct_std"],
            stats["sat_pct_min"], stats["sat_pct_max"],
            color="darkblue", linestyle="-", marker="o",
            label=rf"Rudder Saturation ($|\delta| \geq {RUDDER_SAT_DEG:g}^\circ$)", clip_min=0, clip_max=100
        )
        ax.set_ylabel("Cross-Track Exceedance / Rudder Saturation [%]")

    ax.set_title(title)
    ax.set_xlabel(spec["xlabel"])
    ax.set_ylim(-2, 105)
    ax.set_yticks(np.arange(0, 101, 10))
    ax.set_xticks(stats["x"])

    handles, labels = ax.get_legend_handles_labels()
    handles.append(Line2D([0], [0], color="gray", linestyle=":", linewidth=1.0, alpha=0.8))
    labels.append("Min–max extremes (outer band)")
    ax.legend(handles, labels, loc="upper left", framealpha=0.95, edgecolor="gray")


def generate_plots(selected_params, seeds, df_base, mode_override=None, show_plots=False):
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

    save_dir = os.path.join(OUTPUT_ROOT, "sensitivity_curves")
    os.makedirs(save_dir, exist_ok=True)
    n_target = len(seeds)
    all_stats = []

    for param_name in selected_params:
        spec = PARAM_SPECS[param_name]
        stats = collect_stats(param_name, seeds, df_base=df_base)
        if stats.empty:
            print(f"[{param_name}] Geen data gevonden, overgeslagen.")
            continue

        all_stats.append(stats)
        n_actual = int(stats["n_seeds"].min())
        plot_b_mode = mode_override if mode_override is not None else spec["default_b_mode"]

        print(f"\n=== {param_name.upper()} (N={n_actual} runs/level, mode='{plot_b_mode}') ===")
        cols_preview = [
            "run", "x", "n_seeds",
            "dmin_colregs_mean", "dmin_colregs_min",
            "dmin_bpr_mean", "dmin_bpr_min",
            "sat_pct_mean", "cte_total_pct_mean", "grounded_pct"
        ]
        print(stats[cols_preview].to_string(index=False, float_format=lambda v: f"{v:.2f}"))

        # 1. Losse WARRANT Plot (a)
        fig_a, ax_a = plt.subplots(figsize=(7.5, 5.2))
        draw_panel_a(
            ax_a, stats, spec,
            title=f"Minimum Inter-Vessel Distance vs. {spec['short_title']} (N = {n_actual} runs/level)"
        )
        fig_a.tight_layout()
        warrant_path = os.path.join(save_dir, f"WARRANT_plot_a_{param_name}_N{n_actual}.png")
        fig_a.savefig(warrant_path, dpi=300, bbox_inches="tight")
        print(f"  -> Opgeslagen: {warrant_path}")

        # 2. Volledige 2-paneels verslagfiguur (a & b)
        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2))
        draw_panel_a(ax1, stats, spec, title="(a)")
        draw_panel_b(ax2, stats, spec, plot_b_mode=plot_b_mode, title="(b)")
        fig.tight_layout()
        combined_path = os.path.join(save_dir, f"sensitivity_run_{spec['prefix']}_{param_name}_N{n_actual}.png")
        fig.savefig(combined_path, dpi=300, bbox_inches="tight")
        print(f"  -> Opgeslagen: {combined_path}")

        if show_plots:
            plt.show()
        else:
            plt.close(fig_a)
            plt.close(fig)

    if all_stats:
        summary_df = pd.concat(all_stats, ignore_index=True)
        summary_csv = os.path.join(save_dir, f"summary_exhaustive_N{n_target}.csv")
        summary_df.to_csv(summary_csv, index=False)
        print(f"\nAlle uitgebreide statistieken (mean, std, min, p05, p95, max) opgeslagen in:\n  {summary_csv}")


# =============================================================================
# 4. PARALLELLE BATCH-ORCHESTRATIE
# =============================================================================
def ensure_baseline_run0(script_path, worker_env):
    """Zorgt dat output/run_0/Own.csv bestaat als referentiebaan voor |Delta y|."""
    run0_dir = os.path.join(OUTPUT_ROOT, "run_0")
    base_csv = os.path.join(run0_dir, "Own.csv")
    if os.path.exists(base_csv):
        return base_csv

    print("output/run_0/Own.csv niet gevonden -> draai eerst deterministische baseline (Run 0)...")
    os.makedirs(run0_dir, exist_ok=True)
    cfg = copy.deepcopy(BASE_CONFIG)
    cfg["Seed"] = START_SEED
    cfg_path = os.path.join(run0_dir, "SimParam_used.json")
    with open(cfg_path, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=4)

    proc = subprocess.run(
        [sys.executable, script_path, "--worker", cfg_path, run0_dir, "1", ""],
        stdout=subprocess.DEVNULL, env=worker_env
    )
    if proc.returncode != 0:
        raise RuntimeError(f"Baseline Run 0 mislukt met exit code {proc.returncode}.")
    print("Baseline Run 0 afgerond.\n")
    return base_csv


def main():
    # Interne worker-aanroep voor volledig geïsoleerde uitvoering per run
    if len(sys.argv) == 6 and sys.argv[1] == "--worker":
        run_fast_worker(
            cfg_path=sys.argv[2],
            out_dir=sys.argv[3],
            save_csv=(sys.argv[4] == "1"),
            base_csv_path=(sys.argv[5] if sys.argv[5] else None),
        )
        return

    default_workers = max(1, (os.cpu_count() or 2) - 2)
    parser = argparse.ArgumentParser(description="Parallelle multi-seed gevoeligheidsanalyse (alle 5 verstoringen).")
    parser.add_argument("--n-runs", type=int, default=30,
                        help="Aantal seeds per niveau (standaard: 30; aanbeveling Nikos: 30-50).")
    parser.add_argument("--workers", type=int, default=default_workers,
                        help=f"Aantal parallelle CPU-processen (standaard: {default_workers}).")
    parser.add_argument("--only", nargs="+", choices=list(PARAM_SPECS.keys()), default=None,
                        help="Beperk tot specifieke parameters (standaard: alle 5).")
    parser.add_argument("--mode", choices=["env_split", "cause_effect"], default=None,
                        help="Optionele override voor Plot (b) stijl.")
    parser.add_argument("--save-csv", action="store_true",
                        help="Sla ook volledige CSV-tijdreeksen op (kost veel schijfruimte; standaard alleen metrics.json).")
    parser.add_argument("--plot-only", action="store_true",
                        help="Sla simulaties over en genereer alleen de plots en samenvattende CSV.")
    parser.add_argument("--show", action="store_true",
                        help="Toon plots direct op scherm.")
    args = parser.parse_args()

    selected = args.only if args.only is not None else list(PARAM_SPECS.keys())
    seeds = list(range(START_SEED, START_SEED + args.n_runs))
    script_path = os.path.abspath(__file__)

    # Voorkom BLAS/OpenMP thread-oversubscription bij parallelle subprocessen
    worker_env = os.environ.copy()
    worker_env["OMP_NUM_THREADS"] = "1"
    worker_env["OPENBLAS_NUM_THREADS"] = "1"
    worker_env["MKL_NUM_THREADS"] = "1"
    worker_env["NUMEXPR_NUM_THREADS"] = "1"

    base_csv = ensure_baseline_run0(script_path, worker_env)
    df_base = clean_data(pd.read_csv(base_csv), "t")

    if not args.plot_only:
        # Bouw takenlijst en sla al voltooide runs (metrics.json of bestaande Own.csv) over
        tasks = []
        skipped_existing = 0
        converted_csv = 0

        for param_name in selected:
            spec = PARAM_SPECS[param_name]
            prefix = spec["prefix"]
            for step_idx, (val, overrides) in enumerate(spec["cases"], start=1):
                run_tag = f"run_{prefix}.{step_idx}"
                for seed in seeds:
                    seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
                    metrics_path = os.path.join(seed_dir, "metrics.json")
                    own_csv = os.path.join(seed_dir, "Own.csv")

                    if os.path.exists(metrics_path):
                        skipped_existing += 1
                        continue
                    if os.path.exists(own_csv):
                        # Hergebruik oude CSV's direct zonder opnieuw te simuleren
                        m = compute_metrics_from_dfs(
                            pd.read_csv(own_csv),
                            pd.read_csv(os.path.join(seed_dir, "Other2.csv")),
                            pd.read_csv(os.path.join(seed_dir, "Other4.csv")),
                            df_base=df_base
                        )
                        m["seed"] = seed
                        with open(metrics_path, "w", encoding="utf-8") as f:
                            json.dump(m, f, indent=2)
                        converted_csv += 1
                        continue

                    os.makedirs(seed_dir, exist_ok=True)
                    cfg = copy.deepcopy(BASE_CONFIG)
                    cfg["Seed"] = seed
                    cfg.update(overrides)
                    cfg_path = os.path.join(seed_dir, "SimParam_used.json")
                    with open(cfg_path, "w", encoding="utf-8") as f:
                        json.dump(cfg, f, indent=4)
                    tasks.append((param_name, run_tag, val, seed, cfg_path, seed_dir))

        total_planned = len(tasks) + skipped_existing + converted_csv
        print("==========================================================================")
        print(f"Exhaustive Sensitivity Run | Parameters: {selected}")
        print(f"Seeds per niveau : {args.n_runs} ({seeds[0]}..{seeds[-1]}) | Parallel workers: {args.workers}")
        print(f"Totaal runs      : {total_planned} | Al klaar/hergebruikt: {skipped_existing + converted_csv} | Te draaien: {len(tasks)}")
        print("==========================================================================\n")

        if tasks:
            lock = threading.Lock()
            completed = 0
            failed = 0
            t_batch_start = time.time()

            def execute_task(task):
                param_name, run_tag, val, seed, cfg_path, seed_dir = task
                t0 = time.time()
                proc = subprocess.run(
                    [sys.executable, script_path, "--worker", cfg_path, seed_dir,
                     "1" if args.save_csv else "0", base_csv],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                    env=worker_env
                )
                dt = time.time() - t0
                return param_name, run_tag, val, seed, proc.returncode, dt

            try:
                with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as executor:
                    futures = [executor.submit(execute_task, t) for t in tasks]
                    for fut in concurrent.futures.as_completed(futures):
                        param_name, run_tag, val, seed, rc, dt = fut.result()
                        with lock:
                            completed += 1
                            if rc != 0:
                                failed += 1
                            elapsed = time.time() - t_batch_start
                            rate = completed / elapsed if elapsed > 0 else 0
                            eta_min = ((len(tasks) - completed) / rate) / 60.0 if rate > 0 else 0.0
                            pct = 100.0 * completed / len(tasks)
                            status = "OK" if rc == 0 else f"FOUT({rc})"
                            print(
                                f"[{completed:4d}/{len(tasks)} | {pct:5.1f}%] "
                                f"{param_name:7s} {run_tag:8s} (val={val:<4g}, seed={seed}) -> {status} ({dt:4.1f}s) | "
                                f"ETA: {eta_min:4.1f} min",
                                flush=True
                            )
            except KeyboardInterrupt:
                print("\n[Onderbroken] Alle tot nu toe voltooide runs zijn veilig opgeslagen in metrics.json.")
                print("Start het commando later opnieuw om verder te gaan waar je gebleven was.")
                return

            total_min = (time.time() - t_batch_start) / 60.0
            print(f"\nBatch klaar in {total_min:.1f} min ({completed - failed} OK, {failed} fouten).")

    print("\nPlots en statistieken worden gegenereerd...")
    generate_plots(selected, seeds, df_base=df_base, mode_override=args.mode, show_plots=args.show)


if __name__ == "__main__":
    main()