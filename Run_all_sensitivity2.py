"""
Multi-seed gevoeligheidsanalyse (zonder video) voor Heading Noise, Stroming, Golven (en optioneel Wind)
met de exacte parameterwaarden uit Tabel 5.1 van het verslag.

- Overschrijft NOOIT je originele output/run_0 t/m run_15 of run_1.1 t/m run_1.6.
- Gebruikt 5 vaste seeds [42, 43, 44, 45, 46] voor gemiddelde +/- 1 std banden.
- Slaat per verstoring direct de 2-paneels plot op in output/sensitivity_curves/.

Gebruik:
    python multi_disturbance_sensitivity.py                  # Draait alle gekozen parameters
    python multi_disturbance_sensitivity.py --only current wave
"""
import argparse
import copy
import csv
import json
import os
import subprocess
import sys
import time
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# =============================================================================
# INSTELLINGEN
# =============================================================================
# Kies welke parameters je wilt draaien (haal "wind" weg als je die nu wilt overslaan)
PARAMS_TO_RUN = ["heading", "current", "wave", "wind"]

OUTPUT_ROOT = "output"
SEEDS = [42, 43, 44, 45, 46]   # 5 vaste seeds (15 runs per parameter)
RHO_S = 10.67 / 2              # Veiligheidsgrens B/2 = 5.335 m
RUDDER_SAT_DEG = 34.5          # Roerverzadiging drempel [deg]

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

# Exacte scenario-instellingen uit Tabel 5.1
SWEEPS = {
    "heading": {
        "prefix": "4",  # output/run_4.1, run_4.2, run_4.3
        "xlabel": r"Heading Sensor Noise $\sigma_{\psi}$ [deg]",
        "cte_limit": 5.0,
        "cases": [
            (0.1, {"Heading noise": 0.1}),
            (1.0, {"Heading noise": 1.0}),
            (3.0, {"Heading noise": 3.0}),
        ],
    },
    "wind": {
        "prefix": "7",  # output/run_7.1, run_7.2, run_7.3
        "xlabel": r"Nominal Crosswind Speed $\overline{V}_w$ [m/s]",
        "cte_limit": 50.0,
        "cases": [
            (5.0,  {"Wind speed": 5.0,  "Wind direction": 90.0, "Wind speed noise": 1.0, "Wind direction noise": 3.0}),
            (10.0, {"Wind speed": 10.0, "Wind direction": 90.0, "Wind speed noise": 1.0, "Wind direction noise": 5.0}),
            (15.0, {"Wind speed": 15.0, "Wind direction": 90.0, "Wind speed noise": 1.0, "Wind direction noise": 5.0}),
        ],
    },
    "current": {
        "prefix": "10",  # output/run_10.1, run_10.2, run_10.3
        "xlabel": r"Nominal Current Speed $V_c$ [m/s]",
        "cte_limit": 50.0,
        "cases": [
            (0.5, {"Current speed": 0.5, "Current direction": 90.0, "Current noise sigma": 0.1}),
            (1.0, {"Current speed": 1.0, "Current direction": 90.0, "Current noise sigma": 0.1}),
            (1.5, {"Current speed": 1.5, "Current direction": 90.0, "Current noise sigma": 0.1}),
        ],
    },
    "wave": {
        "prefix": "13",  # output/run_13.1, run_13.2, run_13.3
        "xlabel": r"Significant Wave Height $\overline{H}_s$ [m]",
        "cte_limit": 50.0,
        "cases": [
            (0.5, {"Wave height": 0.5, "Wave direction": 90.0, "Wave height noise sigma": 0.3, "Wave direction noise sigma": 0.0}),
            (1.0, {"Wave height": 1.0, "Wave direction": 90.0, "Wave height noise sigma": 0.5, "Wave direction noise sigma": 0.0}),
            (2.0, {"Wave height": 2.0, "Wave direction": 90.0, "Wave height noise sigma": 0.5, "Wave direction noise sigma": 0.0}),
        ],
    },
}


# =============================================================================
# 1. SNELLE SIMULATIE-WORKER (Geen video, schoon subproces per run)
# =============================================================================
def run_fast_worker(cfg_path, out_dir):
    current_script_dir = os.path.dirname(os.path.abspath(__file__))
    path_to_src = os.path.join(current_script_dir, "src")
    if path_to_src not in sys.path:
        sys.path.insert(0, path_to_src)
        sys.path.insert(0, os.path.join(path_to_src, "modules"))
        sys.path.insert(0, os.path.join(path_to_src, "pipelines"))

    os.environ["SDL_VIDEODRIVER"] = "dummy"

    import pygame
    from owlready2 import get_ontology
    from traffic_planner import PID_controller
    from intel_guidance import Guidance_Reasoner, compute_LOS_ref_adaptive
    from mapper import create_map
    from helper_utils import read_vessels, draw_vessels, calc_bank_distances, export_simulation_data

    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)

    pygame.init()
    screen = pygame.display.set_mode((1200, 800))
    font = pygame.font.SysFont("Consolas", 25)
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

    for v in vessels:
        v.ontology.force_switch = [1, 1, 1, 0]

    sim_time = cfg["Simulation Time"]
    sim_scale = cfg["scale"]
    t_step = cfg["Time step"]
    sim_t = 0
    d_safe = 0

    while (sim_t < sim_time) and (vessels[0].y[3] <= vessels[0].route[0][-1]):
        for ii in range(len(vessels)):
            instance = vessels[ii]
            other_vessels = [v for v in vessels if v.type != instance.type]
            if (instance.time >= times_to_draw[ii]) and (instance.arrived != 1):
                Dref_route_own, _, d_safe, _, _ = Guidance_Reasoner(
                    sim_t, instance, other_vessels, ontology, sim_scale, current_script_dir
                )
                psi_d = compute_LOS_ref_adaptive(instance, Dref_route_own, current_script_dir)
                instance.u.append(PID_controller(instance, psi_d, t_step))
                t1, y_zeta = instance.differential_algebraic_model(t_step)
            else:
                t1 = np.linspace(0, t_step, 40)
                y_zeta = [[instance.state[jj]] * np.shape(t1)[0] for jj in range(len(instance.state)) if jj != 5]
                psi_d = instance.state[-1]

            instance.dynamic_ontology_update(
                copy.deepcopy(y_zeta), copy.deepcopy(psi_d), copy.deepcopy(t1), copy.deepcopy(sim_t)
            )

        x_map, y_map = create_map(screen, font, os.path.join(current_script_dir, "assets/navigation_map.csv"), vessels[0])
        draw_vessels(screen, vessels, sim_scale, d_safe, sim_t, times_to_draw)
        calc_bank_distances(screen, vessels, sim_scale, sim_t, times_to_draw, x_map, y_map)
        sim_t += t_step

    export_simulation_data(vessels, out_dir)
    pygame.quit()


# =============================================================================
# 2. ANALYSE & PLOTTEN
# =============================================================================
def clean_data(df, time_col="t"):
    df = df.sort_values(by=time_col)
    df = df[df[time_col] > 0]
    df = df.replace([np.inf, -np.inf], np.nan).dropna(subset=[time_col, "x_true", "y_true"])
    return df.reset_index(drop=True)


def min_safety_margin(df_own, df_tgt):
    merged = pd.merge_asof(df_own, df_tgt, on="t", suffixes=("_own", "_tgt"), direction="nearest")
    dist = np.sqrt(
        (merged["x_true_own"] - merged["x_true_tgt"])**2 +
        (merged["y_true_own"] - merged["y_true_tgt"])**2
    )
    return float(dist.min() - RHO_S)


def evaluate_run(run_dir, cte_limit, df_base=None):
    df_own = clean_data(pd.read_csv(os.path.join(run_dir, "Own.csv")), "t")
    df_t2 = clean_data(pd.read_csv(os.path.join(run_dir, "Other2.csv")), "t")
    df_t4 = clean_data(pd.read_csv(os.path.join(run_dir, "Other4.csv")), "t")

    margin_t2 = min_safety_margin(df_own, df_t2)
    margin_t4 = min_safety_margin(df_own, df_t4)

    delta_deg = np.abs(np.degrees(df_own["delta"]))
    sat_pct = float(100.0 * np.mean(delta_deg >= RUDDER_SAT_DEG))

    # Pad-afwijking t.o.v. Baseline Run 0 of buiten kanaaloever (|y + 2000| >= 375 m bij x >= 3000)
    inland_mask = df_own["x_true"] >= 3000.0
    grounding_mask = inland_mask & (np.abs(df_own["y_true"] - (-2000.0)) >= 375.0)

    if df_base is not None:
        merged_b = pd.merge_asof(
            df_own[["t", "y_true"]], df_base[["t", "y_true"]],
            on="t", suffixes=("", "_base"), direction="nearest"
        )
        dev_mask = np.abs(merged_b["y_true"] - merged_b["y_true_base"]) > cte_limit
    else:
        dev_mask = np.abs(df_own["y_true"] - (-2000.0)) > (cte_limit + 60.0)

    viol_pct = float(100.0 * np.mean(dev_mask | grounding_mask))

    return {
        "margin_t2": margin_t2,
        "margin_t4": margin_t4,
        "sat_pct": sat_pct,
        "viol_pct": viol_pct,
    }


def plot_with_band(ax, x, mean, std, color, linestyle, marker, label, clip_min=None, clip_max=None):
    lower = mean - std
    upper = mean + std
    if clip_min is not None:
        lower = np.clip(lower, clip_min, None)
    if clip_max is not None:
        upper = np.clip(upper, None, clip_max)

    ax.plot(x, mean, color=color, linestyle=linestyle, marker=marker, markersize=5, linewidth=1.8, label=label)
    ax.fill_between(x, lower, upper, color=color, alpha=0.18, linewidth=0)


def generate_plot_for_param(param_name, df_base=None):
    plt.rcParams.update({
        "font.family": "serif",
        "font.size": 12,
        "axes.labelsize": 13,
        "axes.titlesize": 13,
        "legend.fontsize": 10,
        "axes.grid": True,
        "grid.linestyle": ":",
        "grid.alpha": 0.4,
    })

    spec = SWEEPS[param_name]
    prefix = spec["prefix"]
    cte_limit = spec["cte_limit"]

    records = []
    for step_idx, (val, _) in enumerate(spec["cases"], start=1):
        run_tag = f"run_{prefix}.{step_idx}"
        per_seed = []
        for seed in SEEDS:
            seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
            if os.path.exists(os.path.join(seed_dir, "Own.csv")):
                per_seed.append(evaluate_run(seed_dir, cte_limit=cte_limit, df_base=df_base))

        if not per_seed:
            continue

        df_s = pd.DataFrame(per_seed)
        row = {"param": param_name, "run": run_tag, "x": val, "n_seeds": len(per_seed)}
        for col in ["margin_t2", "margin_t4", "sat_pct", "viol_pct"]:
            row[f"{col}_mean"] = df_s[col].mean()
            row[f"{col}_std"] = df_s[col].std(ddof=0)
        records.append(row)

    if not records:
        print(f"Geen data gevonden voor '{param_name}'.")
        return None

    stats = pd.DataFrame(records).sort_values("x").reset_index(drop=True)
    print(f"\n================ SAMENVATTING: {param_name.upper()} ================")
    print(stats.drop(columns=["param"]).to_string(index=False, float_format=lambda v: f"{v:.2f}"))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2))

    # --- Paneel (a): Minimale Veiligheidsmarge ---
    plot_with_band(ax1, stats["x"], stats["margin_t2_mean"], stats["margin_t2_std"],
                   color="darkblue", linestyle="-", marker="o", label="Own vs. Target 2")
    plot_with_band(ax1, stats["x"], stats["margin_t4_mean"], stats["margin_t4_std"],
                   color="mediumvioletred", linestyle="--", marker="o", label="Own vs. Target 4")
    ax1.axhline(0.0, color="red", linestyle=":", linewidth=1.5, label=r"Collision Boundary ($\rho_s = 5.34$ m)")
    ax1.set_title("(a)")
    ax1.set_xlabel(spec["xlabel"])
    ax1.set_ylabel(r"Minimum Safety Margin $d - \rho_s$ [m]")
    ax1.set_xticks(stats["x"])
    ax1.legend(loc="best", framealpha=0.95)

    # --- Paneel (b): Veiligheidscriteria in % ---
    viol_label = (
        rf"Path Deviation ($|\Delta y| > {cte_limit:g}$ m) [%]"
        if param_name == "heading"
        else rf"Path/Bank Violation ($|\Delta y| > {cte_limit:g}$ m) [%]"
    )
    plot_with_band(ax2, stats["x"], stats["viol_pct_mean"], stats["viol_pct_std"],
                   color="mediumvioletred", linestyle="--", marker="o",
                   label=viol_label, clip_min=0, clip_max=100)
    plot_with_band(ax2, stats["x"], stats["sat_pct_mean"], stats["sat_pct_std"],
                   color="darkblue", linestyle="-", marker="o",
                   label=rf"Rudder Saturation ($|\delta| \geq {RUDDER_SAT_DEG:g}^\circ$) [%]", clip_min=0, clip_max=100)
    ax2.set_title("(b)")
    ax2.set_xlabel(spec["xlabel"])
    ax2.set_ylabel("Safety Criterion Violation / Saturation [%]")
    ax2.set_ylim(-2, 105)
    ax2.set_yticks(np.arange(0, 101, 10))
    ax2.set_xticks(stats["x"])
    ax2.legend(loc="best", framealpha=0.95)

    plt.tight_layout()
    save_dir = os.path.join(OUTPUT_ROOT, "sensitivity_curves")
    os.makedirs(save_dir, exist_ok=True)
    save_path = os.path.join(save_dir, f"sensitivity_run_{prefix}_{param_name}.png")
    plt.savefig(save_path, dpi=300)
    print(f"Plot opgeslagen: {save_path}")
    plt.close(fig)
    return stats


# =============================================================================
# 3. HOOFDPROGRAMMA
# =============================================================================
def main():
    # Interne worker-aanroep (voor geïsoleerd subproces per simulatie)
    if len(sys.argv) == 4 and sys.argv[1] == "--worker":
        run_fast_worker(cfg_path=sys.argv[2], out_dir=sys.argv[3])
        return

    parser = argparse.ArgumentParser(description="Multi-seed gevoeligheidsanalyse zonder video.")
    parser.add_argument("--only", nargs="+", choices=list(SWEEPS.keys()), default=None,
                        help="Draai alleen specifieke parameters (bijv. --only heading current wave).")
    parser.add_argument("--plot-only", action="store_true",
                        help="Sla simulaties over en maak alleen opnieuw de plots uit bestaande CSV's.")
    args = parser.parse_args()

    selected = args.only if args.only is not None else PARAMS_TO_RUN
    total = sum(len(SWEEPS[p]["cases"]) * len(SEEDS) for p in selected)
    done = 0
    t_all = time.time()

    if not args.plot_only:
        print(f"Start sweeps (geen video) | Parameters: {selected} | Seeds: {SEEDS} | Totaal: {total} runs\n")
        for param_name in selected:
            spec = SWEEPS[param_name]
            prefix = spec["prefix"]
            for step_idx, (val, overrides) in enumerate(spec["cases"], start=1):
                run_tag = f"run_{prefix}.{step_idx}"
                for seed in SEEDS:
                    done += 1
                    seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
                    if os.path.exists(os.path.join(seed_dir, "Own.csv")):
                        print(f"[{done:2d}/{total}] Overgeslagen (bestaat al): {seed_dir}")
                        continue

                    os.makedirs(seed_dir, exist_ok=True)
                    cfg = copy.deepcopy(BASE_CONFIG)
                    cfg["Seed"] = seed
                    cfg.update(overrides)
                    cfg_path = os.path.join(seed_dir, "SimParam_used.json")
                    with open(cfg_path, "w", encoding="utf-8") as f:
                        json.dump(cfg, f, indent=4)

                    t0 = time.time()
                    print(f"[{done:2d}/{total}] Draaien: {param_name} | {run_tag} (val={val}, seed={seed}) ...", flush=True)
                    proc = subprocess.run(
                        [sys.executable, os.path.abspath(__file__), "--worker", cfg_path, seed_dir],
                        stdout=subprocess.DEVNULL
                    )
                    dt = time.time() - t0
                    status = "Klaar" if proc.returncode == 0 else f"FOUT (code {proc.returncode})"
                    print(f"          -> {status} in {dt:.1f} s")

        print(f"\nAlle simulaties klaar in {(time.time() - t_all) / 60:.1f} min. Plots worden gegenereerd...")

    base_path = os.path.join(OUTPUT_ROOT, "run_0", "Own.csv")
    df_base = clean_data(pd.read_csv(base_path), "t") if os.path.exists(base_path) else None

    all_stats = []
    for param_name in selected:
        st = generate_plot_for_param(param_name, df_base=df_base)
        if st is not None:
            all_stats.append(st)

    if all_stats:
        summary_df = pd.concat(all_stats, ignore_index=True)
        summary_csv = os.path.join(OUTPUT_ROOT, "sensitivity_curves", "summary_all_sweeps.csv")
        summary_df.to_csv(summary_csv, index=False)
        print(f"\nAlle samenvattende cijfers opgeslagen in: {summary_csv}")


if __name__ == "__main__":
    main()