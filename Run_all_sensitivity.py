"""
Standalone test- en plotscript voor een multi-seed gevoeligheidsanalyse (zonder video).
- Draait run_1.1 t/m run_1.6 met 5 vaste seeds (overschrijft run_0 t/m run_15 niet).
- Plot direct na afloop de 2-paneels gevoeligheidscurve met gemiddelde +/- 1 std band.

Gebruik:
    python sensor_noise_sensitivity.py
"""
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
# INSTELLINGEN (pas alleen dit blok aan als je later een andere parameter test)
# =============================================================================
RUN_PREFIX = "1"                                  # Maakt output/run_1.1, run_1.2, ...
PARAM_JSON_KEY = "GPS noise"                      # Bijv. "GPS noise", "Heading noise", of "Sensor noise"
PARAM_VALUES = [0.1, 2.0, 4.0, 6.0, 8.0, 10.0]    # X-as waarden voor run_1.1 t/m run_1.6
X_LABEL = r"GPS Position Noise $\sigma_{\mathrm{GPS}}$ [m]"
OUTPUT_ROOT = "output"
SEEDS = [42, 43, 44, 45, 46]                      # 5 vaste seeds voor gemiddelde + schaduwband

# Veiligheidscriteria voor de plots
RHO_S = 10.67 / 2                                 # Botsingsgrens B/2 = 5.335 m
CTE_LIMIT_M = 5.0                                 # Drempelwaarde pad-afwijking t.o.v. baseline [m]
RUDDER_SAT_DEG = 34.5                             # Drempelwaarde roerverzadiging [deg]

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


# =============================================================================
# 1. SNELLE SIMULATIE-WORKER (Zonder video, in een schoon subproces per run)
# =============================================================================
def run_fast_worker(run_tag, param_val, seed, out_dir):
    current_script_dir = os.path.dirname(os.path.abspath(__file__))
    path_to_src = os.path.join(current_script_dir, "src")
    if path_to_src not in sys.path:
        sys.path.insert(0, path_to_src)
        sys.path.insert(0, os.path.join(path_to_src, "modules"))
        sys.path.insert(0, os.path.join(path_to_src, "pipelines"))

    # Headless pygame (geen venster, geen video)
    os.environ["SDL_VIDEODRIVER"] = "dummy"

    import pygame
    from owlready2 import get_ontology
    from traffic_planner import PID_controller
    from intel_guidance import Guidance_Reasoner, compute_LOS_ref_adaptive
    from mapper import create_map
    from helper_utils import read_vessels, draw_vessels, calc_bank_distances, export_simulation_data

    cfg = copy.deepcopy(BASE_CONFIG)
    cfg["Seed"] = seed
    cfg[PARAM_JSON_KEY] = param_val

    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "SimParam_used.json"), "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=4)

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
        current_script_dir, seed=seed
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

    # Zelfde fysica-loop als sim_colav.py, maar zonder vidmaker, display.update() en clock.tick()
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

        # Noodzakelijk om map-grenzen, bankafstanden en instance.arrived exact gelijk te houden
        x_map, y_map = create_map(screen, font, os.path.join(current_script_dir, "assets/navigation_map.csv"), vessels[0])
        draw_vessels(screen, vessels, sim_scale, d_safe, sim_t, times_to_draw)
        calc_bank_distances(screen, vessels, sim_scale, sim_t, times_to_draw, x_map, y_map)

        sim_t += t_step

    export_simulation_data(vessels, out_dir)
    pygame.quit()


# =============================================================================
# 2. ANALYSE & PLOTTEN (Stijl met gemiddelde + geschaduwde +/- 1 std band)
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


def evaluate_run(run_dir, df_base=None):
    df_own = clean_data(pd.read_csv(os.path.join(run_dir, "Own.csv")), "t")
    df_t2 = clean_data(pd.read_csv(os.path.join(run_dir, "Other2.csv")), "t")
    df_t4 = clean_data(pd.read_csv(os.path.join(run_dir, "Other4.csv")), "t")

    margin_t2 = min_safety_margin(df_own, df_t2)
    margin_t4 = min_safety_margin(df_own, df_t4)

    delta_deg = np.abs(np.degrees(df_own["delta"]))
    sat_pct = float(100.0 * np.mean(delta_deg >= RUDDER_SAT_DEG))

    if df_base is not None:
        merged_b = pd.merge_asof(
            df_own[["t", "y_true"]], df_base[["t", "y_true"]],
            on="t", suffixes=("", "_base"), direction="nearest"
        )
        dev_pct = float(100.0 * np.mean(np.abs(merged_b["y_true"] - merged_b["y_true_base"]) > CTE_LIMIT_M))
    else:
        dev_pct = float(100.0 * np.mean(np.abs(df_own["y_true"] - (-2000.0)) > (CTE_LIMIT_M + 60.0)))

    return {
        "margin_t2": margin_t2,
        "margin_t4": margin_t4,
        "sat_pct": sat_pct,
        "dev_pct": dev_pct,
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


def generate_sensitivity_plot():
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

    base_path = os.path.join(OUTPUT_ROOT, "run_0", "Own.csv")
    df_base = clean_data(pd.read_csv(base_path), "t") if os.path.exists(base_path) else None

    records = []
    for step_idx, val in enumerate(PARAM_VALUES, start=1):
        run_tag = f"run_{RUN_PREFIX}.{step_idx}"
        per_seed = []
        for seed in SEEDS:
            seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
            if os.path.exists(os.path.join(seed_dir, "Own.csv")):
                per_seed.append(evaluate_run(seed_dir, df_base=df_base))

        if not per_seed:
            continue

        df_s = pd.DataFrame(per_seed)
        row = {"run": run_tag, "x": val, "n_seeds": len(per_seed)}
        for col in ["margin_t2", "margin_t4", "sat_pct", "dev_pct"]:
            row[f"{col}_mean"] = df_s[col].mean()
            row[f"{col}_std"] = df_s[col].std(ddof=0)
        records.append(row)

    stats = pd.DataFrame(records).sort_values("x").reset_index(drop=True)
    print("\n================ SAMENVATTING SENSOR NOISE SWEEP ================")
    print(stats.to_string(index=False, float_format=lambda v: f"{v:.2f}"))
    print("=================================================================")

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.2))

    # --- Paneel (a): Minimale Veiligheidsmarge (d - rho_s) ---
    plot_with_band(ax1, stats["x"], stats["margin_t2_mean"], stats["margin_t2_std"],
                   color="darkblue", linestyle="-", marker="o", label="Own vs. Target 2")
    plot_with_band(ax1, stats["x"], stats["margin_t4_mean"], stats["margin_t4_std"],
                   color="mediumvioletred", linestyle="--", marker="o", label="Own vs. Target 4")
    ax1.axhline(0.0, color="red", linestyle=":", linewidth=1.5, label=r"Collision Boundary ($\rho_s = 5.34$ m)")
    ax1.set_title("(a)")
    ax1.set_xlabel(X_LABEL)
    ax1.set_ylabel(r"Minimum Safety Margin $d - \rho_s$ [m]")
    ax1.set_xticks(stats["x"])
    ax1.legend(loc="best", framealpha=0.95)

    # --- Paneel (b): Veiligheidscriteria in % (0% tot 100%) ---
    plot_with_band(ax2, stats["x"], stats["dev_pct_mean"], stats["dev_pct_std"],
                   color="mediumvioletred", linestyle="--", marker="o",
                   label=rf"Path Deviation ($|\Delta y| > {CTE_LIMIT_M:g}$ m) [%]", clip_min=0, clip_max=100)
    plot_with_band(ax2, stats["x"], stats["sat_pct_mean"], stats["sat_pct_std"],
                   color="darkblue", linestyle="-", marker="o",
                   label=rf"Rudder Saturation ($|\delta| \geq {RUDDER_SAT_DEG:g}^\circ$) [%]", clip_min=0, clip_max=100)
    ax2.set_title("(b)")
    ax2.set_xlabel(X_LABEL)
    ax2.set_ylabel("Safety Criterion Violation / Saturation [%]")
    ax2.set_ylim(-2, 105)
    ax2.set_yticks(np.arange(0, 101, 10))
    ax2.set_xticks(stats["x"])
    ax2.legend(loc="best", framealpha=0.95)

    plt.tight_layout()
    save_dir = os.path.join(OUTPUT_ROOT, "sensitivity_curves")
    os.makedirs(save_dir, exist_ok=True)
    save_path = os.path.join(save_dir, f"sensitivity_run_{RUN_PREFIX}_{PARAM_JSON_KEY.lower().replace(' ', '_')}.png")
    plt.savefig(save_path, dpi=300)
    print(f"\nPlot opgeslagen: {save_path}")
    plt.show()


# =============================================================================
# 3. HOOFDPROGRAMMA (Draait alle runs achter elkaar en maakt direct de plot)
# =============================================================================
def main():
    # Interne worker-aanroep voor geïsoleerd subproces (houdt owlready2 schoon)
    if len(sys.argv) == 6 and sys.argv[1] == "--worker":
        run_fast_worker(
            run_tag=sys.argv[2],
            param_val=float(sys.argv[3]),
            seed=int(sys.argv[4]),
            out_dir=sys.argv[5],
        )
        return

    total = len(PARAM_VALUES) * len(SEEDS)
    done = 0
    t_start_all = time.time()

    print(f"Start test-sweep (geen video) | Parameter: {PARAM_JSON_KEY} | Stappen: {len(PARAM_VALUES)} | Seeds: {SEEDS}")
    print(f"Mappen: {OUTPUT_ROOT}/run_{RUN_PREFIX}.1 t/m run_{RUN_PREFIX}.{len(PARAM_VALUES)}\n")

    for step_idx, val in enumerate(PARAM_VALUES, start=1):
        run_tag = f"run_{RUN_PREFIX}.{step_idx}"
        for seed in SEEDS:
            done += 1
            seed_dir = os.path.join(OUTPUT_ROOT, run_tag, f"seed_{seed}")
            if os.path.exists(os.path.join(seed_dir, "Own.csv")):
                print(f"[{done:2d}/{total}] Overgeslagen (bestaat al): {seed_dir}")
                continue

            t0 = time.time()
            print(f"[{done:2d}/{total}] Draaien: {run_tag} ({PARAM_JSON_KEY}={val}, seed={seed}) ...", flush=True)
            cmd = [
                sys.executable, os.path.abspath(__file__),
                "--worker", run_tag, str(val), str(seed), seed_dir
            ]
            # stdout van de worker wordt onderdrukt zodat je terminal overzichtelijk blijft
            proc = subprocess.run(cmd, stdout=subprocess.DEVNULL)
            dt = time.time() - t0
            if proc.returncode == 0:
                print(f"          -> Klaar in {dt:.1f} s")
            else:
                print(f"          -> FOUT (code {proc.returncode}) na {dt:.1f} s")

    print(f"\nAlle simulaties klaar in {(time.time() - t_start_all) / 60:.1f} min. Plot wordt gemaakt...")
    generate_sensitivity_plot()


if __name__ == "__main__":
    main()