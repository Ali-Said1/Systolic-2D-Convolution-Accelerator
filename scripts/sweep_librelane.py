#!/usr/bin/env python3
"""
sweep_librelane.py - Parallel Multi-Core RTL + Config PPA Sweep for CMPG307 conv_accel

Maximizes CPU utilization by running N independent LibreLane 3.0.14 flows in parallel
(--jobs N) while automatically partitioning per-run threads (DRT_THREADS,
KLAYOUT_XOR_THREADS, OMP_NUM_THREADS) to prevent oversubscription and checking RAM
against the ~6.5 GB/run requirement from Project FAQ.pdf.

Usage:
  python3 scripts/sweep_librelane.py --phase 0 --jobs 2          # 2 parallel runs
  python3 scripts/sweep_librelane.py --phase 1 --jobs 3          # 3 parallel runs (32GB+ RAM)
  python3 scripts/sweep_librelane.py --phase all --jobs 2        # All phases
  python3 scripts/sweep_librelane.py --summary                   # Print leaderboard
  python3 scripts/sweep_librelane.py --phase 0 --jobs 3 --dry-run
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
from pathlib import Path

FORBIDDEN_KEYS = {
    "PNR_SDC_FILE", "SIGNOFF_SDC_FILE", "IO_DELAY_CONSTRAINT",
    "CLOCK_UNCERTAINTY_CONSTRAINT", "CLOCK_TRANSITION_CONSTRAINT",
    "TIME_DERATING_CONSTRAINT", "OUTPUT_CAP_LOAD",
    "SYNTH_DRIVING_CELL", "SYNTH_CLK_DRIVING_CELL",
    "ERROR_ON_MAGIC_DRC",
}

PRINT_LOCK = threading.Lock()

def log_msg(msg: str):
    with PRINT_LOCK:
        print(msg, flush=True)

def get_ram_gb():
    """Return (mem_total_gb, swap_total_gb) from /proc/meminfo on Linux/WSL."""
    mem_kb = swap_kb = 0
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    mem_kb = int(line.split()[1])
                elif line.startswith("SwapTotal:"):
                    swap_kb = int(line.split()[1])
    except OSError:
        return None, None
    return mem_kb / (1024.0 * 1024.0), swap_kb / (1024.0 * 1024.0)

def make_phase0_experiments():
    """Phase 0: RTL feature flags (VERILOG_DEFINES) + ICG granularity + Synth strategy."""
    return [
        ("p0_icg16_d2_a2",   {}),
        ("p0_icg24_d2_a2",   {"SYNTH_CLOCKGATE_MIN_WIDTH": 24}),
        ("p0_icg32_d2_a2",   {"SYNTH_CLOCKGATE_MIN_WIDTH": 32}),
        ("p0_icg16_d4_a2",   {"SYNTH_CLOCKGATE_POSEDGE_ICG": "sky130_fd_sc_hd__dlclkp_4/GATE/CLK/GCLK"}),
        ("p0_icg24_d4_a2",   {"SYNTH_CLOCKGATE_MIN_WIDTH": 24,
                              "SYNTH_CLOCKGATE_POSEDGE_ICG": "sky130_fd_sc_hd__dlclkp_4/GATE/CLK/GCLK"}),
        ("p0_noclk1icg_d2",  {"VERILOG_DEFINES": ["NO_SRAM_CLK1_ICG"]}),
        ("p0_noopiso_d2",    {"VERILOG_DEFINES": ["NO_PE_OP_ISOLATION"]}),
        ("p0_icg16_d2_a1",   {"SYNTH_STRATEGY": "AREA 1"}),
        ("p0_icg16_d2_a3",   {"SYNTH_STRATEGY": "AREA 3"}),
        ("p0_icg16_d2_d4",   {"SYNTH_STRATEGY": "DELAY 4"}),
    ]

def make_phase1_experiments():
    """Phase 1: Clock period sweep around T_cross = 2 * (T_full - 1.18 ns)."""
    return [
        ("p1_clk_12p5", {"CLOCK_PERIOD": 12.5}),
        ("p1_clk_13p0", {"CLOCK_PERIOD": 13.0}),
        ("p1_clk_13p5", {"CLOCK_PERIOD": 13.5}),
        ("p1_clk_14p0", {"CLOCK_PERIOD": 14.0}),
        ("p1_clk_14p5", {"CLOCK_PERIOD": 14.5}),
        ("p1_clk_15p0", {"CLOCK_PERIOD": 15.0}),
    ]

def make_phase2_experiments():
    """Phase 2: 2-SRAM compact floorplan, macro orientation, density & cell padding."""
    def fp(w, h, x0, y0, x1, y1, orient="S", dens=58, pad=2):
        return {
            "DIE_AREA": [0, 0, w, h],
            "PL_TARGET_DENSITY_PCT": dens,
            "GPL_CELL_PADDING": pad,
            "DPL_CELL_PADDING": pad,
            "_MACRO_LOCS": {
                "u_sram_subsystem.u_img_bank0": {"location": [x0, y0], "orientation": orient},
                "u_sram_subsystem.u_img_bank1": {"location": [x1, y1], "orientation": orient},
            },
        }
    return [
        ("p2_fp_1160x1100_d62", fp(1160, 1100, 50, 640, 630, 640, "S", 62, 2)),
        ("p2_fp_1200x1140_d65", fp(1200, 1140, 60, 680, 660, 680, "S", 65, 1)),
        ("p2_fp_1240x1120_d58", fp(1240, 1120, 60, 660, 700, 660, "S", 58, 2)),
        ("p2_fp_1200x1140_N",   fp(1200, 1140, 60, 680, 660, 680, "N", 58, 2)),
    ]

def make_phase3_experiments():
    """Phase 3: Hold margin, fanout, and slew/cap repair tuning."""
    return [
        ("p3_hold_0p03_0p05", {"PL_RESIZER_HOLD_SLACK_MARGIN": 0.03, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.05}),
        ("p3_hold_0p05_0p06", {"PL_RESIZER_HOLD_SLACK_MARGIN": 0.05, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.06}),
        ("p3_fanout_12",      {"MAX_FANOUT_CONSTRAINT": 12}),
        ("p3_fanout_20",      {"MAX_FANOUT_CONSTRAINT": 20}),
        ("p3_slewcap_10",     {"GRT_DESIGN_REPAIR_MAX_SLEW_PCT": 10, "GRT_DESIGN_REPAIR_MAX_CAP_PCT": 10}),
    ]

def apply_overrides(base_cfg, overrides, threads_per_job: int):
    cfg = copy.deepcopy(base_cfg)
    for k, v in overrides.items():
        if k in FORBIDDEN_KEYS:
            raise ValueError(f"Refusing to modify FAQ-forbidden key: {k}")
        if k == "_MACRO_LOCS":
            insts = cfg["MACROS"]["sky130_sram_1kbyte_1rw1r_32x256_8"]["instances"]
            for inst_name, loc_dict in v.items():
                insts[inst_name] = loc_dict
        else:
            cfg[k] = v
    # Partition multi-threaded steps cleanly across parallel workers
    cfg["DRT_THREADS"] = threads_per_job
    cfg["KLAYOUT_XOR_THREADS"] = threads_per_job
    return cfg

def parse_metrics(run_dir: Path, clk_period: float, cycles: int):
    mpath = run_dir / "final" / "metrics.json"
    if not mpath.exists():
        return None
    with open(mpath) as f:
        m = json.load(f)

    ws_tt = m.get("timing__setup__ws__corner:nom_tt_025C_1v80")
    if ws_tt is None:
        ws_tt = m.get("timing__setup__ws")
    t_eff = (clk_period - ws_tt) if ws_tt is not None else None

    std_area = m.get("design__instance__area__stdcell", 0.0)
    mac_area = m.get("design__instance__area__macros", 0.0)
    area_mm2 = (std_area + mac_area) / 1e6

    power_w = m.get("power__total")
    time_ms = (cycles * t_eff / 1e6) if t_eff is not None else None
    energy_uj = (power_w * time_ms * 1e3) if (power_w is not None and time_ms is not None) else None

    magic_drc   = m.get("magic__drc_error__count", -1)
    klayout_drc = m.get("klayout__drc_error__count", -1)
    lvs_err     = m.get("design__lvs_error__count", -1)
    xor_diff    = m.get("design__xor_difference__count", -1)
    ant_err     = m.get("route__antenna_violation__count", -1)
    hold_ws     = m.get("timing__hold__ws", -1.0)

    clean = (
        magic_drc == 0 and klayout_drc == 0 and lvs_err == 0 and
        xor_diff == 0 and ant_err == 0 and (hold_ws is not None and hold_ws >= 0.0)
    )

    return {
        "tag": run_dir.name,
        "clean": clean,
        "clk_ns": clk_period,
        "ws_tt": ws_tt,
        "t_eff_ns": t_eff,
        "time_ms": time_ms,
        "area_mm2": area_mm2,
        "std_mm2": std_area / 1e6,
        "mac_mm2": mac_area / 1e6,
        "power_mw": power_w * 1e3 if power_w is not None else None,
        "energy_uj": energy_uj,
        "hold_ws": hold_ws,
        "magic_drc": magic_drc,
        "klayout_drc": klayout_drc,
        "lvs": lvs_err,
        "ant": ant_err,
    }

def print_leaderboard(rows):
    if not rows:
        print("No completed runs found.")
        return
    def score(r):
        if not r["clean"] or r["time_ms"] is None or r["energy_uj"] is None:
            return 1e9
        return (r["time_ms"] / 0.19) + (r["area_mm2"] / 0.90) + (r["energy_uj"] / 7.0)

    rows = sorted(rows, key=score)
    hdr = f"{'TAG':24s} {'CLN':3s} {'CLK':5s} {'T_EFF':6s} {'TIME(ms)':8s} {'AREA(mm2)':9s} {'PWR(mW)':7s} {'ENG(uJ)':7s} {'HOLD':6s} {'DRC/LVS/ANT'}"
    print("\n" + "=" * len(hdr))
    print(hdr)
    print("-" * len(hdr))
    for r in rows:
        cln = "YES" if r["clean"] else "NO"
        t_eff = f"{r['t_eff_ns']:.2f}" if r["t_eff_ns"] is not None else "N/A"
        tms   = f"{r['time_ms']:.4f}" if r["time_ms"] is not None else "N/A"
        pwr   = f"{r['power_mw']:.2f}" if r["power_mw"] is not None else "N/A"
        eng   = f"{r['energy_uj']:.3f}" if r["energy_uj"] is not None else "N/A"
        hld   = f"{r['hold_ws']:.3f}" if r["hold_ws"] is not None else "N/A"
        chk   = f"{r['magic_drc']}/{r['klayout_drc']}/{r['lvs']}/{r['ant']}"
        print(f"{r['tag']:24s} {cln:3s} {r['clk_ns']:5.1f} {t_eff:6s} {tms:8s} {r['area_mm2']:9.4f} {pwr:7s} {eng:7s} {hld:6s} {chk}")
    print("=" * len(hdr))

def run_one_experiment(tag, overrides, base_cfg, cfg_path, repo_root, runs_dir,
                       sweep_cfg_dir, logs_dir, threads_per_job, pdk_root, cycles, dry_run):
    exp_cfg = apply_overrides(base_cfg, overrides, threads_per_job)
    exp_cfg_path = cfg_path.parent / f".sweep_{tag}.json"
    with open(exp_cfg_path, "w") as f:
        json.dump(exp_cfg, f, indent=2)
    with open(sweep_cfg_dir / f"{tag}.json", "w") as f:
        json.dump(exp_cfg, f, indent=2)

    run_dir = runs_dir / tag
    log_path = logs_dir / f"{tag}.log"

    if (run_dir / "final" / "metrics.json").exists():
        log_msg(f"[SKIP] {tag} (already completed)")
    else:
        cmd = ["librelane", "--run-tag", tag, str(exp_cfg_path)]
        if pdk_root:
            cmd = ["librelane", "--pdk-root", pdk_root, "--run-tag", tag, str(exp_cfg_path)]

        env = os.environ.copy()
        env["OMP_NUM_THREADS"] = str(threads_per_job)
        env["OPENBLAS_NUM_THREADS"] = str(threads_per_job)

        log_msg(f"[START] {tag} (threads={threads_per_job}, log={log_path.name})")
        if dry_run:
            log_msg(f"        CMD: {' '.join(cmd)}")
        else:
            t0 = time.time()
            with open(log_path, "w") as lf:
                proc = subprocess.run(cmd, cwd=str(repo_root), env=env, stdout=lf, stderr=subprocess.STDOUT)
            dt = (time.time() - t0) / 60.0
            r_tmp = parse_metrics(run_dir, exp_cfg["CLOCK_PERIOD"], cycles)
            if r_tmp and r_tmp["energy_uj"] is not None:
                log_msg(
                    f"[DONE ] {tag} rc={proc.returncode} ({dt:.1f}m) | "
                    f"clean={r_tmp['clean']} T={r_tmp['time_ms']:.4f}ms "
                    f"A={r_tmp['area_mm2']:.4f}mm2 E={r_tmp['energy_uj']:.3f}uJ"
                )
            else:
                log_msg(f"[FAIL ] {tag} rc={proc.returncode} ({dt:.1f}m) — see {log_path}")

    if exp_cfg_path.exists():
        exp_cfg_path.unlink()

    return parse_metrics(run_dir, exp_cfg["CLOCK_PERIOD"], cycles)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config/config.json", help="Base LibreLane config.json")
    ap.add_argument("--phase", default="0", choices=["0", "1", "2", "3", "all"])
    ap.add_argument("--jobs", type=int, default=0,
                    help="Concurrent LibreLane runs (0 = auto from RAM/6.5GB, capped at 4)")
    ap.add_argument("--threads-per-job", type=int, default=0,
                    help="DRT/KLayout/OMP threads per run (0 = auto cpu_count // jobs)")
    ap.add_argument("--cycles", type=int, default=18791, help="Reference workload cycles (N64K3+N64K16)")
    ap.add_argument("--pdk-root", default=os.environ.get("PDK_ROOT", ""), help="PDK_ROOT path")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--summary", action="store_true", help="Only summarize existing runs/")
    args = ap.parse_args()

    cfg_path = Path(args.config).resolve()
    repo_root = cfg_path.parent.parent
    runs_dir = repo_root / "runs"
    sweep_cfg_dir = cfg_path.parent / "sweep_configs"
    logs_dir = runs_dir / "sweep_logs"
    sweep_cfg_dir.mkdir(parents=True, exist_ok=True)
    logs_dir.mkdir(parents=True, exist_ok=True)

    with open(cfg_path) as f:
        base_cfg = json.load(f)

    if args.summary:
        rows = []
        if runs_dir.exists():
            for d in sorted(runs_dir.iterdir()):
                if d.is_dir() and d.name != "sweep_logs":
                    cfile = sweep_cfg_dir / f"{d.name}.json"
                    clk = base_cfg["CLOCK_PERIOD"]
                    if cfile.exists():
                        with open(cfile) as cf:
                            clk = json.load(cf).get("CLOCK_PERIOD", clk)
                    r = parse_metrics(d, clk, args.cycles)
                    if r:
                        rows.append(r)
        print_leaderboard(rows)
        return

    ncpu = os.cpu_count() or 4
    mem_gb, swap_gb = get_ram_gb()
    if args.jobs <= 0:
        if mem_gb is not None:
            safe_by_ram = max(1, int((mem_gb + 0.5 * swap_gb) // 6.5))
            jobs = min(safe_by_ram, max(1, ncpu // 2), 4)
        else:
            jobs = 2
    else:
        jobs = args.jobs

    threads_per_job = args.threads_per_job if args.threads_per_job > 0 else max(1, ncpu // jobs)

    log_msg(f"=== Parallel Sweep: jobs={jobs}, threads_per_job={threads_per_job}, cpu_count={ncpu}"
            + (f", RAM={mem_gb:.1f}GB + Swap={swap_gb:.1f}GB ===" if mem_gb else " ==="))
    if mem_gb is not None and (jobs * 6.5) > (mem_gb + swap_gb):
        log_msg(f"[WARN] {jobs} concurrent runs need ~{jobs*6.5:.0f} GB RAM+Swap, "
                f"exceeding {mem_gb+swap_gb:.1f} GB! Risk of OOM—consider lowering --jobs.")

    exps = []
    if args.phase in ("0", "all"): exps += make_phase0_experiments()
    if args.phase in ("1", "all"): exps += make_phase1_experiments()
    if args.phase in ("2", "all"): exps += make_phase2_experiments()
    if args.phase in ("3", "all"): exps += make_phase3_experiments()

    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futs = [
            pool.submit(
                run_one_experiment, tag, overrides, base_cfg, cfg_path, repo_root,
                runs_dir, sweep_cfg_dir, logs_dir, threads_per_job,
                args.pdk_root, args.cycles, args.dry_run
            )
            for tag, overrides in exps
        ]
        for fut in concurrent.futures.as_completed(futs):
            r = fut.result()
            if r:
                results.append(r)

    if results:
        print_leaderboard(results)
        csv_path = repo_root / "sweep_results.csv"
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
            w.writeheader()
            w.writerows(results)
        print(f"Saved CSV summary to {csv_path}")

if __name__ == "__main__":
    main()