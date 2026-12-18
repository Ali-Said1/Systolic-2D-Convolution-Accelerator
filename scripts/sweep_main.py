#!/usr/bin/env python3
"""
CMPG307 Post-Main PPA Sweep Runner (OOM-safe, solo 12-thread default).
Starts from config/config.json (clean 9-corner v4_final_14ns baseline).
Never touches forbidden SDC/timing keys.
"""
import argparse, copy, csv, glob, json, os, subprocess, time
from pathlib import Path

BASE_CFG = Path("config/config.json")
LOG_DIR = Path("runs/sweep_logs")
REF_CYCLES = 18791  # N=64,K=3 (2747) + N=64,K=16 (16044)

FORBIDDEN_KEYS = {
    "PNR_SDC_FILE", "SIGNOFF_SDC_FILE", "IO_DELAY_CONSTRAINT",
    "CLOCK_UNCERTAINTY_CONSTRAINT", "CLOCK_TRANSITION_CONSTRAINT",
    "TIME_DERATING_CONSTRAINT", "OUTPUT_CAP_LOAD",
    "SYNTH_DRIVING_CELL", "SYNTH_CLK_DRIVING_CELL",
}

def build_phases(period: float, strategy: str, pl_hm: float, grt_hm: float):
    p1 = [
        ("s1_p14p0_hm", {"CLOCK_PERIOD": 14.0, "PL_RESIZER_HOLD_SLACK_MARGIN": 0.08, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.15}),
        ("s1_p13p5_hm", {"CLOCK_PERIOD": 13.5, "PL_RESIZER_HOLD_SLACK_MARGIN": 0.08, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.15}),
        ("s1_p13p0_hm", {"CLOCK_PERIOD": 13.0, "PL_RESIZER_HOLD_SLACK_MARGIN": 0.08, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.15}),
        ("s1_p12p5_hm", {"CLOCK_PERIOD": 12.5, "PL_RESIZER_HOLD_SLACK_MARGIN": 0.08, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.15}),
        ("s1_p12p0_hm", {"CLOCK_PERIOD": 12.0, "PL_RESIZER_HOLD_SLACK_MARGIN": 0.08, "GRT_RESIZER_HOLD_SLACK_MARGIN": 0.15}),
    ]
    base_best = {
        "CLOCK_PERIOD": period,
        "SYNTH_STRATEGY": strategy,
        "PL_RESIZER_HOLD_SLACK_MARGIN": pl_hm,
        "GRT_RESIZER_HOLD_SLACK_MARGIN": grt_hm,
    }
    p2 = [
        ("s2_area1",  {**base_best, "SYNTH_STRATEGY": "AREA 1"}),
        ("s2_area0",  {**base_best, "SYNTH_STRATEGY": "AREA 0"}),
        ("s2_delay4", {**base_best, "SYNTH_STRATEGY": "DELAY 4"}),
        ("s2_icg20",  {**base_best, "SYNTH_CLOCKGATE_MIN_WIDTH": 20}),
        ("s2_icg32",  {**base_best, "SYNTH_CLOCKGATE_MIN_WIDTH": 32}),
        ("s2_noclk1", {**base_best, "VERILOG_DEFINES": ["NO_SRAM_CLK1_ICG"]}),
    ]
    p3 = [
        ("s3_d48",   {**base_best, "PL_TARGET_DENSITY_PCT": 48}),
        ("s3_d38",   {**base_best, "PL_TARGET_DENSITY_PCT": 38}),
        ("s3_pad1",  {**base_best, "GPL_CELL_PADDING": 1, "DPL_CELL_PADDING": 1}),
        ("s3_cts12", {**base_best, "CTS_MAX_CAP": 0.12, "CTS_CLK_MAX_WIRE_LENGTH": 400}),
    ]
    return {1: p1, 2: p2, 3: p3}

def find_metrics(tag: str):
    for pat in [f"config/runs/{tag}/final/metrics.json", f"runs/{tag}/final/metrics.json"]:
        if os.path.exists(pat):
            return pat
    return None

def parse_run(tag: str, metrics_path: str):
    m = json.load(open(metrics_path))
    resolved = Path(metrics_path).parent.parent / "resolved.json"
    period = float(json.load(open(resolved)).get("CLOCK_PERIOD", 14.0)) if resolved.exists() else 14.0
    ws = m.get("timing__setup__ws__corner:nom_tt_025C_1v80")
    hold_ws = m.get("timing__hold__ws")
    hold_vios = m.get("timing__hold_vio__count", -1)
    setup_vios = m.get("timing__setup_vio__count", -1)
    stdcell = m.get("design__instance__area__stdcell", 0)
    macros = m.get("design__instance__area__macros", 0)
    pwr = m.get("power__total", 0)
    drc_m = m.get("magic__drc_error__count", -1)
    drc_k = m.get("klayout__drc_error__count", -1)
    lvs = m.get("design__lvs_error__count", -1)
    xor = m.get("design__xor_difference__count", -1)
    ant = m.get("route__antenna_violation__count", -1)

    t_eff = (period - ws) if ws is not None else 999.0
    time_ms = REF_CYCLES * t_eff / 1e6
    area_mm2 = (stdcell + macros) / 1e6
    energy_uj = pwr * time_ms * 1e3
    clean = (
        hold_ws is not None and hold_ws >= 0 and hold_vios == 0
        and setup_vios == 0
        and drc_m == 0 and drc_k == 0 and lvs == 0 and xor == 0 and ant == 0
    )
    score = (time_ms / 0.1726) + (area_mm2 / 1.0091) + (energy_uj / 6.85)
    return {
        "tag": tag, "clean": clean, "period": period, "t_eff": t_eff,
        "time_ms": time_ms, "area_mm2": area_mm2, "stdcell": stdcell,
        "pwr_mw": pwr * 1e3, "energy_uj": energy_uj,
        "hold_ws": hold_ws if hold_ws is not None else -999.0,
        "hold_vios": hold_vios, "drc": f"{drc_m}/{drc_k}/{lvs}/{xor}/{ant}",
        "score": score,
    }

def print_summary():
    paths = sorted(set(
        glob.glob("config/runs/*/final/metrics.json") +
        glob.glob("runs/*/final/metrics.json")
    ))
    rows = []
    for p in paths:
        tag = Path(p).parent.parent.name
        try:
            rows.append(parse_run(tag, p))
        except Exception as e:
            print(f"Skipping {tag}: {e}")
    rows.sort(key=lambda r: (not r["clean"], r["score"]))
    hdr = f"{'TAG':18s} {'OK':4s} {'T_clk':5s} {'Time(ms)':8s} {'Area(mm2)':9s} {'Pwr(mW)':7s} {'Eng(uJ)':7s} {'HoldWS':8s} {'Score':6s} {'M/K/L/X/A'}"
    print("\n" + hdr)
    print("-" * len(hdr))
    for r in rows:
        ok = "PASS" if r["clean"] else "FAIL"
        print(f"{r['tag']:18s} {ok:4s} {r['period']:5.1f} {r['time_ms']:8.4f} {r['area_mm2']:9.4f} {r['pwr_mw']:7.2f} {r['energy_uj']:7.2f} {r['hold_ws']:+8.4f} {r['score']:6.3f} {r['drc']}")
    if rows:
        Path("runs").mkdir(exist_ok=True)
        with open("runs/sweep_summary.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print("\nSaved runs/sweep_summary.csv")

def run_one(tag: str, overrides: dict, threads: int, force: bool):
    bad = FORBIDDEN_KEYS.intersection(overrides.keys())
    if bad:
        raise ValueError(f"Forbidden SDC/timing keys detected: {bad}")
    if not force and find_metrics(tag):
        print(f"[SKIP ] {tag} already has final/metrics.json", flush=True)
        return
    cfg = copy.deepcopy(json.load(open(BASE_CFG)))
    cfg.update(overrides)
    cfg["DRT_THREADS"] = threads
    cfg["KLAYOUT_XOR_THREADS"] = threads

    # Keep temp config inside config/ so dir::../rtl/... resolves identically
    cfg_path = Path("config") / f".sweep_{tag}.json"
    with open(cfg_path, "w") as f:
        json.dump(cfg, f, indent=2)

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOG_DIR / f"{tag}.log"
    env = os.environ.copy()
    env["OMP_NUM_THREADS"] = str(threads)
    print(f"[START] {tag} (threads={threads}, overrides={overrides}) -> {log_path}", flush=True)
    t0 = time.time()
    with open(log_path, "w") as lf:
        rc = subprocess.call(["librelane", "--run-tag", tag, str(cfg_path)], stdout=lf, stderr=subprocess.STDOUT, env=env)
    dt = (time.time() - t0) / 60.0
    mp = find_metrics(tag)
    if mp:
        r = parse_run(tag, mp)
        status = "PASS" if r["clean"] else f"FAIL(rc={rc})"
        print(f"[DONE ] {tag} {status} ({dt:.1f}m) | Time={r['time_ms']:.4f}ms Area={r['area_mm2']:.4f}mm2 Eng={r['energy_uj']:.2f}uJ Hold={r['hold_ws']:+.4f}ns", flush=True)
    else:
        print(f"[FAIL ] {tag} rc={rc} ({dt:.1f}m) — no final/metrics.json (see {log_path})", flush=True)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", type=int, choices=[1, 2, 3])
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--threads", type=int, default=os.cpu_count() or 12)
    ap.add_argument("--period", type=float, default=13.0)
    ap.add_argument("--strategy", type=str, default="AREA 2")
    ap.add_argument("--pl-hm", type=float, default=0.08)
    ap.add_argument("--grt-hm", type=float, default=0.15)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--summary", action="store_true")
    args = ap.parse_args()

    if args.summary:
        print_summary()
        return
    phases = build_phases(args.period, args.strategy, args.pl_hm, args.grt_hm)
    to_run = [1, 2, 3] if args.all else ([args.phase] if args.phase else [])
    if not to_run:
        ap.print_help()
        return
    for ph in to_run:
        print(f"\n================ PHASE {ph} (solo, threads={args.threads}) ================", flush=True)
        for tag, ov in phases[ph]:
            run_one(tag, ov, args.threads, args.force)
        print_summary()

if __name__ == "__main__":
    main()
