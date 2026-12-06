#!/usr/bin/env python3
"""eval_ppa.py - Compute project-graded Time, Area, Energy & signoff checks from LibreLane runs.

Usage:
    python3 scripts/eval_ppa.py runs/baseline_15ns
    python3 scripts/eval_ppa.py runs/* --cycles 22179
"""
import argparse
import json
import os
import sys


DEFAULT_P6_CYCLES = 22179  # p6 reference workload: 3001 (N=64,K=3) + 19178 (N=64,K=16)


def find_metrics_path(run_dir):
    for rel in ("final/metrics.json", "metrics.json"):
        p = os.path.join(run_dir, rel)
        if os.path.isfile(p):
            return p
    return None


def find_clock_period(run_dir, fallback_cfg):
    for cand in (
        os.path.join(run_dir, "resolved.json"),
        os.path.join(run_dir, "final", "config.json"),
        fallback_cfg,
    ):
        if cand and os.path.isfile(cand):
            try:
                cfg = json.load(open(cand))
                if "CLOCK_PERIOD" in cfg:
                    return float(cfg["CLOCK_PERIOD"])
            except Exception:
                pass
    return None


def eval_run(run_dir, cycles, fallback_cfg):
    m_path = find_metrics_path(run_dir)
    if not m_path:
        return None
    m = json.load(open(m_path))
    clk_cfg = find_clock_period(run_dir, fallback_cfg)

    ws_tt = m.get("timing__setup__ws__corner:nom_tt_025C_1v80", m.get("timing__setup__ws"))
    whs_tt = m.get("timing__hold__ws__corner:nom_tt_025C_1v80", m.get("timing__hold__ws"))
    stdcell = m.get("design__instance__area__stdcell")
    macros = m.get("design__instance__area__macros", 0.0)
    pwr_w = m.get("power__total")

    teff = (clk_cfg - ws_tt) if (clk_cfg is not None and ws_tt is not None) else None
    time_ms = (cycles * teff * 1e-6) if teff is not None else None
    area_mm2 = ((stdcell + macros) * 1e-6) if stdcell is not None else None
    pwr_mw = (pwr_w * 1e3) if pwr_w is not None else None
    energy_uj = (pwr_mw * time_ms) if (pwr_mw is not None and time_ms is not None) else None

    drc_magic = m.get("magic__drc_error__count", 0)
    drc_klayout = m.get("klayout__drc_error__count", 0)
    lvs_err = m.get("design__lvs_error__count", 0)
    ant_err = m.get("route__antenna_violation__count", 0)
    xor_err = m.get("design__xor_difference__count", 0)

    clean = (
        (drc_magic == 0)
        and (drc_klayout == 0)
        and (lvs_err == 0)
        and (ant_err == 0)
        and (xor_err == 0)
        and (ws_tt is None or ws_tt >= 0.0)
        and (whs_tt is None or whs_tt >= 0.0)
    )

    return {
        "name": os.path.basename(os.path.normpath(run_dir)),
        "clk_cfg": clk_cfg,
        "ws_tt": ws_tt,
        "whs_tt": whs_tt,
        "teff": teff,
        "time_ms": time_ms,
        "area_mm2": area_mm2,
        "stdcell_mm2": stdcell * 1e-6 if stdcell is not None else None,
        "macro_mm2": macros * 1e-6,
        "pwr_mw": pwr_mw,
        "energy_uj": energy_uj,
        "drc_magic": drc_magic,
        "drc_klayout": drc_klayout,
        "lvs": lvs_err,
        "antenna": ant_err,
        "xor": xor_err,
        "clean": clean,
    }


def mark_pareto(rows):
    clean_rows = [r for r in rows if r["clean"] and r["time_ms"] and r["area_mm2"] and r["energy_uj"]]
    for r in rows:
        r["pareto"] = False
    for r in clean_rows:
        dominated = False
        for o in clean_rows:
            if o is r:
                continue
            if (
                o["time_ms"] <= r["time_ms"]
                and o["area_mm2"] <= r["area_mm2"]
                and o["energy_uj"] <= r["energy_uj"]
                and (
                    o["time_ms"] < r["time_ms"]
                    or o["area_mm2"] < r["area_mm2"]
                    or o["energy_uj"] < r["energy_uj"]
                )
            ):
                dominated = True
                break
        r["pareto"] = not dominated


def fmt(val, width, dec=4):
    return f"{val:{width}.{dec}f}" if val is not None else f"{'N/A':>{width}}"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", nargs="+", help="LibreLane run directories")
    ap.add_argument("--cycles", type=int, default=DEFAULT_P6_CYCLES, help="p6 total cycles (default: 22179)")
    ap.add_argument("--config", default="config/config.json", help="Fallback config.json for CLOCK_PERIOD")
    args = ap.parse_args()

    rows = []
    for d in args.runs:
        if os.path.isdir(d):
            r = eval_run(d, args.cycles, args.config)
            if r:
                rows.append(r)

    if not rows:
        sys.exit("eval_ppa.py: no final/metrics.json found in given directories")

    mark_pareto(rows)
    header = (
        f"{'Run':<22} {'Clk':>6} {'S_WS':>7} {'H_WS':>7} {'Teff':>7} | "
        f"{'Time(ms)':>9} {'Area(mm2)':>10} {'Pwr(mW)':>8} {'Engy(uJ)':>9} | "
        f"{'DRC(M/K)':>8} {'LVS':>4} {'Ant':>4} {'Clean':>5} {'Par':>3}"
    )
    print(header)
    print("-" * len(header))
    for r in rows:
        drc_str = f"{r['drc_magic']}/{r['drc_klayout']}"
        print(
            f"{r['name']:<22} {fmt(r['clk_cfg'],6,2)} {fmt(r['ws_tt'],7,3)} {fmt(r['whs_tt'],7,3)} {fmt(r['teff'],7,3)} | "
            f"{fmt(r['time_ms'],9,4)} {fmt(r['area_mm2'],10,4)} {fmt(r['pwr_mw'],8,3)} {fmt(r['energy_uj'],9,3)} | "
            f"{drc_str:>8} {str(r['lvs']):>4} {str(r['antenna']):>4} "
            f"{'YES' if r['clean'] else 'NO':>5} {'*' if r['pareto'] else '':>3}"
        )


if __name__ == "__main__":
    main()
