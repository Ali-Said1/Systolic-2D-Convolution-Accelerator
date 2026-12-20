#!/usr/bin/env python3
"""verify_and_log_ppa.py - Post-synthesis GLS verification, PPA logger, and CSV updater.

Runs Gate-Level Simulation (iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY=#1) on
final/ and/or final_overlapped/ against tests/public (and optional extra suites),
checks outputs via scripts/check.py, computes full PPA + physical signoff metrics,
prints a formatted report to stdout, and upserts rows in docs/ppa_metrics.csv.

Usage:
    python3 scripts/verify_and_log_ppa.py                         # auto-detect final & final_overlapped
    python3 scripts/verify_and_log_ppa.py --target final
    python3 scripts/verify_and_log_ppa.py --target final_overlapped
    python3 scripts/verify_and_log_ppa.py --target both --base-tag opt_2sram --ovl-tag opt_2sram_ovl
    python3 scripts/verify_and_log_ppa.py --skip-gls --cycles 18791
"""

import argparse
import csv
import glob
import json
import os
import re
import subprocess
import sys
from pathlib import Path


CSV_HEADERS = [
    "run", "clock_period_ns", "synth_strategy", "die_area_um",
    "setup_ws_nom_tt_ns", "hold_ws_nom_tt_ns", "hold_ws_min_ff_ns",
    "hold_ws_max_ff_ns", "hold_ws_max_ss_ns", "t_eff_ns", "p6_cycles",
    "time_ms", "stdcell_area_um2", "macro_area_um2", "total_area_mm2",
    "die_area_mm2", "stdcell_count", "seq_ff_count", "comb_cell_count",
    "clk_buf_inv_count", "repair_buf_count", "tap_cell_count",
    "antenna_diode_count", "wirelength_um", "vias", "power_total_mW",
    "energy_uJ", "klayout_drc_errors", "magic_drc_errors", "lvs_errors",
    "xor_diffs", "antenna_net_vios", "antenna_pin_vios", "route_drc_errors",
    "max_slew_vios_nom_tt", "max_cap_vios_nom_tt", "flow_errors",
]


def to_wsl_path(win_path: Path) -> str:
    """Convert a Windows path under a drive letter to its /mnt/<drive>/... WSL path."""
    resolved = str(win_path.resolve()).replace("\\", "/")
    if len(resolved) >= 2 and resolved[1] == ":":
        return f"/mnt/{resolved[0].lower()}{resolved[2:]}"
    return resolved


def run_shell(repo_root: Path, bash_cmd: str) -> subprocess.CompletedProcess:
    """Execute a bash command natively on Linux/WSL or via wsl.exe stdin (pure LF)."""
    if os.name == "nt":
        wsl_root = to_wsl_path(repo_root)
        full_cmd = f"cd '{wsl_root}'\n{bash_cmd}\n".replace("\r\n", "\n")
        res = subprocess.run(["wsl", "bash", "-s"], input=full_cmd.encode("utf-8"), capture_output=True)
    else:
        full_cmd = (bash_cmd + "\n").replace("\r\n", "\n")
        res = subprocess.run(["bash", "-s"], input=full_cmd.encode("utf-8"), cwd=str(repo_root), capture_output=True)
    return subprocess.CompletedProcess(
        res.args,
        res.returncode,
        stdout=res.stdout.decode("utf-8", errors="replace"),
        stderr=res.stderr.decode("utf-8", errors="replace"),
    )


def parse_clock_period(target_dir: Path, cfg_path: Path) -> float:
    """Prefer SDC create_clock -period over config.json so stale configs never skew Teff."""
    sdc_path = target_dir / "sdc" / "conv_accel.sdc"
    if sdc_path.is_file():
        text = sdc_path.read_text(errors="ignore")
        m = re.search(r"create_clock\b[^\n]*?-period\s+([0-9]+(?:\.[0-9]+)?)", text)
        if m:
            return float(m.group(1))
    if cfg_path.is_file():
        try:
            cfg = json.loads(cfg_path.read_text())
            if "CLOCK_PERIOD" in cfg:
                return float(cfg["CLOCK_PERIOD"])
        except Exception:
            pass
    return 0.0


def parse_die_dims_um(target_dir: Path, cfg_path: Path, metrics: dict) -> str:
    """Read DIEAREA from DEF (DBU=1000) or fall back to config.json / metrics.json."""
    def_path = target_dir / "def" / "conv_accel.def"
    if def_path.is_file():
        head = def_path.read_text(errors="ignore")[:4096]
        m = re.search(r"DIEAREA\s*\(\s*(\d+)\s+(\d+)\s*\)\s*\(\s*(\d+)\s+(\d+)\s*\)", head)
        if m:
            w = (int(m.group(3)) - int(m.group(1))) // 1000
            h = (int(m.group(4)) - int(m.group(2))) // 1000
            return f"{w}x{h}"
    if cfg_path.is_file():
        try:
            da = json.loads(cfg_path.read_text()).get("DIE_AREA")
            if isinstance(da, list) and len(da) == 4:
                return f"{int(da[2] - da[0])}x{int(da[3] - da[1])}"
        except Exception:
            pass
    die_area = metrics.get("design__die__area")
    return str(int(round(die_area))) if die_area is not None else ""


def parse_synth_strategy(cfg_path: Path) -> str:
    """Read SYNTH_STRATEGY from the matching config JSON if available."""
    if cfg_path.is_file():
        try:
            return str(json.loads(cfg_path.read_text()).get("SYNTH_STRATEGY", ""))
        except Exception:
            pass
    return ""


def read_out_cycles(out_path: Path) -> tuple:
    """Return (sum_job_cycles, per_job_cycles) from a tb_conv_accel .out file."""
    if not out_path.is_file():
        return None, []
    per_job = []
    for line in out_path.read_text(errors="ignore").splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[0] == "job":
            per_job.append(int(parts[3]))
    return (sum(per_job) if per_job else None), per_job


def run_gls(repo_root: Path, target_dir: Path, suites: list) -> dict:
    """Compile netlist once and run all requested test suites via iverilog/vvp + check.py."""
    nl_rel = f"{target_dir.name}/nl/conv_accel.nl.v"
    vvp_path = f"/tmp/gls_{target_dir.name}.vvp"

    compile_cmd = (
        "IVERILOG=/usr/bin/iverilog; [ -x \"$IVERILOG\" ] || IVERILOG=iverilog; "
        "PDK=$(ls -d ~/.ciel/ciel/sky130/versions/*/sky130A | head -1) && "
        "MACROS=\"$PDK/libs.ref/sky130_sram_macros/verilog/*.v\" && "
        "CELLS=\"$PDK/libs.ref/sky130_fd_sc_hd/verilog\" && "
        f"\"$IVERILOG\" -g2012 -DFUNCTIONAL -DUNIT_DELAY=#1 -s tb_conv_accel -o {vvp_path} "
        f"tb/tb_conv_accel.v {nl_rel} \"$CELLS/primitives.v\" \"$CELLS/sky130_fd_sc_hd.v\" $MACROS"
    )
    comp = run_shell(repo_root, compile_cmd)
    if comp.returncode != 0:
        return {
            "compiled": False,
            "passed": False,
            "compile_err": (comp.stderr or comp.stdout).strip(),
            "tests": {},
            "p6_cycles": None,
            "p6_batch_cycles": None,
        }

    test_bases = []
    for s in suites:
        s_path = repo_root / s
        if s_path.is_dir():
            test_bases.extend(sorted(Path(p).with_suffix("") for p in glob.glob(str(s_path / "*.in"))))
        elif s_path.with_suffix(".in").is_file():
            test_bases.append(s_path.with_suffix(""))

    if not test_bases:
        return {
            "compiled": True,
            "passed": False,
            "compile_err": "No .in tests found in requested suite(s).",
            "tests": {},
            "p6_cycles": None,
            "p6_batch_cycles": None,
        }

    rel_bases = [os.path.relpath(tb, repo_root).replace("\\", "/") for tb in test_bases]
    sim_loop = "VVP=/usr/bin/vvp; [ -x \"$VVP\" ] || VVP=vvp; " + " && ".join(
        f"(\"$VVP\" -n {vvp_path} +test='{rb}' | grep -Ev ' (Reading|Writing) ' || true)"
        for rb in rel_bases
    )
    sim = run_shell(repo_root, sim_loop)
    chk = run_shell(repo_root, "python3 scripts/check.py " + " ".join(f"'{rb}'" for rb in rel_bases))

    # Extract $finish timestamps (10 ns clock -> 10000 ps/cyc; tb_conv_accel waits 50 cyc after done)
    finish_map = {}
    last_tb_line = None
    for line in (sim.stdout + "\n" + sim.stderr).splitlines():
        m_tb = re.match(r"\[TB\]\s+(\S+):", line.strip())
        if m_tb:
            last_tb_line = m_tb.group(1)
        m_fin = re.search(r"\$finish called at (\d+)", line)
        if m_fin and last_tb_line:
            finish_map[last_tb_line] = int(m_fin.group(1))
            last_tb_line = None

    results = {}
    for rb in rel_bases:
        sum_c, per_c = read_out_cycles(repo_root / f"{rb}.out")
        fin_ps = finish_map.get(rb)
        results[rb] = {
            "sum_cycles": sum_c,
            "per_job": per_c,
            "finish_ps": fin_ps,
        }

    p6_sum, _ = read_out_cycles(repo_root / "tests/public/p6.out")
    return {
        "compiled": True,
        "passed": (chk.returncode == 0),
        "compile_err": "",
        "check_output": (chk.stdout + chk.stderr).strip(),
        "tests": results,
        "p6_cycles": p6_sum,
        "p6_finish_ps": finish_map.get("tests/public/p6"),
    }


def extract_metrics_row(run_name: str, target_dir: Path, cfg_path: Path, p6_cycles: int) -> dict:
    """Compute all 37 CSV columns plus extra display metrics from metrics.json."""
    m = json.loads((target_dir / "metrics.json").read_text())

    clk = parse_clock_period(target_dir, cfg_path)
    setup_tt = m.get("timing__setup__ws__corner:nom_tt_025C_1v80", m.get("timing__setup__ws"))
    hold_tt = m.get("timing__hold__ws__corner:nom_tt_025C_1v80", m.get("timing__hold__ws"))
    hold_min_ff = m.get("timing__hold__ws__corner:min_ff_n40C_1v95", m.get("timing__hold__ws__corner:nom_ff_n40C_1v95"))
    hold_max_ff = m.get("timing__hold__ws__corner:max_ff_n40C_1v95", m.get("timing__hold__ws__corner:nom_ff_n40C_1v95"))
    hold_max_ss = m.get("timing__hold__ws__corner:max_ss_100C_1v60", m.get("timing__hold__ws__corner:nom_ss_100C_1v60"))

    teff = (clk - setup_tt) if (clk and setup_tt is not None) else None
    time_ms = (p6_cycles * teff * 1e-6) if (p6_cycles is not None and teff is not None) else None

    std_um2 = float(m.get("design__instance__area__stdcell", 0.0))
    mac_um2 = float(m.get("design__instance__area__macros", 0.0))
    total_mm2 = (std_um2 + mac_um2) * 1e-6
    die_mm2 = float(m.get("design__die__area", 0.0)) * 1e-6

    pwr_w = m.get("power__total")
    pwr_mw = (float(pwr_w) * 1e3) if pwr_w is not None else None
    engy_uj = (pwr_mw * time_ms) if (pwr_mw is not None and time_ms is not None) else None

    clk_buf_inv = int(m.get("design__instance__count__class:clock_buffer", 0)) + int(
        m.get("design__instance__count__class:clock_inverter", 0)
    )
    ant_nets = m.get("antenna__violating__nets", m.get("route__antenna_violation__count", 0))
    ant_pins = m.get("antenna__violating__pins", m.get("route__antenna_violation__count", 0))

    def fmt_opt(v, dec=4):
        return f"{v:.{dec}f}" if v is not None else ""

    csv_row = {
        "run": run_name,
        "clock_period_ns": fmt_opt(clk, 2),
        "synth_strategy": parse_synth_strategy(cfg_path),
        "die_area_um": parse_die_dims_um(target_dir, cfg_path, m),
        "setup_ws_nom_tt_ns": fmt_opt(setup_tt, 4),
        "hold_ws_nom_tt_ns": fmt_opt(hold_tt, 4),
        "hold_ws_min_ff_ns": fmt_opt(hold_min_ff, 4),
        "hold_ws_max_ff_ns": fmt_opt(hold_max_ff, 4),
        "hold_ws_max_ss_ns": fmt_opt(hold_max_ss, 4),
        "t_eff_ns": fmt_opt(teff, 4),
        "p6_cycles": str(p6_cycles) if p6_cycles is not None else "",
        "time_ms": fmt_opt(time_ms, 4),
        "stdcell_area_um2": f"{std_um2:.1f}",
        "macro_area_um2": f"{mac_um2:.1f}",
        "total_area_mm2": f"{total_mm2:.4f}",
        "die_area_mm2": f"{die_mm2:.4f}",
        "stdcell_count": str(int(m.get("design__instance__count__stdcell", 0))),
        "seq_ff_count": str(int(m.get("design__instance__count__class:sequential_cell", 0))),
        "comb_cell_count": str(int(m.get("design__instance__count__class:multi_input_combinational_cell", 0))),
        "clk_buf_inv_count": str(clk_buf_inv),
        "repair_buf_count": str(int(m.get("design__instance__count__class:timing_repair_buffer", 0))),
        "tap_cell_count": str(int(m.get("design__instance__count__class:tap_cell", 0))),
        "antenna_diode_count": str(int(m.get("design__instance__count__class:antenna_cell", 0))),
        "wirelength_um": str(int(round(float(m.get("route__wirelength", 0))))),
        "vias": str(int(m.get("route__vias", 0))),
        "power_total_mW": fmt_opt(pwr_mw, 3),
        "energy_uJ": fmt_opt(engy_uj, 3),
        "klayout_drc_errors": str(int(m.get("klayout__drc_error__count", 0))),
        "magic_drc_errors": str(int(m.get("magic__drc_error__count", 0))),
        "lvs_errors": str(int(m.get("design__lvs_error__count", 0))),
        "xor_diffs": str(int(m.get("design__xor_difference__count", 0))),
        "antenna_net_vios": str(int(ant_nets)),
        "antenna_pin_vios": str(int(ant_pins)),
        "route_drc_errors": str(int(m.get("route__drc_errors", 0))),
        "max_slew_vios_nom_tt": str(int(m.get("design__max_slew_violation__count__corner:nom_tt_025C_1v80", 0))),
        "max_cap_vios_nom_tt": str(int(m.get("design__max_cap_violation__count__corner:nom_tt_025C_1v80", 0))),
        "flow_errors": str(int(m.get("flow__errors__count", 0))),
    }

    extras = {
        "pwr_int_mw": float(m.get("power__internal__total", 0.0)) * 1e3,
        "pwr_sw_mw": float(m.get("power__switching__total", 0.0)) * 1e3,
        "pwr_lkg_mw": float(m.get("power__leakage__total", 0.0)) * 1e3,
        "icg_count": int(m.get("design__instance__count__class:clock_gate_cell", 0)),
        "setup_ss_ns": m.get("timing__setup__ws__corner:nom_ss_100C_1v60"),
        "ir_worst_v": m.get("design_powergrid__drop__worst"),
        "core_util_pct": ((std_um2 + mac_um2) / float(m["design__core__area"]) * 100.0)
        if m.get("design__core__area") else None,
    }
    return {"csv": csv_row, "extras": extras}


def upsert_csv(csv_path: Path, new_rows: list, append_mode: bool) -> None:
    """Write or update rows in docs/ppa_metrics.csv preserving CSV_HEADERS order."""
    existing = []
    if csv_path.is_file():
        with csv_path.open("r", newline="") as f:
            reader = csv.DictReader(f)
            existing = list(reader)

    if append_mode:
        existing.extend(new_rows)
    else:
        by_run = {r["run"]: i for i, r in enumerate(existing) if "run" in r}
        for row in new_rows:
            if row["run"] in by_run:
                existing[by_run[row["run"]]] = row
            else:
                by_run[row["run"]] = len(existing)
                existing.append(row)

    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
        writer.writeheader()
        for r in existing:
            writer.writerow({k: r.get(k, "") for k in CSV_HEADERS})


def print_summary(entries: list) -> None:
    """Print detailed GLS + PPA report for each processed target."""
    print("\n" + "=" * 92)
    print("POST-SYNTHESIS GLS VERIFICATION & PPA SUMMARY")
    print("=" * 92)

    for item in entries:
        r = item["metrics"]["csv"]
        ex = item["metrics"]["extras"]
        gls = item["gls"]
        clean = (
            r["magic_drc_errors"] == "0"
            and r["klayout_drc_errors"] == "0"
            and r["lvs_errors"] == "0"
            and r["xor_diffs"] == "0"
            and r["antenna_net_vios"] == "0"
            and float(r["setup_ws_nom_tt_ns"] or -1) >= 0.0
            and float(r["hold_ws_nom_tt_ns"] or -1) >= 0.0
        )

        print(f"\n[{item['target'].name}] -> CSV run='{r['run']}' | Signoff Clean: {'YES' if clean else 'NO'}")
        print("-" * 92)
        if gls is None:
            print("  GLS           : SKIPPED (--skip-gls)")
        elif not gls["compiled"]:
            print("  GLS           : COMPILE/ELABORATION FAILED")
            print("    " + gls["compile_err"].replace("\n", "\n    "))
        else:
            status = "ALL PASS" if gls["passed"] else "FAILED"
            print(f"  GLS           : {status}")
            for line in gls["check_output"].splitlines():
                print(f"    {line}")
            for tname, info in gls["tests"].items():
                if info["finish_ps"] is not None:
                    print(f"    {tname} $finish @ {info['finish_ps']} ps (job cycles={info['per_job']})")

        print(
            f"  Timing (TT)   : Clk={r['clock_period_ns']} ns | S_WS={r['setup_ws_nom_tt_ns']} ns | "
            f"H_WS={r['hold_ws_nom_tt_ns']} ns | T_eff={r['t_eff_ns']} ns"
        )
        print(
            f"  Corners       : H_minFF={r['hold_ws_min_ff_ns']} ns | H_maxFF={r['hold_ws_max_ff_ns']} ns | "
            f"H_maxSS={r['hold_ws_max_ss_ns']} ns"
            + (f" | S_SS={ex['setup_ss_ns']:.3f} ns" if ex["setup_ss_ns"] is not None else "")
        )
        print(
            f"  Perf & Energy : p6_cycles={r['p6_cycles']} | Time={r['time_ms']} ms | "
            f"Power={r['power_total_mW']} mW (int={ex['pwr_int_mw']:.2f}, sw={ex['pwr_sw_mw']:.2f}, "
            f"lkg={ex['pwr_lkg_mw']:.3f}) | Energy={r['energy_uJ']} uJ"
        )
        print(
            f"  Area ({r['die_area_um']} um) : Total={r['total_area_mm2']} mm2 "
            f"(stdcell={r['stdcell_area_um2']} + macros={r['macro_area_um2']} um2"
            + (f", util={ex['core_util_pct']:.2f}%)" if ex["core_util_pct"] is not None else ")")
        )
        print(
            f"  Cells & Route : std={r['stdcell_count']}, seq={r['seq_ff_count']}, icg={ex['icg_count']}, "
            f"comb={r['comb_cell_count']}, rep_buf={r['repair_buf_count']}, wl={r['wirelength_um']} um, vias={r['vias']}"
        )
        print(
            f"  Signoff       : MagicDRC={r['magic_drc_errors']}, KLayoutDRC={r['klayout_drc_errors']}, "
            f"LVS={r['lvs_errors']}, Ant(net/pin)={r['antenna_net_vios']}/{r['antenna_pin_vios']}, "
            f"XOR={r['xor_diffs']}, SlewVios={r['max_slew_vios_nom_tt']}, CapVios={r['max_cap_vios_nom_tt']}, "
            f"FlowErr={r['flow_errors']}"
        )

    if len(entries) > 1:
        print("\n" + "-" * 92)
        print(f"{'Run':<20} {'Clk':>6} {'Teff':>7} {'Cyc(p6)':>8} {'Time(ms)':>9} {'Area(mm2)':>10} {'Pwr(mW)':>8} {'Engy(uJ)':>9} {'GLS':>6}")
        for item in entries:
            r = item["metrics"]["csv"]
            gls = item["gls"]
            gls_str = "SKIP" if gls is None else ("PASS" if gls["passed"] else "FAIL")
            print(
                f"{r['run']:<20} {r['clock_period_ns']:>6} {r['t_eff_ns']:>7} {r['p6_cycles']:>8} "
                f"{r['time_ms']:>9} {r['total_area_mm2']:>10} {r['power_total_mW']:>8} {r['energy_uJ']:>9} {gls_str:>6}"
            )
    print("=" * 92 + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--target", default="both", choices=["final", "final_overlapped", "both"],
                    help="Which final folder(s) to verify and log (default: both if present)")
    ap.add_argument("--suites", nargs="+", default=["tests/public"],
                    help="Test suites to execute in GLS (default: tests/public)")
    ap.add_argument("--base-tag", default="final", help="CSV 'run' label for final/ (default: final)")
    ap.add_argument("--ovl-tag", default="final_overlapped", help="CSV 'run' label for final_overlapped/")
    ap.add_argument("--cycles", type=int, default=None,
                    help="Override p6 cycles (required only with --skip-gls if tests/public/p6.out is absent)")
    ap.add_argument("--skip-gls", action="store_true", help="Skip iverilog GLS and only calculate PPA + CSV")
    ap.add_argument("--append", action="store_true", help="Always append new rows instead of updating matching run tags")
    ap.add_argument("--no-csv", action="store_true", help="Do not modify docs/ppa_metrics.csv")
    args = ap.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    candidates = (
        [("final", args.base_tag, repo_root / "config" / "config.json"),
         ("final_overlapped", args.ovl_tag, repo_root / "config" / "config_overlapped.json")]
        if args.target == "both"
        else [(args.target, args.base_tag if args.target == "final" else args.ovl_tag,
               repo_root / "config" / ("config.json" if args.target == "final" else "config_overlapped.json"))]
    )

    selected = []
    for folder, tag, cfg_path in candidates:
        tdir = repo_root / folder
        if (tdir / "metrics.json").is_file() and (tdir / "nl" / "conv_accel.nl.v").is_file():
            selected.append((tdir, tag, cfg_path))
        elif args.target != "both":
            sys.exit(f"ERROR: {tdir} is missing metrics.json or nl/conv_accel.nl.v")

    if not selected:
        sys.exit("ERROR: Neither final/ nor final_overlapped/ contains metrics.json and nl/conv_accel.nl.v")

    entries = []
    any_gls_fail = False
    for tdir, tag, cfg_path in selected:
        print(f">>> Processing {tdir.name} (run='{tag}') ...", flush=True)
        gls = None if args.skip_gls else run_gls(repo_root, tdir, args.suites)
        if gls is not None and not gls["passed"]:
            any_gls_fail = True

        p6_cycles = args.cycles
        if p6_cycles is None:
            if gls and gls.get("p6_cycles"):
                p6_cycles = gls["p6_cycles"]
            else:
                p6_cycles, _ = read_out_cycles(repo_root / "tests" / "public" / "p6.out")

        metrics = extract_metrics_row(tag, tdir, cfg_path, p6_cycles)
        entries.append({"target": tdir, "gls": gls, "metrics": metrics})

    print_summary(entries)

    if not args.no_csv:
        csv_path = repo_root / "docs" / "ppa_metrics.csv"
        upsert_csv(csv_path, [e["metrics"]["csv"] for e in entries], append_mode=args.append)
        print(f"Updated {csv_path}")

    sys.exit(1 if any_gls_fail else 0)


if __name__ == "__main__":
    main()
