# Design Document — 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

**Project:** CMPG307 VLSI Course Project — Convolution Accelerator (RTL to GDS, sky130A)  
**Team repo:** `Systolic-2D-Convolution-Accelerator`  
**Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v`  
**Process / flow:** sky130A PDK, LibreLane 3.0.14, typical corner (`nom_tt_025C_1v80`)  
**Verification simulator:** Icarus Verilog `12.0` (`/usr/bin/iverilog`) on RTL & post-PnR Gate-Level Netlists  
**Required per:** Project handout §13 Table 2 (`docs/design.md`), §5/§6/§7/§8, and Project FAQs (through 16 Dec)

This document records every design decision, states whether it is **fixed by the project specification**, **derived from research papers**, or **engineered for PPA closure**, cites the exact source, and maps each decision to the current **2-SRAM Unified Mirrored W+E** base design (`rtl/files.f`, `final/`) and the **Overlapped-Jobs Bonus** (`rtl/files_overlapped.f`, `final_overlapped/`).

---

## Source papers & authoritative references (full links)

| # | Source | Role in this design | Link |
|---|--------|--------------------|------|
| S1 | V. Dumoulin & F. Visin, "A guide to convolution arithmetic for deep learning," 2016 | Convolution arithmetic (output size, MAC count, tiling/halo), kernel-not-flipped convention | https://arxiv.org/abs/1603.07285 |
| S2 | N. P. Jouppi et al., "In-Datacenter Performance Analysis of a Tensor Processing Unit," ISCA 2017 | 256×256 systolic array of 8-bit MACs — scaled down here to 8×8 | https://arxiv.org/abs/1704.04760 |
| S3 | H. Genc et al., "Gemmini: Enabling Systematic Deep-Learning Architecture Evaluation via Full-Stack Integration," DAC 2021 | Systolic-array dataflows: output-stationary / weight-stationary, identical neighbour-only PEs | https://arxiv.org/abs/1911.09925 |
| S4 | B. Jacob et al., "Quantization and Training of Neural Networks for Efficient Integer-Arithmetic-Only Inference," CVPR 2018 | Integer-only rescaling `out = min(round(acc·M/2ˢ), 255)`, round-half-up, saturation | https://arxiv.org/abs/1712.05877 |
| S5 | H. T. Kung, "Why Systolic Architectures?," IEEE Computer, vol. 15, no. 1, 1982 | Systolic array definition: identical cells, neighbour-only data, 1 PE hop/cycle, data reuse | Cited in handout §4 |
| S6 | Y.-H. Chen, J. Emer, V. Sze, "Eyeriss: A Spatial Architecture for Energy-Efficient Dataflow for Convolutional Neural Networks," ISCA 2016 | CNN dataflows & operand isolation / zero-gating to avoid idle MAC switching | Cited in handout §4 |
| S7 | Arm, AMBA AXI4-Stream Protocol Specification (IHI 0051), §2 | Valid/ready stream handshake (`TVALID`/`TREADY`) | https://developer.arm.com/documentation/ihi0051/latest |
| S8 | AMD, Vitis HLS User Guide (UG1399), Block-Level Control Protocols | `start`/`ready`/`done` block-level job control protocol | https://docs.amd.com/r/2022.2-English/ug1399-vitis-hls/Block-Level-Control-Protocols |
| S9 | VLSIDA/OpenRAM PR #306 | SRAM `.lib` `max_transition` fix (`0.04 → 0.5 ns`, resolves `RSZ-0090`) | https://github.com/VLSIDA/OpenRAM/pull/306 |
| S10 | VLSIDA/sky130_sram_macros issue #4 | `sky130` SRAM `max_transition` on `addr`/`wmask` pins | https://github.com/VLSIDA/sky130_sram_macros/issues/4 |
| S11 | LibreLane 3.0.14 docs, "Using Macros" | SRAM macro integration (LEF/GDS/`.lib`, `VPWR`/`VGND` PG connections) | https://github.com/librelane/librelane/blob/3.0.14/docs/source/usage/using_macros.md |

---

## 1. Compute core — mirrored W+E 8×8 systolic array & PE

### 1.1 Mirrored West+East Output-Stationary 8×8 systolic array (`rtl/systolic_array.v`)

**Decision.** The compute core is exactly one 8×8 = 64-PE output-stationary array (`pe.v`), with neighbour-only connections and one PE hop per clock cycle. To halve horizontal skew and shrink cross-chip pixel routing, the grid is organized into two symmetric **8×4 halves**:
- **West half (`c = 0..3`):** Pixels enter column `c=0` from `px_west_bus` and flow east (`c → c+1`).
- **East half (`c = 7..4`):** Pixels enter column `c=7` from `px_east_bus` and flow west (`c → c−1`), computing output columns `4..7` at PE columns `7, 6, 5, 4` respectively.
- **Two isolated 6-stage north weight skew chains** (`w_pipe_w/e`, `v_pipe_w/e`, `lm_pipe_w/e`, `120` FFs total, tapped at stages `0, 2, 4, 6`) feed columns `0..3` and `7..4` independently, anchored by explicit `sky130_fd_sc_hd__buf_2` cells (`u_iso_w_valid_e`, `u_iso_w_last_mac_e`) under `SYNTHESIS`/`__librelane__`.

**Source.** Fixed by handout §4 & §Specification (exact 8×8 identical PEs, neighbour-only, 1 hop/cycle, all convolution MACs inside the array). Output-stationary mapping per S3/S5; West+East mirrored topology is this team's physical/latency optimization over an 8-column unidirectional chain.

**Impact.** Cuts horizontal array traversal depth in half (4 hops max vs. 8) and works with the mirrored serializer to shrink per-kernel-row emission from $4\lceil(K+7)/4\rceil$ down to $4\lceil(K+3)/4\rceil$ cycles, reducing `p6` from `22,179` cycles (`opt6`) to **`18,791` cycles**.

### 1.2 PE — 2-stage 24-bit MAC, operand isolation & shadow `drain_reg` (`rtl/pe.v`)

**Decision.** Each PE accumulates unsigned 8×8 products into a 24-bit `acc` register (exact worst-case `K=16`: `256 × 255 × 255 = 16,646,400 < 2²⁴ − 1 = 16,777,215`):
- **2-Stage MAC Split:** Stage 1 multiplies (`prod_d = px_in * w_eff`) into `prod_q[15:0]` alongside 1-bit `valid_p`/`last_mac_p`; Stage 2 adds `{8'd0, prod_q}` to `acc` (and captures `drain_reg` when `valid_p && last_mac_p`). Inter-PE hops (`px_out`, `w_out`, `valid_out`, `last_mac_out`) stay 1 hop/cycle.
- **Operand Isolation & Fine ICG Gating (S6 Eyeriss / MaskPE):** Unless `NO_PE_OP_ISOLATION` is defined, `w_eff = valid_in ? w_in : 8'd0` clamps inactive multiplier inputs to zero during load/bubble/drain cycles, while `prod_q` is clock-enabled by `en & valid_in` (`SYNTH_CLOCKGATE_MIN_WIDTH = 24`).
- **One-entry `drain_reg` (FAQ compliant):** Snapshots completed `acc` so `acc` immediately starts the next tile row while Row 0 shifts completed values upward (`shift_up`). Per the Dec 16 FAQ, this 1-entry per-PE pipeline register is explicitly allowed and accounted for in §7.

### 1.3 Scheduling & Row-0 shift-up drain (`rtl/systolic_array.v`, `rtl/ctrl_top.v`)

**Decision.** Weight skew gives rendezvous `t = j + 2c_eff + r` (`c_eff ∈ 0..3`). `tile_drain_ready` is generated outside the PEs by an 11-stage shift register (`drain_ready_sr[10]`) triggered by `w_valid & w_last_mac`.
- Row-0 4:1 pair mux selects output pairs in ascending column order: `drain_pair_sel = 0→(0,1), 1→(2,3), 2→(7,6), 3→(5,4)` at 2 pixels/cycle.
- `ctrl_top.v` enforces per-row early drain termination (`is_row_last_beat = (drain_beat == cfg_o_m1[5:1])`), `shift_up` only on internal rows (`!is_row_last_beat`), a dynamic shadow-drain guard `init_drain_guard_cyc = 13 + 4*R` (max `41` `en`-cycles from `w_last_mac`), and a 4-entry `K=2..5` zero-bubble hazard LUT gated by `ser_zbuf_ready`.

---

## 2. Data movement — tiling, halo, large kernels (`rtl/pixel_serializer.v`)

### 2.1 Tiling — 1×64 strip tiles & OOB masking

**Decision.** Output space `(N−K+1)×(N−K+1)` is processed as 1-row × 64-col strip tiles: `row0` steps `0..O−1`, and within each row-tile `PE(r, c)` computes `out[row0][8r + c_out]` (`r = 0..7`, `c_out = 0..3` at West `c = 0..3`, `c_out = 4..7` at East `c = 7..4`; out-of-bounds columns `col > cfg_o_m1` are masked by `ctrl_top` and dropped by `output_packer`). Wait-free row overlap reads from the shared 24-row circular SRAM buffer.
- `p6` tile counts: `K=3` (`N=64`) → `62` row-tiles (`2,747` cycles); `K=16` (`N=64`) → `49` row-tiles (`16,044` cycles); total **`18,791` cycles**.

### 2.2 Mirrored 16-word serializer & large kernels ($K \le 16$)

**Decision.** `rtl/pixel_serializer.v` uses a mirrored W+E 16-word (64B) buffer (`buf0..buf15`) feeding 8×8B chained shift registers (`sr_w0..7 <- sr_e0..7`) with registered 1-hot emit/return control and `T_krow = 4 * ceil((K + 3) / 4)`. For kernels up to `16×16 = 256` weights (`> 64` PEs), weights stream serially through the north skew chains while the 2-cycle kernel unpacker bypasses the 4:1 byte mux directly on `ker_rd_d2` (`ker_dout[7:0]`).

---

## 3. Memory — unified 2-SRAM architecture & clock gating (`rtl/sram_subsystem.v`)

### 3.1 Memory hierarchy rule

**Handout-fixed (§6):** Registers hold only the working set (operands, accumulators, pipeline/control FFs). All bulk data (image rows & kernel beyond what is in flight) resides exclusively in PDK SRAM macros ($\le 8\text{ KB}$ cap; zero FF bulk buffers).

### 3.2 Macro choice — 2× `sky130_sram_1kbyte_1rw1r_32x256_8` (2 KB total, `381,425 µm²`)

**Decision.** The architecture consolidates image and kernel storage into **only two** `256×32` (`1 KB`) `1rw1r` Sky130 OpenRAM macros (`u_img_bank0`, `u_img_bank1` — **2 KB total**, saving `−190,713 µm²` vs. 3 macros):
- **Addresses `0..191` (`192` words / bank):** 24-row circular Image Buffer interleaved by `col[3]` (`bank 0` for `col[3]==0`, `bank 1` for `col[3]==1`) using `{wr_row_mod24[4:0], col[5:4], col[2]}`. `input_aligner.v` enforces `rows_written − eff_row0 < 23` (max `K=16` active rows + 7-row cushion).
- **Addresses `192..255` (`64` words / bank):** Mirrored Kernel Region storing an identical copy of up to `16×16 = 64` kernel words in both banks.
- **Zero-stall conflict-free kernel reads:** During `ST_KER`, `ker_wr_en` writes both banks simultaneously via Port 0. During `ST_IMG`/compute, image writes (`b0_img_wr`, `b1_img_wr`) are mutually exclusive—so Port 0 of whichever bank is *not* receiving an image write services `ker_rd_en` with zero stalls, while Port 1 stays dedicated to dual-bank image reads.

### 3.3 Port-1 capture/skid & full SRAM clock gating (`dlclkp_4`)

- **Half-cycle fix:** Dedicated posedge capture registers (`cap_b0`, `cap_b1`, `cap_ker`) + 1-entry skid registers (`skid_b0`, `skid_b1`, `skid_ker`) safely bridge OpenRAM's `negedge clk1` output launch and full-cycle pipeline stalls (`en`).
- **SRAM Clock Gating:** OpenRAM `.lib` charges `9.59 pJ/edge` (`19.18 pJ/cycle`) per port even when `csb=1`. Wrapping Port-0 `clk0` (per bank) and Port-1 `clk1` (shared) with `sky130_fd_sc_hd__dlclkp_4` (`SYNTHESIS`/`__librelane__`, toggleable via `NO_SRAM_CLK1_ICG`) slashes idle SRAM clock power (`63.0 mW` base at 12 ns vs. `21.0 mW` overlapped at 14 ns).
- **GLS X-safety (`input_aligner.v`):** Partial tail words zero-fill unused upper bytes with `wmask = 4'b1111` so OpenRAM never propagates `X` bytes during `#0` GLS.

### 3.4 Mandatory `.lib max_transition` fix (handout §6 "Known issue")

A patched copy of `sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` lives in `config/lib/` with `max_transition` on `addr0`, `addr1`, and `wmask0` raised from `0.04 ns` to `0.5 ns` (S9/S10). Both `config/config.json` and `config/config_overlapped.json` point via relative paths (`dir::lib/...`) to this fixed file. **Side effect (stated per §6/§13):** vendor `.lib` characterization tables stop at `0.04 ns`, so slower input edges are extrapolated by Static Timing Analysis.

---

## 4. Output stage — dual 12×8 rescalers & packing

### 4.1 Drain pipeline + dual `output_rescaler` (`rtl/conv_accel.v`, `rtl/output_rescaler.v`)

- **Boundary pipeline (`conv_accel.v`):** Registers `drain_pair_a_q`, `drain_pair_b_q`, `drain_valid_q`, `drain_last_q`, `col_valid_a_q`, `col_valid_b_q` between Row 0 of `systolic_array` and the dual rescalers to isolate drain routing.
- **2-Stage 12×8 Rescaler (`output_rescaler.v`):** Implements `out = min(round(acc·M/2ˢ), 255)` (S4, exact `.5` rounds up). Stage 1 splits `acc[23:0] × M[7:0]` into two `active_in`-gated `12×8` partial products (`prod_lo_q`, `prod_hi_q`); Stage 2 combines to 32 bits, performs shift-first `{prod_full, 1'b0} >> s_s1`, saturates (`|pre_round[32:9] | &pre_round[8:0]`), and outputs 2 pixels/cycle.

### 4.2 Output packer (`rtl/output_packer.v`)

Drops out-of-bounds columns (`pxN_oob_ok`), packs in-range bytes LSB-first into 32-bit words, zero-pads only the final word of a job, pulses `done` for 1 cycle after the last word transfers, and registers `global_stall = flush_pending | skid_vld` with a 1-beat input skid buffer to isolate `out_ready` fanout.

---

## 5. Interface & overlapped-jobs bonus (`+define+OVERLAPPED`)

- **Base design (`rtl/files.f`):** Top ports strictly match §Specification; `ready = (state == ST_IDLE)` (idle-only job acceptance).
- **Overlapped-jobs bonus (`rtl/files_overlapped.f`, `config/config_overlapped.json`, `final_overlapped/`):** Selected cleanly via `+define+OVERLAPPED` / `"VERILOG_DEFINES": ["OVERLAPPED"]` with identical `conv_accel` top ports:
  - Wires `u_input_aligner.input_done` and `u_pixel_serializer.busy` into `u_ctrl_top`.
  - Raises `ready = 1` early during `ST_RUN` when `!pend_valid && input_done && fetch_done && !ser_busy` (meaning Job 1 finished all input writes and all SRAM reads).
  - Buffers Job 2's `(N, K, M, s)` and hazard thresholds in shadow `pend_*` registers while `input_aligner` immediately begins pre-loading Job 2's kernel + up to `23` image rows (`row0_cur` forced to `0` while `pend_valid == 1` to protect SRAM row 0).
  - Performs a 0-idle handoff at Job 1's `done_in` (suppressing `tile_start` during the 1-cycle `job_clear`) while preserving output ordering and 1-cycle `done` per job.

---

## 6. Flip-flop audit (zero bulk storage in FFs)

Extracted directly from the post-PnR gate-level netlists (`final/nl/conv_accel.nl.v` = **`6,457` FFs** base; `final_overlapped/nl/conv_accel.nl.v` = **`6,494` FFs** overlapped, matching `metrics.json` `design__instance__count__class:sequential_cell` exactly):

| Block / Hierarchy | Base FFs | Overlapped FFs | What it stores (spec-legal working-set / pipeline FFs) |
|---|---:|---:|---|
| `u_systolic_array` (64 PEs + skew + drain trigger) | 4,652 | 4,652 | 64× (`acc` 24b, `drain_reg` 24b, `prod_q` 16b, `px_out`/`w_out`, tokens), dual 6-stage W skew (`120`), 11-stage `drain_ready_sr` |
| `u_pixel_serializer` | 1,002 | 1,002 | Mirrored W+E 64B pixel buffer (`buf0..15`), 8×8B chained shift regs (`sr_w/e`), kernel unpacker + 1-hot emit/return FSM |
| `conv_accel` top-level boundary & drain pipe | 289 | 283 | `drain_pair_a/b_q` (48b), control pipeline regs, boundary synchronization / CTS FFs |
| `u_sram_subsystem` | 198 | 198 | Port-1 & kernel posedge `cap_*` + full-cycle `skid_*` capture/control regs |
| `u_rescaler_a` + `u_rescaler_b` (88 + 84) | 172 | 172 | Stage-1 `12×8` partial products (`prod_lo_q`, `prod_hi_q`), pipeline `s_s1`/flags, Stage-2 `px_out` |
| `u_input_aligner` | 55 | 55 | 3-byte residual staging aligner (`buf0..2`), `ker_cnt`, `wr_row_mod24`, `rows_written`, FSM |
| `u_output_packer` | 48 | 48 | 3B residual byte packer, 1-beat `out_ready` skid buffer, `out_data`/`out_valid`/`done`/`global_stall` |
| `u_ctrl_top` | 41 | 84 | Job FSM, `cfg_*_q`, fetch/drain counters, guard LUT (+`43` FFs in overlapped for `pend_*` queue & state) |
| **Total sequential FFs (`metrics.json`)** | **6,457** | **6,494** | **100% working-set / pipeline / control; zero bulk FF buffers** |
| **Bulk image & kernel storage** | **0 FFs** | **0 FFs** | **100% in 2× `1 KB` PDK SRAM macros (`2 KB` total ≤ 8 KB cap)** |

---

## 7. Signoff checks, remaining warnings (FAQ), & `.lib` side effect

- **Forbidden SDC keys (FAQ check):** Neither `config/config.json` nor `config/config_overlapped.json` sets `PNR_SDC_FILE`, `SIGNOFF_SDC_FILE`, `IO_DELAY_CONSTRAINT`, `CLOCK_UNCERTAINTY_CONSTRAINT`, `CLOCK_TRANSITION_CONSTRAINT`, `TIME_DERATING_CONSTRAINT`, `OUTPUT_CAP_LOAD`, `SYNTH_DRIVING_CELL`, or `SYNTH_CLK_DRIVING_CELL`. Verified in `final/sdc/conv_accel.sdc`: `clock_uncertainty = 0.2500 ns`, `input_delay`/`output_delay = 20%` of `CLOCK_PERIOD`.
- **Waived checks:** **None.** Magic DRC = `0`, KLayout DRC = `0`, LVS = `0`, Antenna = `0`, XOR = `0`, Flow errors = `0` on both runs.
- **`.lib` side effect:** Slew extrapolation beyond `0.04 ns` due to the mandatory `max_transition = 0.5 ns` fix (§3.4).
- **Remaining Max Slew & Max Capacitance violations (listed per FAQ):**
  - **Base (`final/metrics.json`, `nom_tt_025C_1v80`):** `183` max-slew violations, `93` max-cap violations *(worst-corner `max_ss_100C_1v60`: `3,665` slew / `107` cap; `nom_ff_n40C_1v95`: `0` slew / `95` cap)*.
  - **Overlapped (`final_overlapped/metrics.json`, `nom_tt_025C_1v80`):** `54` max-slew violations, `98` max-cap violations *(worst-corner `max_ss_100C_1v60`: `4,377` slew / `115` cap; `nom_ff_n40C_1v95`: `0` slew / `98` cap)*.

---

## 8. Final PPA numbers — Base (`final/`) vs. Overlapped Bonus (`final_overlapped/`)

All timing, area, and power values come directly from `final/metrics.json` and `final_overlapped/metrics.json`; cycle counts and correctness were verified with **Icarus Verilog 12.0** (`/usr/bin/iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY=#1`) across all 6 public tests (`tests/public/p1..p6`).

| Metric | Base (`final/`, `base_final`) | Overlapped Bonus (`final_overlapped/`) | Notes / Comparison |
|---|---:|---:|---|
| `CLOCK_PERIOD` | `12.00 ns` | `14.00 ns` | SDC: 20% IO delay, `0.25 ns` unc |
| Setup WS (`nom_tt_025C_1v80`) | `+4.2608 ns` | `+5.0060 ns` | Clean typical corner |
| Hold WS (`nom_tt_025C_1v80`) | `+0.2252 ns` | `+0.3274 ns` | All `ff`/`tt`/`ss` hold corners `> 0` |
| Effective period $T_{\text{eff}}$ | **`7.7392 ns`** | **`8.9940 ns`** | `CLOCK_PERIOD − Setup_WS_tt` |
| `p6` cycles (`K=3` + `K=16`) | `18,791` (`2,747 + 16,044`) | **`18,751`** batch (`18,791` job sum) | **`−40` batch cycles** on `p6`; `−30` on `p4`; `−308` under stalls |
| `p6` execution time | **`0.1454 ms`** | `0.1686 ms` batch (`0.1690 ms` sum) | `cycles × T_eff` |
| Total Area (`stdcell + macro`) | **`0.9968 mm²`** | `1.0136 mm²` | `615,364 + 381,425 µm²` vs. `632,215 + 381,425 µm²` |
| Total Power (`power__total`) | `63.027 mW` | **`21.040 mW`** | Int/Sw/Lkg: `34.59/28.42/0.021` vs. `11.65/9.37/0.021 mW` |
| `p6` Energy (`power × time`) | `9.166 µJ` | **`3.548 µJ`** batch (`3.556 µJ` sum) | Base re-tuning `CLOCK_PERIOD ≥ 14 ns` cuts energy toward `~3.5 µJ` |
| Signoff checks | `0/0 DRC, 0 LVS, 0 Ant, 0 XOR` | `0/0 DRC, 0 LVS, 0 Ant, 0 XOR` | `flow__errors__count = 0` |
| GLS (`iverilog 12.0`, `p1..p6`) | **6 / 6 PASS** (`0` errs) | **6 / 6 PASS** (`0` errs) | Matches `model/gold.py` bit-for-bit |

---

## 9. Repository layout (per handout §13 Table 2 & Dec 15 Bonus FAQ)

```
rtl/                          pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
                              pixel_serializer.v, output_rescaler.v, output_packer.v,
                              ctrl_top.v, conv_accel.v, files.f, files_overlapped.f (+define+OVERLAPPED)
tb/                           per-module + top testbench (tb_conv_accel.v)
tests/public/                 p1..p6 (.in, .exp)
config/config.json            Base LibreLane config (relative dir:: / pdk_dir:: paths only)
config/config_overlapped.json Overlapped LibreLane config (VERILOG_DEFINES: ["OVERLAPPED"])
config/lib/                   Fixed sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib copy
final/                        Submitted Base runs/<tag>/final/ (no odb/mag/mag_gds/klayout_gds; conv_accel.gds.gz)
final_overlapped/             Submitted Overlapped runs/<tag>/final/ (trimmed + conv_accel.gds.gz)
docs/design.md                This design document
```

---

## 10. Team contributions

- **Compute Core (`pe.v`, `systolic_array.v`):** Mirrored W+E 8×8 topology, 2-stage PE MAC + operand isolation, unit tests, overlap stress validation.
- **Memory & Input (`sram_subsystem.v`, `input_aligner.v`, `pixel_serializer.v`):** Day-1 SRAM `.lib` `max_transition = 0.5 ns` patch, unified 2-SRAM (`2 KB`) architecture with mirrored kernel + `clk0`/`clk1` `dlclkp_4` ICGs, 24-row aligner, mirrored 16-word serializer.
- **Output & Control (`output_rescaler.v`, `output_packer.v`, `ctrl_top.v`, `conv_accel.v`):** Dual 12×8 split rescalers, skid-buffered packer, control/drain sequencers, `+define+OVERLAPPED` shadow config queue & zero-idle handoff.
- **Physical Design, PPA & Verification:** Parallel LibreLane 3.0.14 flows, floorplan & PPA sweep scripts (`sweep_librelane.py`, `verify_and_log_ppa.py`), DRC/LVS/Antenna/XOR signoff closure, Icarus 12.0 Base & Overlapped GLS signoff, and `docs/design.md`.
