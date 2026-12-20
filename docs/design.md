# Design Document — 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

**Project:** CMPG307 VLSI Course Project — Convolution Accelerator (RTL to GDS, sky130A)  
**Team repo:** `Systolic-2D-Convolution-Accelerator`  
**Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v`  
**Process / flow:** sky130A PDK, LibreLane 3.0.14, typical corner (`nom_tt_025C_1v80`)  
**Submitted run:** `best_base_1shot` (`final/metrics.json`)  
**Required per:** project handout §13 Table 2 (`docs/design.md`) and §5/§6/§7/§8

---

## Source Papers & Authoritative References

| # | Source | Role in this design | Link |
|---|---|---|---|
| S1 | V. Dumoulin & F. Visin, "A guide to convolution arithmetic for deep learning," 2016 | Convolution arithmetic (output size, MAC count, tiling/halo), kernel-not-flipped convention | https://arxiv.org/abs/1603.07285 |
| S2 | N. P. Jouppi et al., "In-Datacenter Performance Analysis of a Tensor Processing Unit," ISCA 2017 | Weight-stationary systolic array of 8-bit MACs (256×256 scaled down here to 8×8) | https://arxiv.org/abs/1704.04760 |
| S3 | H. Genc et al., "Gemmini: Enabling Systematic Deep-Learning Architecture Evaluation via Full-Stack Integration," DAC 2021 | Systolic-array dataflows (weight-stationary / output-stationary), identical neighbour-only PEs | https://arxiv.org/abs/1911.09925 |
| S4 | B. Jacob et al., "Quantization and Training of Neural Networks for Efficient Integer-Arithmetic-Only Inference," CVPR 2018 | Integer-only rescaling `out = min(round(acc·M/2ˢ), 255)`, round-half-up, saturation | https://arxiv.org/abs/1712.05877 |
| S5 | H. T. Kung, "Why Systolic Architectures?," *IEEE Computer*, vol. 15, no. 1, 1982 | Systolic array discipline: identical cells, nearest-neighbour only, one PE hop/cycle, data reuse | Cited in project handout §4 |
| S6 | Y.-H. Chen, J. Emer, V. Sze, "Eyeriss: A Spatial Architecture for Energy-Efficient Dataflow for Convolutional Neural Networks," ISCA 2016 | CNN spatial dataflows and data-reuse analysis | Cited in project handout §4 |
| S7 | Arm, *AMBA AXI4-Stream Protocol Specification* (IHI 0051), §2 handshake process | `valid`/`ready` stream handshake (`TVALID`/`TREADY`) | https://developer.arm.com/documentation/ihi0051/latest |
| S8 | AMD, *Vitis HLS User Guide* (UG1399), Block-Level Control Protocols | `start`/`ready`/`done` block-level job control protocol | https://docs.amd.com/r/2022.2-English/ug1399-vitis-hls/Block-Level-Control-Protocols |
| S9 | VLSIDA/OpenRAM PR #306: "Do not emit an input max_transition below the library default" | SRAM `.lib` `max_transition` fix (`0.04 → 0.5 ns`), resolves `RSZ-0090` | https://github.com/VLSIDA/OpenRAM/pull/306 |
| S10 | VLSIDA/sky130_sram_macros issue #4 | sky130 SRAM `max_transition` on `addr`/`wmask` pins | https://github.com/VLSIDA/sky130_sram_macros/issues/4 |
| S11 | LibreLane 3.0.14 docs, *Using Macros* | Hard macro integration (`LEF`/`GDS`/`.lib`, PDN macro power pins) | https://github.com/librelane/librelane/blob/3.0.14/docs/source/usage/using_macros.md |

---

## 1. Compute Core — Wave-Pipelined 8×8 Snaked Weight-Stationary Array

### 1.1 Dataflow Choice: 64-PE Snaked Weight-Stationary (WS)

**Decision.** The compute core is an **8×8 = 64-PE snaked Weight-Stationary (WS)** systolic array of identical PEs (`rtl/pe.v`, `rtl/systolic_array.v`). Every PE communicates strictly with its direct neighbours (1 hop/cycle, zero broadcast, zero external adders):

- **Weights stay stationary (`w_reg`)** inside each PE, backed by a **shadow weight register (`w_shadow`)** that shifts North→South down all 8 columns in 8 cycles (`w_shift_en = 1`) while the previous pass computes.
- **Wave-pipelined swap (`swap_in`)**: enters 1 cycle ahead of `psum_in` so `w_reg <= w_shadow` activates on the exact first pixel of the next pass with **0 flush cycles**.
- **Partial sums (`psum`, 24-bit) snake** through the grid: enter `PE(0,0)`, move East on even rows, step South at col 7, move West on odd rows, step South at col 0, and exit `PE(7,0)` (or split into two 4×8 chains for `K ≤ 4`).
- **Pixels contra-flow** along each row (enter East on even rows → flow West; enter West on odd rows → flow East) so each pixel meets its stationary weight at the exact partial-sum cycle.

**Why WS over OS (with numbers).** Compared to our earlier Output-Stationary (OS) 3-SRAM baseline (`opt8_14.5ns`: `22,185` cycles on `p6`, `53.505 mW`, `10.308 µJ`), the wave-pipelined snaked WS array:
- Cuts `p6` (`N=64, K=3` + `N=64, K=16`) cycles from `22,185` → **`14,337` cycles (-35.4%)** (`job0: 2,263`, `job1: 12,074`) with 0-flush pass handoffs and dual-chain `split_mode` for `K ≤ 4`.
- Eliminates PE accumulator drain muxes (`66 FFs/PE` vs `84 FFs/PE` in pipelined OS → `4,113` total array FFs) and groups PE datapath registers under 8 balanced row-level clock enables (`row_en`, 448 FFs/row).
- Drops worst-corner total power from `53.505 mW` → **`12.395 mW` (-76.8%)** and Energy from `10.308 µJ` → **`1.610 µJ` (-84.4%)**.

**Source.** S2 (TPU weight-stationary 8-bit MAC array), S3 (Gemmini WS/OS dataflows), S5 (Kung nearest-neighbour one-hop/cycle discipline). Fixed by handout §4/§Specification: exactly 8×8 identical PEs, neighbour-only, one hop/cycle, every convolution MAC inside the array.

### 1.2 Pipelined 2-Stage PE (`rtl/pe.v`)

**Decision.** Each PE decouples the 8×8 unsigned multiply from the 24-bit accumulate across two cycles with **zero extra partial-sum registers** because `px_in` arrives 1 cycle ahead of `psum_in`:
- **Stage 1 (cycle `t`):** `prod_q <= px_in * w_use` (16-bit), `px_out <= px_in` (8-bit).
- **Stage 2 (cycle `t+1`):** `psum_out <= psum_in + {8'd0, prod_q}` (24-bit), `valid_out <= valid_in`, `swap_out <= swap_in`.

**Accumulator width calculation.** Worst-case `K = 16` full sum is `16² × 255 × 255 = 16,646,400 < 2²⁴ − 1 = 16,777,215`, so 24 bits is exact with zero overflow.

---

## 2. Mapping, Tiling & Large Kernels

### 2.1 Three Automatic Operating Modes (`rtl/ctrl_top.v`)

`ctrl_top.v` selects the array mapping automatically from latched `cfg_k_q` (`K = 2..16`):

| Mode | Condition | Array Mapping | Throughput | Bank 1 Ring Buffer |
|---|---|---|---|---|
| **`split_mode`** | `K ≤ 4` | Splits 8×8 array into **two independent 4×8 chains** (`u_rescaler_a` top + `u_rescaler_b` bottom), computing 4 output rows per pass | **2 px/cycle** | 12-slot × 16-word (192 words, `addr 64..255`), packed 4×8b/word |
| **`mid_mode`** | `5 ≤ K ≤ 8` | Full **8×8 snaked chain** (all `K² ≤ 64` weights resident in one pass) | **1 px/cycle** | 3-slot × 64-word (192 words) for 0-gap back-to-back row-pair launches |
| **`multi_blk`** | `K > 8` (`9..16`) | **4-pass 8×8 tiled snake** (`2×2` blocks of `8×8` weights = up to 256 weights for `K=16`) with overlapped `wload_early_ok` and stall-safe early `rb=1` launch | **1 px/cycle** per pass | Partial sums accumulated in Bank 1 (`addr 64..191`, 2-row 24-bit psum buffer) |

### 2.2 Wave-Pipelined Serializer & Large Kernels (`rtl/pixel_serializer.v`)

- Maintains per-row pass descriptors (`row0`, `has_row1`, `rb`, `cb`, `active`, `wcnt`) that shift every 8 cycles from row 0 down to row 7, enabling **0-flush wave-pipelined pass handoffs**.
- Runs an independent 19-cycle shadow-weight loader on Bank 1 Port 1 (overlapped with Pass 0 when `p_in == 0`).
- **Large kernels (`K = 9..16`, up to 256 weights > 64 PEs):** partitioned into up to four `8×8` weight blocks (`rb ∈ {0,1}`, `cb ∈ {0,1}`). Pass 0 initializes partial sums; Passes 1–3 read prior 24-bit partial sums from Bank 1, stream them into `PE(0,0)`, and write back updated partial sums (or rescale on the final pass).

**Source.** S1 (convolution output size `(N−K+1)²`, halo reuse), handout §4 ("Tiling" & "Large kernels").

---

## 3. Memory Hierarchy & SRAM Subsystem (`rtl/sram_subsystem.v`)

### 3.1 Macros Used & Total Capacity

- **Macros placed:** **2 × `sky130_sram_1kbyte_1rw1r_32x256_8`** (`256 × 32` bits = 1 KB each).
- **Total SRAM capacity:** **2 KB** (25% of the 8 KB limit; macro area `381,425 µm²` = `0.381 mm²`).
- **Why 2 macros instead of 3:** Unifying kernel weights (`addr 0..63`) and partial sums / output ring buffer (`addr 64..255`) inside Bank 1 eliminates the third SRAM macro, saving `190,713 µm²` (`0.191 mm²`) of macro area and `~19.18 pJ/cycle` of idle OpenRAM clock power.

| Macro Instance | Capacity | Address Map | Port 0 (RW) | Port 1 (R) |
|---|---|---|---|---|
| `u_sram_subsystem.u_img_bank0` | 1 KB (`256×32`) | `0..255`: 16-row circular Image buffer (`{row[3:0], wcol[3:0]}`) | `img_wr` (`input_aligner`) / `img_rd0` (odd stream `s=1`) | `img_rd1` (even stream `s=0`) |
| `u_sram_subsystem.u_img_bank1` | 1 KB (`256×32`) | `0..63`: Row-aligned Kernel (`{kr[3:0], kc[3:2]}`); `64..255`: Partial sums / split-mode output ring | `ker_wr` (`ST_KER`) / `psum_wr` (compute) | `ker_rd` (weight load) / `psum_rd` (compute) |

### 3.2 Elastic Read Pipeline & SRAM Clock Gating

- **Posedge capture + 1-cycle elastic skid:** OpenRAM updates `dout` on `negedge clk`. Dedicated fanout-1 posedge capture registers + 1-cycle skid registers make `global_stall` (`en = 0`) 100% lossless with exact 2-cycle read latency.
- **Port-0 SRAM ICGs (`u_icg_b0_clk0`, `u_icg_b1_clk0`):** OpenRAM `.lib` charges `9.589 pJ/edge` (`19.18 pJ/cycle`) on `clk0`/`clk1` even when `csb = 1`. Gating `clk0` per bank with `sky130_fd_sc_hd__dlclkp_4` eliminates idle Port-0 clock power. Port-1 `clk1` runs ungated (`VERILOG_DEFINES: ["NO_SRAM_CLK1_ICG"]`) after A/B sweeps proved it removes the `T/2` cross-macro ICG timing bottleneck and improves both `T_eff` and Energy.
- **Yosys automatic ICG (`SYNTH_CLOCKGATE_MIN_WIDTH: 24`):** Inserts 49 `sky130_fd_sc_hd__dlclkp_4` cells (51 total including the 2 SRAM Port-0 ICGs) — including 8 balanced 448-FF PE row ICGs driven by a 1-bit set/clear + 56-FF shift-chain row enable (`row_clk_en`), a 512-FF `w_shadow` ICG, a 512-FF `px_cur` window-latch ICG, and dual 48-FF split-mode rescaler buffer ICGs — cutting post-PnR worst-corner power to `12.395 mW` (`10.903 mW` TT).

### 3.3 Mandatory `.lib` Fix & Extrapolated-Slew Side Effect

- **Fix applied:** A patched copy of `sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` is stored in `config/lib/` with `max_transition` on `addr0`, `addr1`, and `wmask0` raised from `0.04 ns` to the library default `0.5 ns` (per S9 OpenRAM PR #306 and S10 issue #4, preventing `RSZ-0090`). `config/config.json` points to it via relative `dir::lib/...`.
- **Side effect (stated per handout §6 & §13):** The `.lib` timing lookup tables stop at `0.04 ns` input transition, so any slower input slew on `addr0`/`addr1`/`wmask0` is linearly extrapolated by OpenSTA during static timing analysis.

---

## 4. Output Stage & Interface (`rtl/output_rescaler.v`, `rtl/output_packer.v`, `rtl/input_aligner.v`)

- **Dual 3-Stage Output Rescalers (`u_rescaler_a`, `u_rescaler_b`):** Implement `out = min(round(acc · M / 2ˢ), 255)` with round-half-up (S4, handout §5):
  - Stage 1: Split `24×8` unsigned multiply into two parallel `12×8` partial products (`prod_lo_q`, `prod_hi_q`).
  - Stage 2: 20-bit combine → `prod_full_q[31:0]`.
  - Stage 3: Shift-first 8-bit round-half-up + saturation to `255` (`s == 0` bypass).
- **Output Packer (`rtl/output_packer.v`):** Drops out-of-bounds columns, packs in-bounds pixels LSB-first 4 per 32-bit word continuously across rows, zero-pads only the final word of a job, enforces `out_valid`/`out_ready` (S7) with registered `global_stall` and a 1-beat skid buffer, and pulses `done` for exactly 1 cycle after the last output word transfers.
- **Input Aligner (`rtl/input_aligner.v`):** Unified 3-byte residual aligner with a 2-entry unreset skid FIFO (`skid_d0/d1`) and registered `in_words_rem` counter decouples `in_ready` from Bank-0 stall logic, unpacks `⌈K²/4⌉` kernel words into Bank 1 (`ST_KER`), discards trailing unused kernel bytes so the image starts on a fresh word, then unpacks `⌈N²/4⌉` image words into Bank 0 (`ST_IMG`) with back-pressure (`in_ready`) when Bank 0 Port 0 is busy or the 16-row circular buffer is full. Non-reset input ports pass through explicit `sky130_fd_sc_hd__dlygate4sd3_1` hold buffers (`3×` on `in_data`, `2×` on control/config inputs) for zero synchronous IO hold violations across all 9 corners.
- **Job Control (`rtl/ctrl_top.v`):** Base-design `start`/`ready`/`done` protocol (S8): `ready = 1` only when idle, configuration (`N, K, M, s`) latched on `start && ready`, back-to-back jobs supported without reset.

---

## 5. Flip-Flop Audit (From Synthesis Report, Zero Bulk Storage in FFs)

Total sequential flip-flops from Yosys synthesis (`06-yosys-synthesis/reports/stat.json`: **6,623 DFFs** = `5,851 dfxtp_2` + `736 dfrtp_2` + `36 dfstp_2`, **51 `dlclkp_4` ICGs**; exact match to `final/metrics.json` `design__instance__count__class:sequential_cell = 6623`), broken down by hierarchical block:

| Block | Synthesis FFs | Share | What It Stores (Spec-Legal Working Set) |
|---|---:|---:|---|
| `u_systolic_array` (64 × `pe`) | **4,113** | 62.1% | Per-PE `w_reg` (8b), `w_shadow` (8b), `px_out` (8b), `prod_q` (16b), `psum_out` (24b), `valid_out`/`swap_out` (2b) + array boundary pipeline |
| `u_pixel_serializer` | **1,184** | 17.9% | 8-row contra-flow working-set shift/hold registers, per-row wave-pipelined pass descriptors (`row0`, `has_row1`, `rb`, `cb`, `active`, `wcnt`), 56-FF `row_en_sr` chain, shadow-weight loader state |
| `u_ctrl_top` | **445** | 6.7% | Latched `cfg_*`, 3-mode pass/tile FSMs, Bank-1 ring pointers, stall/handshake counters |
| `conv_accel` (top glue) | **340** | 5.1% | Pipeline boundary registers between array, Bank-1 ring, and dual rescalers |
| `u_sram_subsystem` | **204** | 3.1% | Port-0/Port-1 posedge capture (`cap_*`) + 1-cycle elastic skid (`skid_*`) registers + read-valid control |
| `u_input_aligner` | **117** | 1.8% | 2-entry 32-bit skid FIFO (`skid_d0/d1`), 3-byte residual unpacker (24b), `in_words_rem` + row/col/word counters & FSM |
| `u_rescaler_a` | **88** | 1.3% | 3-stage rescaler pipeline (`prod_lo_q`, `prod_hi_q`, `prod_full_q`, `s_s1/s2`, `px_out`) |
| `u_rescaler_b` | **84** | 1.3% | 3-stage rescaler pipeline (second channel for `split_mode` 2 px/cycle; input gated when non-split) |
| `u_output_packer` | **48** | 0.7% | 3-byte residual packer (24b) + 1-beat skid/output handshake & `done` pulse |
| **Total sequential FFs** | **6,623** | **100.0%** | **100% working set / pipeline / control** |
| **Bulk image / kernel / psum storage** | **0** | **0.0%** | **100% in 2 × 1 KB Sky130 PDK SRAM macros (2 KB total)** |

---

## 6. Flow Configuration, Checks & Waivers

- **Config (`config/config.json`):** `CLOCK_PERIOD = 13.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `DIE_AREA = [0, 0, 1350, 1160]`, `PL_TARGET_DENSITY_PCT = 58`, `GPL/DPL_CELL_PADDING = 1`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 5.55`, `PL_RESIZER_HOLD_SLACK_MARGIN = 0.15`, `GRT_RESIZER_HOLD_SLACK_MARGIN = 0.24`, `RSZ_CORNERS = ["nom_tt_025C_1v80", "min_ff_n40C_1v95", "max_ff_n40C_1v95"]` (grading corner is `nom_tt_025C_1v80`; STA signoff runs all 9 corners), macros at `[65, 700]` and `[805, 700]` (`orientation: "S"`). Every path uses relative `dir::` or `pdk_dir::`.
- **Waived flow checks:** **None.** Every physical and signoff check runs cleanly with **0 errors**:
  - Detailed route DRC: **0** (`route__drc_errors = 0`)
  - Magic DRC: **0** (`magic__drc_error__count = 0`)
  - KLayout DRC: **0** (`klayout__drc_error__count = 0`)
  - LVS: **0** (`design__lvs_error__count = 0`)
  - Antenna: **0** (`antenna__violating__nets = 0`, `antenna__violating__pins = 0`)
  - Magic illegal overlap: **0** (`magic__illegal_overlap__count = 0`)
  - KLayout/Magic XOR: **0** (`design__xor_difference__count = 0`)
  - Setup & Hold at typical (`nom/min/max_tt_025C_1v80`) and fast (`nom/min/max_ff_n40C_1v95`) corners: **0 violations** (`nom_tt` Hold WS `+0.3352 ns`, `max_ff` Hold WS `+0.0760 ns`). Across all 9 corners: **0 reg-to-reg hold violations** (`timing__hold_r2r_vio__count = 0`) and **0 synchronous IO hold violations**. Only `ss_100C_1v60` reports `27`/`20`/`33` asynchronous `rst_n` removal checks (non-judged corner per handout §11, since SRAM macros have typical-corner `.lib` files only, and `rst_n` is an asynchronous power-up reset).

---

## 7. PPA Numbers (Submitted Run `best_base_1shot`, `final/metrics.json`)

| Metric | Value | Calculation / Source |
|---|---:|---|
| `CLOCK_PERIOD` | `13.5 ns` | `config/config.json` |
| Setup WS (`nom_tt_025C_1v80`) | **`+4.4381 ns`** | `timing__setup__ws__corner:nom_tt_025C_1v80` (`TNS = 0`) |
| Effective clock period (`T_eff`) | **`9.0619 ns`** | `13.5 − 4.4381 ns` (`110.35 MHz`) |
| Reference workload cycles (`p6`) | **`14,337 cycles`** | 2 jobs: `N=64, K=3` (`2,263`) + `N=64, K=16` (`12,074`) |
| **Time** | **`0.1299 ms`** | `14,337 × 9.0619 ns = 129,921 ns` |
| Stdcell area | `591,756 µm²` | `design__instance__area__stdcell` (`79,969` cells) |
| Macro area (2 × 1 KB SRAM) | `381,425 µm²` | `design__instance__area__macros` (`2` macros) |
| **Area** (stdcell + macros) | **`0.9732 mm²`** | `591,756 + 381,425 µm²` (die `1.5660 mm²`, util `63.9%`) |
| **Power** (`power__total`, `max_ff`) | **`12.395 mW`** | Internal `8.421 mW` + Switching `3.954 mW` + Leakage `0.020 mW` (`nom_tt`: `10.903 mW`) |
| **Energy** (`power × time`) | **`1.610 µJ`** | `12.395 mW × 0.12992 ms` |
| Hold / Setup repair buffers | `221` / `0` | `design__instance__count__hold/setup_buffer` |
| Hold WS (`nom_tt_025C_1v80`) | `+0.3352 ns` | `0` hold violations in all 6 TT+FF corners; `0` r2r / sync-IO hold violations across all 9 corners |
| Routed wirelength | `1,564,926 µm` | `route__wirelength` |
| Signoff & GLS | **Clean** | `0/0/0` DRC, `0` LVS/Antenna/Overlap/XOR; heavy `#1` & `#0` GLS PASS |

**Comparison vs handout §12 worked example** (best fully correct reference: `0.80 ms`, `0.95 mm²`, `12.0 µJ`):
- Time: `0.1299 / 0.80 = 0.16×` (**6.2× faster**)
- Area: `0.9732 / 0.95 = 1.02×` (within `1.25×`)
- Energy: `1.610 / 12.0 = 0.13×` (**7.5× lower**)

---

## 8. Layout Views (`final/render/` & `docs/render/`)

- `final/render/conv_accel.png` — Full `1350 × 1160 µm` routed layout of `best_base_1shot` with 2 SRAM macros (`bank0` `[65,700]`, `bank1` `[805,700]`, orientation `S`, `260 µm` center channel, `63.9%` core utilization).
- `docs/render/` — Historical floorplan/channel close-up views from baseline development.

---

## 9. Repository Layout (Handout §13 Table 2 + FAQ Rules)

```text
rtl/                 pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
                     pixel_serializer.v, output_rescaler.v, output_packer.v,
                     ctrl_top.v, conv_accel.v, files.f
tb/                  tb_conv_accel.v + per-module unit testbenches
config/config.json   LibreLane 3.0.14 config (relative dir:: / pdk_dir:: paths only)
config/pin_order.cfg IO pin placement config (referenced via dir::pin_order.cfg)
config/lib/          Fixed sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib + .vh
final/               Submitted run's final/ (FAQ-compliant: no odb/mag/mag_gds/klayout_gds;
                     gds/conv_accel.gds.gz gzipped; nl/conv_accel.nl.v & metrics.json intact)
docs/design.md       This design document
```

---

## 10. Team Contributions

- **Member A (Compute Core):** `pe.v`, `systolic_array.v`, unit TBs (`K=3, 16`), snaked WS verification.
- **Member B (Memory & Input):** Day-1 PDK macro check + `.lib` patch, `sram_subsystem.v` (2-SRAM unified bank + Port-0 ICGs + elastic skid), `input_aligner.v`, `pixel_serializer.v` (wave-pipelined serializer + shadow-weight loader).
- **Member C (Output & Control):** `output_rescaler.v` (3-stage pipelined rescaler), `output_packer.v`, `ctrl_top.v` (3-mode sequencer), `conv_accel.v`, full integration.
- **Member D (PD, PPA & Verification):** Hidden-stress suite (`gold.py`), RTL/GLS/PPA scripts, `config/config.json`, floorplan & timing/margin sweeps, DRC/LVS/antenna/XOR closure, GLS sign-off, and design documentation.
