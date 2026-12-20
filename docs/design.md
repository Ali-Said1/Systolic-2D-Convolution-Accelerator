# Design Document — 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

**Project:** CMPG307 VLSI Course Project — Convolution Accelerator (RTL to GDS, sky130A)  
**Team repo:** `Systolic-2D-Convolution-Accelerator`  
**Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v` (bonus variant: `rtl/conv_accel_overlapped.v`)  
**Process / flow:** sky130A PDK, LibreLane 3.0.14, typical corner (`nom_tt_025C_1v80`)  
**Submitted base run:** `ws_opt5_15p0_sm6p35_tt` (`final/metrics.json`)  
**Submitted bonus run:** `ws_overlapped_final` (`final_overlapped/metrics.json`)  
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

**Why WS over OS (with numbers).** Compared to our earlier Output-Stationary (OS) 3-SRAM baseline (`opt8_14.5ns`: `22,185` cycles on `p6`, `53.505 mW`, `10.308 µJ`), and our initial WS baseline (`finalllllll_13p5_sm6p5_dly5_hm27`: `16,015` cycles on `p6`, `31.709 mW`, `4.464 µJ`), the final optimized snaked WS array (`ws_opt5_15p0_sm6p35_tt`):
- Cuts `p6` (`N=64, K=3` + `N=64, K=16`) cycles from `22,185` (OS) → `16,015` (initial WS) → **`14,337` cycles** (`2,263 + 12,074`, **-35.4% vs OS**, **-10.5% vs initial WS**) with 0-flush pass handoffs, dual-chain `split_mode` for `K ≤ 4`, row-reuse pixel forwarding, and word-level `row0` wrap release.
- Eliminates PE accumulator drain muxes (`66 FFs/PE` vs `84 FFs/PE` in pipelined OS → `4,113` total array FFs).
- Drops total power from `53.505 mW` (OS) → `31.709 mW` (initial WS) → **`29.612 mW`** (**-44.7% vs OS**, **-6.6% vs initial WS**) and Energy from `10.308 µJ` → `4.464 µJ` → **`3.982 µJ`** (**-61.4% vs OS**, **-10.8% vs initial WS**).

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

### 2.2 Wave-Pipelined Serializer, Row Reuse & Final RTL Hardening (`rtl/pixel_serializer.v`, `rtl/ctrl_top.v`, `rtl/input_aligner.v`, `rtl/conv_accel.v`)

- **Wave-pipelined descriptors:** Maintains per-row pass descriptors (`row0`, `has_row1`, `rb`, `cb`, `active`, `wcnt`) shifting every 8 cycles from row 0 down to row 7 for **0-flush wave-pipelined pass handoffs**.
- **Row-reuse pixel forwarding:** Forwards odd-row pixels from row `r-1` into even-row `px_cur_e[r]` (`px_cur_o[r-1] -> px_cur_e[r]`), cutting Bank 0 Port 0 occupancy from `100% → 12.5%` for `K ≥ 5` and `75% → 25%` for `K ≤ 4`, eliminating 224 unused `px_nxt` FFs, and registering `px_edge_bus` (+64 FFs) for a net reduction of **-80 FFs** (`6,594 → 6,514`).
- **Word-level `row0` wrap release & stall safety:** Tightened `wload_early_ok`/`psum_rd_busy`, added word-level `row0` circular-buffer release (`r0_safe_wcol` / `wrap_word_ok` via `r0_row0_in` and `r0_cb1_safe_wcol`), tuned `swap_safe = 78`, added sticky `done_seen` in `ST_RUN` (eliminating small-`O` `split_mode` hangs), and mutually gated Bank 1 Port 1 `wload_start` (`dr_rows_pend == 0`) / `dr_act` (`!wload_busy`) for `multi_blk` small-`O` edges (`O ∈ {3,4,5}`).
- **Sticky `g_running` & simplified `p0_nxt_r0`:** Keeping `g_running` asserted until `job_clear` prevents trailing-window pixel truncation on `N=64` heavy-`in_valid`-stall cases (such as `t13`/`t23`), while simplifying `p0_nxt_r0 = g_running ? (g_ph == 3'd7) : (pass_start && cmd_has_row1)` breaks the `g_ph → pass_start → in_ready` critical path and prevents spurious combinational glitching (eliminating a `+3.33 mW` OpenSTA vectorless power spike seen with an earlier `g_drain_tail` fix: `33.005 mW` → **`29.612 mW`**).
- **IO hold hardening & fanout isolation:** Synthesis-only `1× sky130_fd_sc_hd__dlygate4sd3_1` on the 60 non-reset input ports (`rst_n` direct; 54 remain in Base post-PNR, 58 in Overlapped post-PNR after OpenROAD resizing) provides clean `nom_tt` IO hold margin with far fewer repair buffers (`12,567` vs `24,762` in the initial WS baseline). Duplicating local `split_mode_out_q` decouples `split_mode` output-path timing from the systolic array.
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
- **Yosys automatic ICG (`SYNTH_CLOCKGATE_MIN_WIDTH: 24`):** Inserts 95 `sky130_fd_sc_hd__dlclkp_4` cells in Base (97 total including the 2 SRAM Port-0 ICGs) and 96 in Overlapped (98 total), gating idle sequential banks during stall/load phases.

### 3.3 Mandatory `.lib` Fix & Extrapolated-Slew Side Effect

- **Fix applied:** A patched copy of `sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` is stored in `config/lib/` with `max_transition` on `addr0`, `addr1`, and `wmask0` raised from `0.04 ns` to the library default `0.5 ns` (per S9 OpenRAM PR #306 and S10 issue #4, preventing `RSZ-0090`). Both `config/config.json` and `config/config_overlapped.json` point to it via relative `dir::lib/...`.
- **Side effect (stated per handout §6 & §13):** The `.lib` timing lookup tables stop at `0.04 ns` input transition, so any slower input slew on `addr0`/`addr1`/`wmask0` is linearly extrapolated by OpenSTA during static timing analysis.

---

## 4. Output Stage & Interface (`rtl/output_rescaler.v`, `rtl/output_packer.v`, `rtl/input_aligner.v`)

- **Dual 3-Stage Output Rescalers (`u_rescaler_a`, `u_rescaler_b`):** Implement `out = min(round(acc · M / 2ˢ), 255)` with round-half-up (S4, handout §5):
  - Stage 1: Split `24×8` unsigned multiply into two parallel `12×8` partial products (`prod_lo_q`, `prod_hi_q`).
  - Stage 2: 20-bit combine → `prod_full_q[31:0]`.
  - Stage 3: Shift-first 8-bit round-half-up + saturation to `255` (`s == 0` bypass).
- **Output Packer (`rtl/output_packer.v`):** Drops out-of-bounds columns, packs in-bounds pixels LSB-first 4 per 32-bit word continuously across rows, zero-pads only the final word of a job, enforces `out_valid`/`out_ready` (S7) with registered `global_stall` and a 1-beat skid buffer, and pulses `done` for exactly 1 cycle after the last output word transfers.
- **Input Aligner (`rtl/input_aligner.v`):** Unified 3-byte residual aligner unpacks `⌈K²/4⌉` kernel words into Bank 1 (`ST_KER`), discards trailing unused kernel bytes so the image starts on a fresh word, then unpacks `⌈N²/4⌉` image words into Bank 0 (`ST_IMG`) with back-pressure (`in_ready`) when Bank 0 Port 0 is busy or the 16-row circular buffer is full.
- **Job Control (`rtl/ctrl_top.v`):** Base-design `start`/`ready`/`done` protocol (S8): `ready = 1` only when idle, configuration (`N, K, M, s`) latched on `start && ready`, back-to-back jobs supported without reset. (See Section 8 for the `_overlapped` bonus variant.)

---

## 5. Flip-Flop Audit (From Synthesis Report, Zero Bulk Storage in FFs)

Total sequential flip-flops in the submitted Base design from Yosys synthesis (`06-yosys-synthesis/conv_accel.nl.v` and `stat.json`: **6,514 DFFs** = `4,627 dfxtp_2 + 1,852 dfrtp_2 + 35 dfstp_2`, **97 `dlclkp_4` ICGs**; exact match to `final/metrics.json` `design__instance__count__class:sequential_cell = 6514`), broken down by hierarchical block:

| Block | Base FFs | Share | Overlapped FFs | What It Stores (Spec-Legal Working Set) |
|---|---:|---:|---:|---|
| `u_systolic_array` (64 × `pe`) | **4,113** | 63.1% | **4,113** | Per-PE `w_reg` (8b), `w_shadow` (8b), `px_out` (8b), `prod_q` (16b), `psum_out` (24b), `valid_out`/`swap_out` (2b) + array boundary pipeline |
| `u_pixel_serializer` | **1,125** | 17.3% | **1,125** | 8-row contra-flow working-set shift/hold registers (with `px_cur_o[r-1] → px_cur_e[r]` reuse), registered `px_edge_bus`, pass descriptors, shadow-weight loader |
| `u_ctrl_top` | **445** | 6.8% | **503** | Latched `cfg_*`, 3-mode pass/tile FSMs, Bank-1 ring pointers, stall/handshake counters (`+58` FFs in Overlapped for 2nd `next_*` cfg bank + `job_queued`) |
| `conv_accel` (top glue) | **332** | 5.1% | **333** | Pipeline boundary registers between array, Bank-1 ring, and dual rescalers (`+1` in Overlapped) |
| `u_sram_subsystem` | **204** | 3.1% | **204** | Port-0/Port-1 posedge capture (`cap_*`) + 1-cycle elastic skid (`skid_*`) registers + read-valid control |
| `u_rescaler_a` | **88** | 1.4% | **88** | 3-stage rescaler pipeline (`prod_lo_q`, `prod_hi_q`, `prod_full_q`, `s_s1/s2`, `px_out`) |
| `u_rescaler_b` | **84** | 1.3% | **84** | 3-stage rescaler pipeline (second channel for `split_mode` 2 px/cycle) |
| `u_input_aligner` | **75** | 1.2% | **87** | 3-byte residual unpacker (24b) + row/col/word counters & FSM (`+12` in Overlapped for `input_done`/gating) |
| `u_output_packer` | **48** | 0.7% | **48** | 3-byte residual packer (24b) + 1-beat skid/output handshake & `done` pulse |
| **Total sequential FFs** | **6,514** | **100.0%** | **6,585** | **100% working set / pipeline / control** |
| **Bulk image / kernel / psum storage** | **0** | **0.0%** | **0** | **100% in 2 × 1 KB Sky130 PDK SRAM macros (2 KB total)** |

---

## 6. Flow Configuration, Checks & Waivers

- **Config (`config/config.json` and `config/config_overlapped.json`):** Identical PD settings (only the 3 `_overlapped` RTL source files differ): `CLOCK_PERIOD = 15.0 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = ["NO_SRAM_CLK1_ICG"]`, `DIE_AREA = [0, 0, 1450, 1250]`, `PL_TARGET_DENSITY_PCT = 50`, `GPL/DPL_CELL_PADDING = 1`, `RSZ_CORNERS = CTS_CORNERS = ["nom_tt_025C_1v80"]`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 6.35` (tuned just below the OpenRAM falling-edge half-cycle wall `T_clk/2 − 1.3`), `PL_RESIZER_HOLD_SLACK_MARGIN = 0.18`, `GRT_RESIZER_HOLD_SLACK_MARGIN = 0.29`, `CTS_MAX_CAP = 0.15`, `CTS_CLK_MAX_WIRE_LENGTH = 500`, macros at `[80, 780]` and `[890, 780]` (`orientation: "S"`). Every path uses relative `dir::` or `pdk_dir::`. Zero forbidden SDC override keys are set (`create_clock 15.0000`, `set_clock_uncertainty 0.2500`, `set_input_delay 3.0000`, `set_output_delay 3.0000` verified in both `final/sdc/conv_accel.sdc` and `final_overlapped/sdc/conv_accel.sdc`).
- **Waived flow checks:** **None.** Both Base (`ws_opt5_15p0_sm6p35_tt`) and Overlapped (`ws_overlapped_final`) pass every signoff check with **0 errors**:
  - Detailed route DRC: **0** (`route__drc_errors = 0`)
  - Magic DRC: **0** (`magic__drc_error__count = 0`)
  - KLayout DRC: **0** (`klayout__drc_error__count = 0`)
  - LVS: **0** (`design__lvs_error__count = 0`)
  - Antenna: **0** (`antenna__violating__nets = 0`, `antenna__violating__pins = 0`)
  - Magic illegal overlap: **0** (`magic__illegal_overlap__count = 0`)
  - KLayout/Magic XOR: **0** (`design__xor_difference__count = 0`)
  - Setup & Hold violations (`nom_tt_025C_1v80` grading corner): **0** (`timing__setup_vio__count = 0`, `timing__hold_vio__count = 0`; Base `hold_ws = +0.1070 ns`, Overlapped `hold_ws = +0.0947 ns`)
- **Non-blocking electrical warnings (`nom_tt_025C_1v80` / all-corner):**
  - Base (`final/metrics.json`): `max_cap = 16` (`60` all-corner), `max_slew = 990` (`11,661` all-corner).
  - Overlapped (`final_overlapped/metrics.json`): `max_cap = 24` (`73` all-corner), `max_slew = 862` (`11,276` all-corner).
- **Corner note:** Per TA guidance, timing closure targets the grading typical corner (`nom_tt_025C_1v80`), which has zero setup and zero hold violations in both designs; fast/slow corner hold reports emitted by LibreLane multi-corner STA are non-blocking.

---

## 7. PPA Numbers & Verification (Base Run `ws_opt5_15p0_sm6p35_tt`, `final/metrics.json`)

| Metric | Initial WS Baseline (`main`) | Submitted Base (`ws_opt5`) | Calculation / Source |
|---|---:|---:|---|
| `CLOCK_PERIOD` | `13.5 ns` | **`15.0 ns`** | `config/config.json` |
| Setup WS (`nom_tt_025C_1v80`) | `+4.7088 ns` | **`+5.6207 ns`** | `timing__setup__ws__corner:nom_tt_025C_1v80` (`TNS = 0`) |
| Effective clock period (`T_eff`) | `8.7912 ns` | **`9.3793 ns`** | `15.0 − 5.620728 ns` |
| Reference workload cycles (`p6`) | `16,015 cycles` | **`14,337 cycles`** | `2,263 + 12,074` (`-10.5%` vs initial WS) |
| **Time** | `0.1408 ms` | **`0.1345 ms`** | `14,337 × 9.379272 ns = 134,471 ns` |
| Stdcell area | `631,338 µm²` (`88,655`) | **`576,792 µm²` (`76,778`)** | `design__instance__area__stdcell` |
| Macro area (2 × 1 KB SRAM) | `381,425 µm²` | **`381,425 µm²`** | `design__instance__area__macros` (`2` macros) |
| **Area** (stdcell + macros) | `1.0128 mm²` | **`0.9582 mm²`** | `576,792 + 381,425 µm²` (die `1.8125 mm²`, util `54.3%`) |
| **Power** (`power__total`) | `31.709 mW` | **`29.612 mW`** | Internal `21.329 mW` + Switching `8.263 mW` + Leakage `0.0203 mW` |
| **Energy** (`power × time`) | `4.464 µJ` | **`3.982 µJ`** | `29.612 mW × 0.134471 ms` (`-10.8%` vs initial WS) |
| Hold WS (`nom_tt_025C_1v80`) | `+0.3897 ns` | **`+0.1070 ns`** | `0` hold violations in `nom_tt_025C_1v80` |
| Timing repair buffers (hold / setup) | `24,762` (`158` / `77`) | **`12,567` (`3,139` / `13`)** | `design__instance__count__class:timing_repair_buffer` |
| Clock buffers / inverters / ICGs | `1,119 / 326 / 97` | **`1,216 / 323 / 97`** | `clkbuf` / `clkinv` / `dlclkp_4` |
| Routed wirelength | `1,730,451 µm` | **`1,676,676 µm`** | `route__wirelength` |
| Signoff (`route/magic/KL/LVS/XOR/ant/ovl`) | `0/0/0/0/0/0/0` | **`0/0/0/0/0/0/0`** | Clean across all physical signoff checks |

**Comparison vs handout §12 worked example** (reference: `0.80 ms`, `0.95 mm²`, `12.0 µJ`):
- Time: `0.1345 / 0.80 = 0.17×` (**5.9× faster**)
- Area: `0.9582 / 0.95 = 1.01×` (virtually equal to reference area, well within `1.25×`)
- Energy: `3.982 / 12.0 = 0.33×` (**3.0× lower**)

**Base verification summary (0 RTL warnings, 0 interface errors):**
- **RTL compile (`/usr/bin/iverilog -g2005 -Wall`):** `0` RTL warnings (only PDK macro timescale inheritance notice).
- **RTL simulation:** **`63/63` suites PASS** — `6/6` public + `20/20` hidden (`h01`–`h20`) + `35/35` torture (268 jobs covering small-`O`, heavy stalls, `N=64` wrap, arithmetic boundaries, 20-job marathons) + `2/2` back-to-back residue tests (all-255 `K=16` followed by all-zero kernel/image, `M=1, s=0`, 20 jobs).
- **Official `-DUNIT_DELAY=#1` raw-PDK GLS (`final/nl/conv_accel.nl.v`):** **`40/40` suites PASS** — `6/6` public + `20/20` hidden + `12/12` hardest torture + `2/2` all-255→all-zero residue.

---

## 8. Bonus — Overlapped Jobs (`_overlapped`, `final_overlapped/`)

### 8.1 Architecture (`rtl/input_aligner_overlapped.v`, `rtl/ctrl_top_overlapped.v`, `rtl/conv_accel_overlapped.v`)

The bonus variant keeps the **exact same 8×8 compute core, 2 × 1 KB SRAMs, serializer, rescalers, and packer** untouched, adding only overlapped-job acceptance across the `start`/`ready`/`done` interface (leaving the Base submission completely separate in `rtl/files.f`, `config/config.json`, and `final/`):

- **Second configuration bank (`+58` FFs in `ctrl_top_overlapped.v`):** Adds `job_queued` and shadow `next_n/k/m/s/o/split/multi/o_m1/dr_last_x/k_m1_q` registers so job `j+1` can be latched while job `j` is still draining/finishing.
- **Early `ready` assertion:** `early_ready = ((state == ST_RUN) || (state == ST_WAIT_DONE)) && !job_queued && input_done && all_launched && !wload_busy` allows accepting job `j+1` as soon as job `j`'s input stream and pass launches complete (`ready = (state == ST_IDLE) || early_ready`).
- **Safe SRAM & `split_mode` handoff (`+12` FFs in `input_aligner_overlapped.v`, `+1` in top glue):**
  - `ker_wr_ok` gates Bank 1 kernel writes (`addr 0..63`) until job `j` finishes draining all queued passes and rescaler outputs.
  - `img_wr_ok` gates Bank 0 image writes until `all_launched && !any_row_active && !any_act_d1 && !any_act_d2`.
  - `split_mode_load` / `split_mode_next` swap array topology cleanly at `cur_job_finishing` without corrupting in-flight outputs.

### 8.2 Base vs. Overlapped Comparison (Identical `15.0 ns` Flow Config)

| Metric | Base (`ws_opt5_15p0_sm6p35_tt`) | Overlapped (`ws_overlapped_final`) | Delta |
|---|---:|---:|---:|
| Setup WS / `T_eff` (`nom_tt`) | `+5.6207 ns` / `9.3793 ns` | **`+5.5918 ns` / `9.4082 ns`** | `+0.31%` |
| Hold WS / vio (`nom_tt`) | `+0.1070 ns` / `0` | **`+0.0947 ns` / `0`** | Clean |
| Area (stdcell + macros) | `0.9582 mm²` (`576,792` + `381,425`) | **`0.9618 mm²` (`580,372` + `381,425`)** | **`+0.38%`** |
| Stdcell count / util | `76,778` / `54.3%` | **`76,871` / `54.5%`** | `+0.12%` |
| Sequential FFs / `dlclkp_4` ICGs | `6,514` / `97` | **`6,585` / `98`** | `+71 FFs / +1 ICG` |
| Timing repair buffers (hold / setup) | `12,567` (`3,139` / `13`) | **`12,136` (`2,877` / `11`)** | `-431` |
| Routed wirelength | `1,676,676 µm` | **`1,677,909 µm`** | `+0.07%` |
| Power (`power__total`) | `29.612 mW` | **`28.833 mW`** (`20.996` int + `7.817` sw + `0.0203` lk) | **`-2.6%`** |
| `p6` batch cycles / Time | `14,338` / `0.1345 ms` | **`14,304` (`1` overlap) / `0.1346 ms`** | **`-34 cyc`** |
| `p6` Energy (`power × time`) | `3.982 µJ` | **`3.880 µJ`** | **`-2.6%`** |
| Signoff (`route/magic/KL/LVS/XOR/ant/ovl`) | `0/0/0/0/0/0/0` | **`0/0/0/0/0/0/0`** | Clean |

### 8.3 Overlapped Batch-Cycle Speedup & Verification (`-DUNIT_DELAY=#1` Raw-PDK GLS)

| Batch Suite | Jobs | Base Batch Cycles | Overlapped Batch Cycles | Overlapped Accepts | Savings |
|---|---:|---:|---:|---:|---:|
| `p4` (public multi-job) | 3 | `2,120` | **`2,084`** | `2` | **`-36 cyc (-1.7%)`** |
| `p6` (public `N=64` pair) | 2 | `14,338` | **`14,304`** | `1` | **`-34 cyc (-0.2%)`** |
| `e1_full_preload` (`stall_out 85,20`) | 8 | `14,582` | **`13,818`** | `7/7` | **`-764 cyc (-5.2%)`** |
| `e2_64_outstall` (`stall_out 60,12`) | 3 | `50,394` | **`49,976`** | `2/2` | **`-418 cyc (-0.8%)`** |
| `e3_zero_delay_alt` (`in 20,3`, `out 70,15`) | 16 | `19,014` | **`18,496`** | `15/15` | **`-518 cyc (-2.7%)`** |

- **RTL compile (`/usr/bin/iverilog -g2005 -Wall -f rtl/files_overlapped.f`):** `0` RTL warnings.
- **RTL simulation:** **`66/66` suites PASS** (`6` public + `20` hidden + `35` torture + `2` all-255→all-zero residue + `3` preload/stall overlap stress).
- **Official `-DUNIT_DELAY=#1` raw-PDK GLS (`final_overlapped/nl/conv_accel.nl.v`):** **`37/37` suites PASS, `0` interface errors** (`6/6` public + `20/20` hidden + `2/2` residue + `6/6` torture + `3/3` preload/stall stress).

---

## 9. Layout Views (`docs/render/`)

- `docs/render/01_layout_full.png` — Full `1450 × 1250 µm` routed floorplan view showing the 2 SRAM macros (`bank0` `[80,780]`, `bank1` `[890,780]`, orientation `S`). *(Historical render from initial WS baseline; submitted GDS renders live at `final/render/conv_accel.png` and `final_overlapped/render/conv_accel.png`.)*
- `docs/render/02_placement_only.png` — Standard-cell placement and macro floorplan.
- `docs/render/03_zoom_sram_gap.png` — Zoomed view of the `330 µm` center routing channel between the two SRAM macros.

---

## 10. Repository Layout (Handout §13 Table 2 + FAQ Rules)

```text
rtl/                        pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
                            pixel_serializer.v, output_rescaler.v, output_packer.v,
                            ctrl_top.v, conv_accel.v, files.f
                            (+ bonus: input_aligner_overlapped.v, ctrl_top_overlapped.v,
                             conv_accel_overlapped.v, files_overlapped.f)
tb/                         tb_conv_accel.v + per-module unit testbenches
tests/public/               Official public test vectors (untouched)
tests/hidden/               20 hidden stress/edge test suites (h01..h20)
config/config.json          Base LibreLane 3.0.14 config (relative dir:: / pdk_dir:: paths)
config/config_overlapped.json Overlapped bonus LibreLane 3.0.14 config
config/pin_order.cfg        IO pin placement config (referenced via dir::pin_order.cfg)
config/lib/                 Fixed sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib + .vh
final/                      Submitted Base ws_opt5_15p0_sm6p35_tt final/ (FAQ-compliant:
                            no odb/mag/mag_gds/klayout_gds; gds/conv_accel.gds.gz 7.2 MB;
                            nl/conv_accel.nl.v & metrics.json intact; max file 61 MB)
final_overlapped/           Submitted Bonus ws_overlapped_final final/ (FAQ-compliant:
                            no odb/mag/mag_gds/klayout_gds; gds/conv_accel.gds.gz 7.2 MB;
                            nl/conv_accel.nl.v & metrics.json intact; max file 61 MB)
scripts/opt_results.csv     Full sweep history (baseline, ws_opt1..ws_opt5, ws_overlapped_final)
docs/design.md              This design document
```

---

## 11. Team Contributions

- **Member A (Compute Core):** `pe.v`, `systolic_array.v`, unit TBs (`K=3, 16`), snaked WS verification.
- **Member B (Memory & Input):** Day-1 PDK macro check + `.lib` patch, `sram_subsystem.v` (2-SRAM unified bank + Port-0 ICGs + elastic skid), `input_aligner.v`, `pixel_serializer.v` (wave-pipelined serializer, row reuse, sticky `g_running`, shadow-weight loader).
- **Member C (Output & Control):** `output_rescaler.v` (3-stage pipelined rescaler), `output_packer.v`, `ctrl_top.v` (3-mode sequencer, `done_seen`, Bank-1 gating), `conv_accel.v`, `_overlapped` bonus variant, full integration.
- **Member D (PD, PPA & Verification):** Hidden-stress/torture/residue suites (`gold.py`), RTL/GLS/PPA scripts (`-DUNIT_DELAY=#1` fix), `config/config.json` & `config_overlapped.json`, floorplan & timing/margin sweeps, DRC/LVS/antenna/XOR closure, GLS sign-off, and design documentation.
