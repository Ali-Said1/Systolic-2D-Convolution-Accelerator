# Design Document — 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

**Project:** CMPG307 VLSI Course Project — Convolution Accelerator (RTL to GDS, sky130A)  
**Team repo:** `Systolic-2D-Convolution-Accelerator`  
**Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v` (bonus variant: `rtl/conv_accel_overlapped.v`)  
**Process / flow:** sky130A PDK, LibreLane 3.0.14, typical grading corner (`nom_tt_025C_1v80`)  
**Submitted base run:** `best_base_1shot` (`final/metrics.json`)  
**Submitted bonus run:** `ws_overlapped_abs_4sram` (`final_overlapped/metrics.json`)  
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

**Why WS over OS (with numbers).** Compared to our earlier Output-Stationary (OS) 3-SRAM baseline (`opt8_14.5ns`: `22,185` cycles on `p6`, `53.505 mW`, `10.308 µJ`), and our initial WS baseline (`finalllllll_13p5_sm6p5_dly5_hm27`: `16,015` cycles on `p6`, `31.709 mW`, `4.464 µJ`), our submitted Base design (`best_base_1shot`):
- Cuts `p6` (`N=64, K=3` + `N=64, K=16`) cycles from `22,185` (OS) → `16,015` (initial WS) → **`14,337` cycles** (`2,263 + 12,074`, **-35.4% vs OS**, **-10.5% vs initial WS**) with 0-flush pass handoffs, dual-chain `split_mode` for `K ≤ 4`, row-reuse pixel forwarding, and word-level `row0` wrap release.
- Eliminates PE accumulator drain muxes (`66 FFs/PE` vs `84 FFs/PE` in pipelined OS → `4,113` total array FFs).
- Drops total power from `53.505 mW` (OS) → `31.709 mW` (initial WS) → **`12.395 mW`** (**-76.8% vs OS**, **-60.9% vs initial WS**) and Energy from `10.308 µJ` → `4.464 µJ` → **`1.610 µJ`** (**-84.4% vs OS**, **-63.9% vs initial WS**) through balanced per-row PE clock gating and unreset low-duty datapath banks.

**Source.** S2 (TPU weight-stationary 8-bit MAC array), S3 (Gemmini WS/OS dataflows), S5 (Kung nearest-neighbour one-hop/cycle discipline). Fixed by handout §4/§Specification: exactly 8×8 identical PEs, neighbour-only, one hop/cycle, every convolution MAC inside the array.

### 1.2 Pipelined 2-Stage PE with Balanced Row-Level Clock Gating (`rtl/pe.v`, `rtl/systolic_array.v`)

**Decision.** Each PE decouples the 8×8 unsigned multiply from the 24-bit accumulate across two cycles with **zero extra partial-sum registers** because `px_in` arrives 1 cycle ahead of `psum_in`:
- **Stage 1 (cycle `t`):** `prod_q <= px_in * w_use` (16-bit), `px_out <= px_in` (8-bit). Direct unsigned multiply removes redundant `w_nz`/`px_eff` operand-isolation gates while keeping `w_use = swap_in ? w_shadow : w_reg`.
- **Stage 2 (cycle `t+1`):** `psum_out <= psum_in + {8'd0, prod_q}` (24-bit), `valid_out <= valid_in`, `swap_out <= swap_in`.
- **Low-power clock gating:** `w_shadow` shifts on one shared `512`-FF ICG (`en && w_shift_en`), while datapath FFs (`px_out`, `prod_q`, `psum_out`, `w_reg`) share **8 balanced per-row ICGs** (`row_en = en & row_clk_en[r]`, ~448 FFs/row) driven by an exact `8*r`-cycle shift chain (`row_en_sr[55:0]`) inside `pixel_serializer.v`.

**Accumulator width calculation.** Worst-case `K = 16` full sum is `16² × 255 × 255 = 16,646,400 < 2²⁴ − 1 = 16,777,215`, so 24 bits is exact with zero overflow.

---

## 2. Mapping, Tiling, Large Kernels & Power/Timing Hardening

### 2.1 Three Automatic Operating Modes (`rtl/ctrl_top.v`)

`ctrl_top.v` selects the array mapping automatically from latched `cfg_k_q` (`K = 2..16`):

| Mode | Condition | Array Mapping | Throughput | Ring Buffer |
|---|---|---|---|---|
| **`split_mode`** | `K ≤ 4` | Splits 8×8 array into **two independent 4×8 chains** (`u_rescaler_a` top + `u_rescaler_b` bottom), computing 4 output rows per pass | **2 px/cycle** | 12-slot × 16-word (192 words, `addr 64..255` Base / `0..191` Bonus), packed 4×8b/word |
| **`mid_mode`** | `5 ≤ K ≤ 8` | Full **8×8 snaked chain** (all `K² ≤ 64` weights resident in one pass) | **1 px/cycle** | 3-slot × 64-word (192 words) for 0-gap back-to-back row-pair launches |
| **`multi_blk`** | `K > 8` (`9..16`) | **4-pass 8×8 tiled snake** (`2×2` blocks of `8×8` weights = up to 256 weights for `K=16`) with overlapped `wload_early_ok` and stall-safe early `rb=1` launch | **1 px/cycle** per pass | Partial sums accumulated in Bank 1 (`addr 64..191` Base; double-buffered 2-pair `0..255` Bonus) |

### 2.2 Wave-Pipelined Serializer, Unreset Low-Duty Banks & Timing Closure

- **Wave-pipelined descriptors (`rtl/pixel_serializer.v`):** Maintains per-row pass descriptors (`row0`, `has_row1`, `rb`, `cb`, `active`, `wcnt`) shifting every 8 cycles from row 0 down to row 7 for **0-flush wave-pipelined pass handoffs**, with row-reuse forwarding (`px_cur_o[r-1] → px_cur_e[r]`) cutting Bank 0 Port 0 occupancy from `100% → 12.5%` (`K ≥ 5`) and `75% → 25%` (`K ≤ 4`).
- **Low-power unreset datapath banks:** Pure datapath registers (`px_cur` 512 FFs @ 12.5% duty `en & latch_win_q`, `px_nxt` 288 FFs, `px_edge_bus` 64 FFs, `wl_lo_word`/`w_load_bus` 96 FFs, `sa_psum_in` 24 FFs, plus `ta_buf0/1`, `tb_buf0/1`, `dr_hi_hold` 112 FFs in `ctrl_top.v`) drop async resets so Yosys infers clean low-duty `dlclkp_4` ICGs — cutting total ICG count from `97 → 51` in Base and slashing power from `29.612 mW` → **`12.395 mW`**.
- **Balanced 8-row PE clock-gate shift chain:** `row0_en_q` + `row0_tail` + `row_en_sr[55:0]` enables each PE row strictly during its active wave window, giving low OpenSTA BDD duty across all 8 rows.
- **2-entry unreset input skid FIFO (`rtl/input_aligner.v`):** Replaces the 1-entry skid with a 2-entry unreset skid FIFO (`skid_d0`, `skid_d1`) plus an 11-bit exact `in_words_rem` counter computed 1 cycle after `job_start`. This **completely severs `g_ph`, `img_p0_busy`, `r0_safe_wcol`, and `core_ready` from external `in_ready`**, eliminating the #1 cross-module setup critical path.
- **Operand isolation & IO hold hardening (`rtl/conv_accel.v`):** `u_rescaler_b.acc_in` is forced to `24'd0` outside `split_mode`. Synthesis-only delay chains (`3× sky130_fd_sc_hd__dlygate4sd3_1` on `in_data[31:0]`, `2×` on non-reset control ports, `rst_n` direct; `131` cells Base, `142` cells Overlapped post-PNR) achieve **0 hold violations across all 6 TT+FF corners**. Duplicated local `split_mode_out_q` decouples array topology switching.
- **Word-level `row0` release & stall safety:** Tightened `wload_early_ok`/`psum_rd_busy`, word-level `row0` circular-buffer release (`r0_safe_wcol` / `wrap_word_ok`), sticky `done_seen` in `ST_RUN`, and mutually gated Bank 1 Port 1 `wload_start`/`dr_act` keep `multi_blk` `O ∈ {1..5}` and heavy `N=64` stalls 100% lossless.
- **Large kernels (`K = 9..16`):** Partitioned into up to four `8×8` weight blocks (`rb ∈ {0,1}`, `cb ∈ {0,1}`). Pass 0 initializes partial sums; Passes 1–3 read prior 24-bit partial sums from SRAM, stream them into `PE(0,0)`, and write back updated partial sums (or rescale on the final pass).

**Source.** S1 (convolution output size `(N−K+1)²`, halo reuse), handout §4 ("Tiling" & "Large kernels").

---

## 3. Memory Hierarchy & SRAM Subsystem

### 3.1 Macros Used & Total Capacity

- **Base (`rtl/sram_subsystem.v`):** **2 × `sky130_sram_1kbyte_1rw1r_32x256_8`** = **2 KB** (25% of the 8 KB limit; macro area `381,425 µm²` = `0.381 mm²`). Unifies kernel (`0..63`) and partial sums / output ring (`64..255`) inside Bank 1.
- **Overlapped Bonus (`rtl/sram_subsystem_overlapped.v`):** **4 × `sky130_sram_1kbyte_1rw1r_32x256_8`** = **4 KB** (50% of the 8 KB limit; macro area `762,850 µm²` = `0.763 mm²`). Adds ping-pong image buffering (`u_img_bank0_a/b`), a dedicated ping-pong kernel bank (`u_ker_bank`), and a dedicated 256-word psum/ring bank (`u_psum_bank`) — see Section 8.

| Base Macro Instance | Capacity | Address Map | Port 0 (RW) | Port 1 (R) |
|---|---|---|---|---|
| `u_sram_subsystem.u_img_bank0` | 1 KB (`256×32`) | `0..255`: 16-row circular Image buffer (`{row[3:0], wcol[3:0]}`) | `img_wr` (`input_aligner`) / `img_rd0` (`s=1`) | `img_rd1` (`s=0`) |
| `u_sram_subsystem.u_img_bank1` | 1 KB (`256×32`) | `0..63`: Row-aligned Kernel (`{kr[3:0], kc[3:2]}`); `64..255`: Partial sums / split ring | `ker_wr` (`ST_KER`) / `psum_wr` (compute) | `ker_rd` (weight load) / `psum_rd` (compute) |

### 3.2 Elastic Read Pipeline & SRAM Clock Gating

- **Posedge capture + 1-cycle elastic skid:** OpenRAM updates `dout` on `negedge clk`. Dedicated fanout-1 posedge capture registers + 1-cycle skid registers make `global_stall` (`en = 0`) 100% lossless with exact 2-cycle read latency.
- **Base SRAM ICGs:** Per-bank `sky130_fd_sc_hd__dlclkp_4` gates `clk0` (`u_icg_b0_clk0`, `u_icg_b1_clk0`); `clk1` runs ungated (`VERILOG_DEFINES: ["NO_SRAM_CLK1_ICG"]`) in Base.
- **Overlapped Bonus SRAM ICGs:** `VERILOG_DEFINES: []` — **all 4 `clk0` AND all 4 `clk1` ports** are individually gated with `dlclkp_4`, slashing 4-SRAM Macro power (`nom_tt`) to just **`0.247 mW`** (`2.7%` of total power)!

### 3.3 Mandatory `.lib` Fix & Extrapolated-Slew Side Effect

- **Fix applied:** A patched copy of `sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` is stored in `config/lib/` with `max_transition` on `addr0`, `addr1`, and `wmask0` raised from `0.04 ns` to the library default `0.5 ns` (per S9 OpenRAM PR #306 and S10 issue #4, preventing `RSZ-0090`). Both `config/config.json` and `config/config_overlapped.json` reference it via relative `dir::lib/...`.
- **Side effect (stated per handout §6 & §13):** The `.lib` timing lookup tables stop at `0.04 ns` input transition, so any slower input slew on `addr0`/`addr1`/`wmask0` is linearly extrapolated by OpenSTA during static timing analysis.

---

## 4. Output Stage & Interface (`rtl/output_rescaler.v`, `rtl/output_packer.v`, `rtl/input_aligner.v`)

- **Dual 3-Stage Output Rescalers (`u_rescaler_a`, `u_rescaler_b`):** Implement `out = min(round(acc · M / 2ˢ), 255)` with round-half-up (S4, handout §5): Stage 1 split `12×8` partial products → Stage 2 20-bit combine → Stage 3 shift-first round-half-up + saturate to `255` (`s == 0` bypass).
- **Output Packer (`rtl/output_packer.v`):** Drops out-of-bounds columns, packs in-bounds pixels LSB-first 4 per 32-bit word continuously across rows, zero-pads only the final word of a job, enforces `out_valid`/`out_ready` (S7) with registered `global_stall` and a 1-beat skid buffer, and pulses `done` for exactly 1 cycle after the last output word transfers.
- **Input Aligner (`rtl/input_aligner.v`):** Unified 3-byte residual aligner with 2-entry unreset input skid FIFO + 11-bit word counter unpacks `⌈K²/4⌉` kernel words (`ST_KER`), discards trailing unused kernel bytes, then unpacks `⌈N²/4⌉` image words (`ST_IMG`) into the 16-row circular image buffer. Reused verbatim in both Base and Bonus.
- **Job Control (`rtl/ctrl_top.v`):** Base `start`/`ready`/`done` protocol (S8): `ready = 1` only when idle, configuration latched on `start && ready`, back-to-back jobs without reset. (See Section 8 for the 4-SRAM ping-pong overlapped variant.)

---

## 5. Flip-Flop Audit (Post-PNR Netlists, Zero Bulk Storage in FFs)

Exact flip-flop counts extracted from `final/nl/conv_accel.nl.v` (**6,623 DFFs**, **51 `dlclkp_4` ICGs**) and `final_overlapped/nl/conv_accel.nl.v` (**6,783 DFFs**, **60 `dlclkp_4` ICGs**), matching `metrics.json` `design__instance__count__class:sequential_cell` identically:

| Block | Base FFs | Share | Overlapped FFs | Share | What It Stores (Spec-Legal Working Set) |
|---|---:|---:|---:|---:|---|
| `u_systolic_array` (64 × `pe`) | **4,113** | 62.1% | **4,113** | 60.6% | Per-PE `w_reg` (8b), `w_shadow` (8b), `px_out` (8b), `prod_q` (16b), `psum_out` (24b), `valid_out`/`swap_out` (2b) + boundary pipe |
| `u_pixel_serializer` | **1,184** | 17.9% | **1,183** | 17.4% | 8-row contra-flow working set (`px_cur`, `px_nxt`, `px_edge_bus`), descriptors, weight loader, `row_en_sr[55:0]` ICG shift chain |
| `u_ctrl_top` | **445** | 6.7% | **504** | 7.4% | Latched `cfg_*`, 3-mode FSMs, ring pointers (`+59` in Overlapped: 2nd `next_*` cfg bank, `in/cmp_bank_sel`, `q_pair`, registered `oldest_row_needed_q`/`r0_safe_wcol_q`) |
| `conv_accel` (top glue) | **340** | 5.1% | **359** | 5.3% | Pipeline boundary registers between array, SRAM ring, and dual rescalers |
| `u_sram_subsystem` | **204** | 3.1% | **274** | 4.0% | Posedge capture + 1-cycle elastic skid (`+70` in Overlapped: dedicated `cap_k/skid_k` and `cap_p/skid_p` banks + `rd_d1_0/1_a/b`) |
| `u_input_aligner` | **117** | 1.8% | **130** | 1.9% | 3-byte residual unpacker + 2-entry unreset input skid FIFO (`skid_d0/d1`) + 11-bit `in_words_rem` counter |
| `u_rescaler_a` | **88** | 1.3% | **88** | 1.3% | 3-stage rescaler pipeline |
| `u_rescaler_b` | **84** | 1.3% | **84** | 1.2% | 3-stage rescaler pipeline (second channel for `split_mode`) |
| `u_output_packer` | **48** | 0.7% | **48** | 0.7% | 3-byte residual packer + 1-beat skid & `done` pulse |
| **Total sequential FFs** | **6,623** | **100.0%** | **6,783** | **100.0%** | **100% working set / pipeline / control** |
| **Bulk image / kernel / psum in FFs** | **0** | **0.0%** | **0** | **0.0%** | **100% in Sky130 PDK SRAM macros (2 KB Base / 4 KB Overlapped)** |

---

## 6. Flow Configuration, Checks & Waivers

- **Base (`config/config.json` — `best_base_1shot`):** `CLOCK_PERIOD = 13.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = ["NO_SRAM_CLK1_ICG"]`, `DIE_AREA = [0, 0, 1350, 1160]`, `PL_TARGET_DENSITY_PCT = 58`, `RSZ_CORNERS = ["nom_tt_025C_1v80", "min_ff_n40C_1v95", "max_ff_n40C_1v95"]`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 5.55`, `PL/GRT_RESIZER_HOLD_SLACK_MARGIN = 0.15 / 0.24`, `PL_RESIZER_ALLOW_SETUP_VIOS = false`, `GRT_RESIZER_ALLOW_SETUP_VIOS = true`, macros at `[65, 700]` and `[805, 700]` (`"S"`). Default SDC verified (`13.5000 / 0.2500 / 2.7000`).
- **Overlapped Bonus (`config/config_overlapped.json` — `ws_overlapped_abs_4sram`):** `CLOCK_PERIOD = 12.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = []` (all 4 SRAM `clk0` & `clk1` individually gated), `DIE_AREA = [0, 0, 1700, 1500]`, `PL_TARGET_DENSITY_PCT = 48`, `RSZ_CORNERS = ["nom_tt_025C_1v80", "min_ff_n40C_1v95", "max_ff_n40C_1v95"]`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 4.95`, `PL/GRT_RESIZER_HOLD_SLACK_MARGIN = 0.15 / 0.26`, 4-corner macros (`u_img_bank0_a` `[80,1020] S`, `u_img_bank0_b` `[1140,1020] S`, `u_ker_bank` `[80,80] N`, `u_psum_bank` `[1140,80] N`). Default SDC verified (`12.5000 / 0.2500 / 2.5000`).
- **Relative paths & zero forbidden SDC keys:** Both configs use strictly relative `dir::` / `pdk_dir::` paths and zero SDC override keys.
- **Waived flow checks:** **None.** Both Base and Overlapped pass every signoff check with **0 errors**:
  - Detailed route / Magic / KLayout DRC: **0 / 0 / 0**
  - LVS / Antenna (nets+pins) / Magic overlap / XOR: **0 / 0 / 0 / 0**
  - Setup & Hold violations across **all 6 TT+FF corners** (`nom/max/min_tt_025C_1v80`, `nom/max/min_ff_n40C_1v95`): **0 / 0** (Base `hold_ws_tt = +0.3352 ns`, Overlapped `hold_ws_tt = +0.4508 ns`).
- **Non-blocking electrical warnings (`nom_tt_025C_1v80` / all-corner):**
  - Base (`final/metrics.json`): `max_cap = 11` (`44` all-corner), `max_slew = 692` (`10,240` all-corner).
  - Overlapped (`final_overlapped/metrics.json`): `max_cap = 111` (`147` all-corner), `max_slew = 929` (`10,595` all-corner).
- **Corner note:** Per TA guidance, timing closure targets the grading typical corner (`nom_tt_025C_1v80`), and both designs close all 6 TT+FF corners with zero violations; slow-corner (`ss_100C_1v60`) reports emitted by LibreLane multi-corner STA are non-blocking.

---

## 7. PPA Numbers & Verification (Base Run `best_base_1shot`, `final/metrics.json`)

| Metric | Initial WS (`main`) | Submitted Base (`best_base_1shot`) | Calculation / Source |
|---|---:|---:|---|
| `CLOCK_PERIOD` | `13.5 ns` | **`13.5 ns`** | `config/config.json` |
| Setup WS (`nom_tt_025C_1v80`) | `+4.7088 ns` | **`+4.4381 ns`** | `timing__setup__ws__corner:nom_tt_025C_1v80` (`TNS = 0`) |
| Effective clock period (`T_eff`) | `8.7912 ns` | **`9.0619 ns`** | `13.5 − 4.438062 ns` |
| Reference workload cycles (`p6`) | `16,015 cycles` | **`14,337 cycles`** | `2,263 + 12,074` (`-10.5%` vs initial WS) |
| **Time** | `0.1408 ms` | **`0.1299 ms`** | `14,337 × 9.061938 ns = 129,921 ns` |
| Stdcell area | `631,338 µm²` (`88,655`) | **`591,756 µm²` (`79,969`)** | `design__instance__area__stdcell` |
| Macro area (2 × 1 KB SRAM) | `381,425 µm²` | **`381,425 µm²`** | `design__instance__area__macros` (`2` macros) |
| **Area** (stdcell + macros) | `1.0128 mm²` | **`0.9732 mm²`** | `591,756 + 381,425 µm²` (die `1.5660 mm²`, util `63.9%`) |
| **Power** (`power__total`, `max_ff`) | `31.709 mW` | **`12.395 mW`** | Internal `8.421 mW` + Switching `3.954 mW` + Leakage `0.0201 mW` |
| **Energy** (`power × time`) | `4.464 µJ` | **`1.610 µJ`** | `12.395 mW × 0.129921 ms` (`-63.9%` vs initial WS) |
| Hold WS (`nom_tt_025C_1v80`) | `+0.3897 ns` | **`+0.3352 ns`** | `0` hold & `0` setup violations across all 6 TT+FF corners |
| Timing repair buffers (hold / setup) | `24,762` (`158` / `77`) | **`21,266` (`221` / `0`)** | `design__instance__count__class:timing_repair_buffer` |
| Clock buffers / inverters / ICGs | `1,119 / 326 / 97` | **`1,185 / 370 / 51`** | `clkbuf` / `clkinv` / `dlclkp_4` |
| Routed wirelength | `1,730,451 µm` | **`1,564,926 µm`** | `route__wirelength` |
| Signoff (`route/magic/KL/LVS/XOR/ant/ovl`) | `0/0/0/0/0/0/0` | **`0/0/0/0/0/0/0`** | Clean across all physical signoff checks |

**Comparison vs handout §12 worked example** (reference: `0.80 ms`, `0.95 mm²`, `12.0 µJ`):
- Time: `0.1299 / 0.80 = 0.16×` (**6.2× faster**)
- Area: `0.9732 / 0.95 = 1.02×` (virtually equal to reference area, well within `1.25×`)
- Energy: `1.610 / 12.0 = 0.13×` (**7.5× lower**)

**Base verification summary (0 RTL warnings, 0 interface errors):**
- **RTL compile (`/usr/bin/iverilog -g2005 -Wall`):** `0` RTL warnings (only PDK macro timescale inheritance notice).
- **RTL simulation (`-g2005 -DFUNCTIONAL`):** **`38/38` suites PASS, `0` interface errors** — `6/6` public + `20/20` hidden (`h01`–`h20`) + `12/12` extra (`e1`–`e3`, `r01`–`r02` all-255 `K=16` → all-zero residue, `t01`–`t07` tiny-`O`/heavy `N=64`/20-job marathons/mode transitions).
- **Official `-DUNIT_DELAY=#1` raw-PDK GLS (`final/nl/conv_accel.nl.v`):** **`33/33` suites PASS, `0` interface errors** — `6/6` public + `20/20` hidden + `2/2` all-255→all-zero residue + `5/5` torture (`t01, t02, t03, t04, t06`).

---

## 8. Bonus — 4-SRAM Ping-Pong Overlapped Jobs (`ws_overlapped_abs_4sram`, `final_overlapped/`)

### 8.1 Architecture (Built Directly on Top of `best_base_1shot`)

To maximize **both throughput (cycles + `T_eff`) and energy efficiency** on the bonus variant, we keep the **exact same `pe.v`, `systolic_array.v`, `input_aligner.v` (2-entry skid), `output_rescaler.v`, and `output_packer.v`**, and upgrade the bonus memory subsystem from 2 × 1 KB to **4 × 1 KB ping-pong SRAMs (`4 KB` = 50% of the 8 KB limit)**:

- **4 × `sky130_sram_1kbyte_1rw1r_32x256_8` (`rtl/sram_subsystem_overlapped.v`):**
  - `u_img_bank0_a` & `u_img_bank0_b`: Ping-pong 16-row circular image banks (`in_bank_sel` writes, `cmp_bank_sel` reads; invariant `in_bank_sel ^ cmp_bank_sel == job_queued`).
  - `u_ker_bank`: Dedicated ping-pong kernel SRAM (Bank A `0..63`, Bank B `64..127`), eliminating `ker_rd ↔ psum_rd` Port-1 contention inside `multi_blk` and removing the `120 → 112` cycle gap on 75 passes of `p6` Job 1 (**-600 cycles**).
  - `u_psum_bank`: Dedicated 256-word partial-sum / split-mode ring SRAM (`0..255`), double-buffering two `multi_blk` row-pairs (`0..127` / `128..255`) via `cmd_pair` → 8-bit `psum_rd_idx`.
  - **All-port SRAM clock gating:** `VERILOG_DEFINES: []` gates every `clk0` and `clk1` port individually with `dlclkp_4`, reducing 4-SRAM macro power (`nom_tt`) to **`0.247 mW`** (`2.7%` of total).
- **Early acceptance & zero-wait promotion (`rtl/ctrl_top_overlapped.v`):**
  - `early_ready = ((state == ST_RUN) || (state == ST_WAIT_DONE)) && !job_queued && input_done` accepts job `j+1` immediately once job `j`'s input stream completes (preloading kernel + up to 16 image rows in parallel while job `j` computes!).
  - Skips `ST_WAIT_KER` straight into `ST_RUN` when the queued job's kernel is already loaded (`ker_done == 1`).
  - Registered `oldest_row_needed_q` / `r0_safe_wcol_q` keep cross-module control short, and pure-datapath `ta_buf0/1`, `tb_buf0/1`, `dr_hi_hold` drop async resets to match `best_base_1shot`'s low-duty ICGs.

### 8.2 Base vs. 4-SRAM Ping-Pong Bonus Comparison

| Metric | Submitted Base (`best_base_1shot`) | Prev 2-SRAM Bonus (hist.) | **Submitted 4-SRAM Bonus (`ws_overlapped_abs_4sram`)** | Delta vs Base |
|---|---:|---:|---:|---:|
| `CLOCK_PERIOD` / `T_eff` (`nom_tt`) | `13.5` / `9.0619 ns` | `15.0` / `9.4082 ns` | **`12.5` / `8.4143 ns`** (`+4.0857 ns` WS) | **`-7.1%` `T_eff`** |
| Hold WS / 6-corner TT+FF vio | `+0.3352 ns` / `0` | `+0.0947 ns` / `0` (`nom_tt`) | **`+0.4508 ns` / `0`** | Clean (6/6) |
| SRAM capacity / Macro area | `2 KB` / `381,425 µm²` | `2 KB` / `381,425 µm²` | **`4 KB` / `762,850 µm²`** | `+2 KB` (50% of 8 KB) |
| **Area** (stdcell + macros) | `0.9732 mm²` (`591,756`) | `0.9618 mm²` (`580,372`) | **`1.3884 mm²` (`625,524`)** | `+42.7%` (`-23.5%` vs rival) |
| Stdcell count / util | `79,969` / `63.9%` | `76,871` / `54.5%` | **`93,378` / `55.7%`** | — |
| Sequential FFs / `dlclkp_4` ICGs | `6,623` / `51` | `6,585` / `98` | **`6,783` / `60`** | `+160 FFs / +9 ICGs` |
| Routed wirelength | `1,564,926 µm` | `1,677,909 µm` | **`1,894,912 µm`** | `+21.1%` |
| **Power** (`max_ff` / `nom_tt`) | `12.395 mW` / — | `28.833 mW` / `24.831 mW` | **`10.699 mW` / `9.039 mW`** (`Macro 0.247 mW`) | **`-13.7%`** (`max_ff`) |
| `p6` batch cycles / **Time** | `14,338` / `0.1299 ms` | `14,304` / `0.1346 ms` | **`13,732` (`1` overlap) / `0.1155 ms`** | **`-606 cyc / -11.1%`** |
| `p6` **Energy** (`max_ff`) | `1.610 µJ` | `3.880 µJ` | **`1.236 µJ`** (`nom_tt`: `1.044 µJ`) | **`-23.2%`** (`3.33×` vs rival) |
| Signoff (`route/mag/KL/LVS/XOR/ant/ovl`) | `0/0/0/0/0/0/0` | `0/0/0/0/0/0/0` | **`0/0/0/0/0/0/0`** | Clean |

### 8.3 Batch-Cycle Speedup & Verification

| Batch Suite | Jobs | Base Batch Cycles | 4-SRAM Overlapped Cycles | Overlapped Accepts | Savings |
|---|---:|---:|---:|---:|---:|
| `p4` (public multi-job) | 3 | `2,120` | **`2,002`** | `2` | **`-118 cyc (-5.6%)`** |
| `p6` (public `N=64` pair) | 2 | `14,338` | **`13,732`** | `1` | **`-606 cyc (-4.2%)`** |
| `e1_full_preload` (`stall_out 85,20`) | 8 | `18,544` | **`17,840`** | `7/7` | **`-704 cyc (-3.8%)`** |
| `e2_64_outstall` (`stall_out 60,12`) | 3 | `51,086` | **`49,666`** | `2/2` | **`-1,420 cyc (-2.8%)`** |
| `e3_zero_delay_alt` (`in 20,3`, `out 70,15`) | 16 | `33,738` | **`32,740`** | `15/15` | **`-998 cyc (-3.0%)`** |

- **RTL compile (`/usr/bin/iverilog -g2005 -Wall -f rtl/files_overlapped.f`):** `0` RTL warnings.
- **RTL simulation (`-g2005 -DFUNCTIONAL`):** **`38/38` suites PASS, `0` interface errors** (`6/6` public + `20/20` hidden + `12/12` extra including `e1`–`e3`, `r01`–`r02` all-255 `K=16` → all-zero residue, and `t01`–`t07`).
- **Official `-DUNIT_DELAY=#1` raw-PDK GLS (`final_overlapped/nl/conv_accel.nl.v`):** **`36/36` suites PASS, `0` interface errors** — `6/6` public (`p4 = 2,002` [2 ovl], `p6 = 13,732` [1 ovl]) + `20/20` hidden (`h01`–`h20`) + `10/10` extra (`e1 = 17,840` [7 ovl], `e2 = 49,666` [2 ovl], `e3 = 32,740` [15 ovl], `r01`/`r02` all-255 `K=16` → all-zero residue [9 ovl each], `t01`–`t04` [`t04 = 71,116`], `t06 = 80,154` [19 ovl]).

---

## 9. Layout Views (`docs/render/` & `final*/render/`)

- `final/render/conv_accel.png` — Submitted Base `1350 × 1160 µm` routed layout with 2 SRAM macros (`bank0` `[65,700]`, `bank1` `[805,700]`, orientation `S`).
- `final_overlapped/render/conv_accel.png` — Submitted 4-SRAM Bonus `1700 × 1500 µm` routed layout with 4 symmetric corner SRAM macros (`[80,1020] S`, `[1140,1020] S`, `[80,80] N`, `[1140,80] N`).
- `docs/render/` — Historical close-up views from our initial WS floorplan exploration.

---

## 10. Repository Layout (Handout §13 Table 2 + FAQ Rules)

```text
rtl/                          pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
                              pixel_serializer.v, output_rescaler.v, output_packer.v,
                              ctrl_top.v, conv_accel.v, files.f
                              (+ bonus: sram_subsystem_overlapped.v, pixel_serializer_overlapped.v,
                               ctrl_top_overlapped.v, conv_accel_overlapped.v, files_overlapped.f)
tb/                           tb_conv_accel.v + per-module unit testbenches
tests/public/                 Official public test vectors (untouched)
tests/hidden/                 20 hidden stress/edge test suites (h01..h20)
config/config.json            Base LibreLane 3.0.14 config (best_base_1shot, relative paths)
config/config_overlapped.json Bonus LibreLane 3.0.14 config (ws_overlapped_abs_4sram, relative paths)
config/pin_order.cfg          IO pin placement config (referenced via dir::pin_order.cfg)
config/lib/                   Fixed sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib + .vh
final/                        Submitted Base best_base_1shot final/ (FAQ-compliant:
                              no odb/mag/mag_gds/klayout_gds; gds/conv_accel.gds.gz; max 58 MB)
final_overlapped/             Submitted Bonus ws_overlapped_abs_4sram final/ (FAQ-compliant:
                              no odb/mag/mag_gds/klayout_gds; gds/conv_accel.gds.gz 8.0 MB; max 73 MB)
scripts/opt_results.csv       Full sweep history (baseline, ws_opt1..ws_opt5, best_base_1shot,
                              ws_overlapped_final, ws_overlapped_abs_4sram)
docs/design.md                This design document
```

---

## 11. Team Contributions

- **Member A (Compute Core):** `pe.v`, `systolic_array.v`, unit TBs (`K=3, 16`), snaked WS verification, balanced 8-row PE clock gating (`row_en`).
- **Member B (Memory & Input):** Day-1 PDK macro check + `.lib` patch, `sram_subsystem.v` (2-SRAM unified bank), `sram_subsystem_overlapped.v` (4-SRAM ping-pong, all-port ICGs), `input_aligner.v` (2-entry skid FIFO + 11-bit word counter), `pixel_serializer.v` / `_overlapped.v` (wave-pipelined serializer, row reuse, low-duty datapath banks, `row_en_sr`).
- **Member C (Output & Control):** `output_rescaler.v` (3-stage pipelined rescaler), `output_packer.v`, `ctrl_top.v`, `ctrl_top_overlapped.v` (4-SRAM ping-pong sequencer, 2-pair `multi_blk`, early ready, skip `ST_WAIT_KER`), `conv_accel.v` / `_overlapped.v`, `3x/2x` IO hold buffers, operand isolation.
- **Member D (PD, PPA & Verification):** Hidden/torture/residue suites (`gold.py`), RTL/GLS/PPA scripts (`-DUNIT_DELAY=#1` fix), `config/config.json` & `config/config_overlapped.json`, floorplan & timing/power sweeps, DRC/LVS/antenna/XOR closure, GLS sign-off, and design documentation.
