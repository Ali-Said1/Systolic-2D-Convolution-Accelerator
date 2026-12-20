# Design Document: 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

- **Course / Project:** CMPG307 VLSI Course Project, 2D Convolution Accelerator (RTL to GDS, sky130A)
- **Repository:** `Systolic-2D-Convolution-Accelerator`
- **Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v` (overlapped bonus variant: `rtl/conv_accel_overlapped.v`)
- **Process / Tooling:** sky130A PDK, LibreLane 3.0.14, typical grading corner (`nom_tt_025C_1v80`)
- **Submitted base run:** `ws_base_2sram` (`final/metrics.json`)
- **Submitted bonus run:** `ws_overlapped_4sram` (`final_overlapped/metrics.json`)

---

## References

| # | Source | Role in Design | Link |
|---|---|---|---|
| S1 | V. Dumoulin & F. Visin, "A guide to convolution arithmetic for deep learning," 2016 | Output dimensions, MAC counts, tiling halo, non-flipped kernel convention | https://arxiv.org/abs/1603.07285 |
| S2 | N. P. Jouppi et al., "In-Datacenter Performance Analysis of a Tensor Processing Unit," ISCA 2017 | Weight-stationary 8-bit systolic MAC array architecture | https://arxiv.org/abs/1704.04760 |
| S3 | H. Genc et al., "Gemmini: Enabling Systematic Deep-Learning Architecture Evaluation via Full-Stack Integration," DAC 2021 | Weight-stationary vs. output-stationary dataflow trade-offs and neighbour-only PE arrays | https://arxiv.org/abs/1911.09925 |
| S4 | B. Jacob et al., "Quantization and Training of Neural Networks for Efficient Integer-Arithmetic-Only Inference," CVPR 2018 | Integer-only rescaling `out = min(round(acc * M / 2^s), 255)`, round-half-up, saturation | https://arxiv.org/abs/1712.05877 |
| S5 | H. T. Kung, "Why Systolic Architectures?," *IEEE Computer*, vol. 15, no. 1, 1982 | Systolic design rules: identical cells, nearest-neighbour links, one hop/cycle | Cited in project specification §4 |
| S6 | Y.-H. Chen, J. Emer, V. Sze, "Eyeriss: A Spatial Architecture for Energy-Efficient Dataflow for Convolutional Neural Networks," ISCA 2016 | Spatial CNN dataflows and data-reuse analysis | Cited in project specification §4 |
| S7 | Arm, *AMBA AXI4-Stream Protocol Specification* (IHI 0051), §2 | `valid`/`ready` streaming handshake semantics | https://developer.arm.com/documentation/ihi0051/latest |
| S8 | AMD, *Vitis HLS User Guide* (UG1399), Block-Level Control Protocols | `start`/`ready`/`done` block-level job handshake | https://docs.amd.com/r/2022.2-English/ug1399-vitis-hls/Block-Level-Control-Protocols |
| S9 | VLSIDA/OpenRAM PR #306: "Do not emit an input max_transition below the library default" | SRAM `.lib` `max_transition` fix (`0.04 -> 0.5 ns`) resolving `RSZ-0090` | https://github.com/VLSIDA/OpenRAM/pull/306 |
| S10 | VLSIDA/sky130_sram_macros issue #4 | `max_transition` limits on sky130 SRAM `addr`/`wmask` pins | https://github.com/VLSIDA/sky130_sram_macros/issues/4 |
| S11 | LibreLane 3.0.14 documentation, *Using Macros* | Hard macro integration (`LEF`, `GDS`, `.lib`, PDN power connections) | https://github.com/librelane/librelane/blob/3.0.14/docs/source/usage/using_macros.md |

---

## 1. Compute Core: Wave-Pipelined 8×8 Weight-Stationary Array

### 1.1 Dataflow Selection

The compute core is an 8×8 (64-PE) snaked weight-stationary (WS) systolic array composed of identical processing elements (`rtl/pe.v`, `rtl/systolic_array.v`). All inter-PE links are strictly nearest-neighbour with one register hop per cycle, no broadcast buses, and no external reduction adders (S2, S3, S5).

- **Stationary weights with shadow preloading:** Each PE holds an active weight (`w_reg`) and a shadow register (`w_shadow`). Next-pass weights shift North-to-South down the 8 columns over 8 cycles (`w_shift_en = 1`) while the current pass executes.
- **Wave-pipelined weight swap:** A `swap_in` control bit travels one cycle ahead of `psum_in`, transferring `w_shadow` into `w_reg` on the first pixel of the next pass with zero pipeline flush cycles.
- **Snaked partial-sum path:** 24-bit partial sums enter `PE(0,0)`, flow East across even rows, step South at column 7, flow West across odd rows, step South at column 0, and exit `PE(7,0)`. For `K <= 4`, the array splits into two independent 4×8 chains to output two pixels per cycle.
- **Contra-flowing pixels:** Input pixels enter from the East edge on even rows (flowing West) and from the West edge on odd rows (flowing East), meeting their stationary weights on the matching partial-sum cycle.

**Comparison against earlier internal prototypes.** We initially built an output-stationary (OS) 3-SRAM prototype (`os_3sram_baseline`: 22,185 cycles on `p6`, 53.505 mW, 10.308 µJ) and then transitioned to a 2-SRAM WS baseline (`ws_v1_baseline`: 16,015 cycles on `p6`, 31.709 mW, 4.464 µJ). Refining the WS design into the submitted base (`ws_base_2sram`) yielded:

- `p6` cycle count reduced from 22,185 (OS) to 16,015 (`ws_v1_baseline`) to **14,337 cycles** (`2,263 + 12,074`, -35.4% vs. OS, -10.5% vs. `ws_v1_baseline`) via zero-flush pass handoffs, dual-chain `split_mode` (`K <= 4`), row-reuse forwarding, and word-level row-0 wrap release.
- Lower per-PE register overhead (66 FFs/PE vs. 84 FFs/PE in pipelined OS, totaling 4,113 array FFs) by removing accumulator drain multiplexers.
- Total power reduced from 53.505 mW (OS) to 31.709 mW (`ws_v1_baseline`) to **12.395 mW** (-76.8% vs. OS, -60.9% vs. `ws_v1_baseline`), lowering `p6` energy from 10.308 µJ to **1.610 µJ** through per-row PE clock gating and low-duty gated datapath registers.

### 1.2 Two-Stage Pipelined PE and Row-Level Clock Gating (`rtl/pe.v`, `rtl/systolic_array.v`)

Because `px_in` arrives one cycle before `psum_in`, each PE separates the 8×8 unsigned multiplication from the 24-bit accumulation across two stages without adding extra partial-sum pipeline registers:

- **Stage 1 (cycle `t`):** `prod_q <= px_in * w_use` (16-bit), `px_out <= px_in` (8-bit), where `w_use = swap_in ? w_shadow : w_reg`.
- **Stage 2 (cycle `t+1`):** `psum_out <= psum_in + {8'd0, prod_q}` (24-bit), `valid_out <= valid_in`, `swap_out <= swap_in`.
- **Clock gating:** Shadow weight shifting shares one 512-FF clock gate (`en && w_shift_en`). Datapath registers (`px_out`, `prod_q`, `psum_out`, `w_reg`) use 8 balanced per-row clock gates (`row_en = en & row_clk_en[r]`, ~448 FFs per row) controlled by a 56-bit shift register (`row_en_sr[55:0]`) in `pixel_serializer.v` matching the 8-cycle per-row wave offset.

**Accumulator width.** At maximum kernel size `K = 16`, the worst-case sum is `16^2 * 255 * 255 = 16,646,400 < 2^24 - 1 = 16,777,215`, so 24 bits guarantees exact accumulation with no overflow.

---

## 2. Tiling, Large Kernels, and Physical Timing Closure

### 2.1 Automatic Mode Selection (`rtl/ctrl_top.v`)

The controller selects one of three execution modes from the latched kernel size `cfg_k_q` (`K = 2..16`):

| Mode | Condition | Array Mapping | Peak Rate | Output / Psum Buffering |
|---|---|---|---|---|
| `split_mode` | `K <= 4` | Two independent 4×8 chains (`u_rescaler_a` top, `u_rescaler_b` bottom), computing 4 output rows per pass | 2 px/cycle | 12-slot × 16-word ring (192 words, packed 4×8-bit/word) |
| `mid_mode` | `5 <= K <= 8` | Single 8×8 snaked chain (all `K^2 <= 64` weights resident in one pass) | 1 px/cycle | 3-slot × 64-word ring (192 words) for zero-gap row-pair launches |
| `multi_blk` | `9 <= K <= 16` | Up to four 8×8 weight tiles (`2×2` blocks, `rb, cb in {0,1}`) across sequential passes | 1 px/cycle/pass | 24-bit partial sums stored in SRAM (`addr 64..191` in base; 2-pair double-buffered `0..255` in bonus) |

For large kernels (`K = 9..16`, S1), pass 0 initializes partial sums while passes 1–3 read stored 24-bit partial sums from SRAM into `PE(0,0)` and write back updated sums or route the final pass directly to the output rescaler.

### 2.2 Serializer, Clock-Gating Structure, and Timing Optimizations

- **Wave-pipelined pixel serializer (`rtl/pixel_serializer.v`):** Tracks per-row pass descriptors (`row0`, `has_row1`, `rb`, `cb`, `active`, `wcnt`) shifting down one row every 8 cycles. Vertical row reuse (`px_cur_o[r-1] -> px_cur_e[r]`) lowers Bank 0 Port 0 utilization from 100% to 12.5% for `K >= 5` and from 75% to 25% for `K <= 4`.
- **Unreset low-duty datapath registers:** Pure datapath storage (`px_cur` 512 FFs, `px_nxt` 288 FFs, `px_edge_bus` 64 FFs, `wl_lo_word`/`w_load_bus` 96 FFs, `sa_psum_in` 24 FFs, plus `ta_buf0/1`, `tb_buf0/1`, `dr_hi_hold` 112 FFs in `ctrl_top.v`) omits asynchronous resets so Yosys maps them cleanly onto low-duty `dlclkp_4` clock-gating cells, reducing total ICG count to 51 in the base netlist.
- **2-entry input skid FIFO (`rtl/input_aligner.v`):** Adding a 2-entry unreset input skid (`skid_d0`, `skid_d1`) with an 11-bit remaining-word counter (`in_words_rem`) decouples external `in_ready` from internal control signals (`g_ph`, `img_p0_busy`, `r0_safe_wcol`, `core_ready`), removing the dominant cross-module setup path.
- **Operand isolation and IO hold margin (`rtl/conv_accel.v`):** `u_rescaler_b.acc_in` is masked to `24'd0` outside `split_mode`. Synthesis-only delay elements (`3x sky130_fd_sc_hd__dlygate4sd3_1` on `in_data[31:0]`, `2x` on non-reset control inputs, `rst_n` unbuffered; 131 cells in base and 142 in bonus post-PNR) ensure zero hold violations across all 6 TT and FF corners. A local `split_mode_out_q` register isolates array mode switching from output control.
- **Stall-safe circular buffer release:** Word-level row-0 release (`r0_safe_wcol` / `wrap_word_ok`), sticky `done_seen` tracking in `ST_RUN`, and mutually gated Bank 1 Port 1 arbitration keep backpressured runs and narrow outputs (`O in {1..5}`) lossless.

---

## 3. Memory Hierarchy and SRAM Subsystem

### 3.1 Macro Configuration

- **Base (`rtl/sram_subsystem.v`):** 2 × `sky130_sram_1kbyte_1rw1r_32x256_8` = **2 KB** (25% of the 8 KB limit; macro area 381,425 µm²). Kernel storage (`0..63`) and partial sums / output ring (`64..255`) share Bank 1.
- **Overlapped bonus (`rtl/sram_subsystem_overlapped.v`):** 4 × `sky130_sram_1kbyte_1rw1r_32x256_8` = **4 KB** (50% of the 8 KB limit; macro area 762,850 µm²), dedicating separate banks for ping-pong images, ping-pong kernels, and double-buffered partial sums (Section 8).

| Base Macro Instance | Size | Address Allocation | Port 0 (RW) | Port 1 (R) |
|---|---|---|---|---|
| `u_sram_subsystem.u_img_bank0` | 1 KB (`256×32`) | `0..255`: 16-row circular image buffer (`{row[3:0], wcol[3:0]}`) | `img_wr` / `img_rd0` | `img_rd1` |
| `u_sram_subsystem.u_img_bank1` | 1 KB (`256×32`) | `0..63`: row-aligned kernel (`{kr[3:0], kc[3:2]}`); `64..255`: partial sums / split ring | `ker_wr` / `psum_wr` | `ker_rd` / `psum_rd` |

### 3.2 Elastic Read Pipeline and SRAM Clock Gating

- **Stall-safe read capture:** Because the OpenRAM macro updates `dout` on `negedge clk`, each read port uses a fanout-1 posedge capture register paired with a 1-cycle skid register, providing exact 2-cycle latency and lossless recovery under `global_stall` (`en = 0`).
- **SRAM clock gating:** In the base run, each macro's `clk0` is gated via `sky130_fd_sc_hd__dlclkp_4` (`u_icg_b0_clk0`, `u_icg_b1_clk0`) while `clk1` runs ungated (`VERILOG_DEFINES: ["NO_SRAM_CLK1_ICG"]`). In the 4-SRAM bonus (`VERILOG_DEFINES: []`), all four `clk0` and all four `clk1` ports are individually gated, keeping 4-macro dynamic power at 0.247 mW (`nom_tt`, 2.7% of total power).

### 3.3 SRAM `.lib` Fix and Timing Side Effect

- **Applied patch:** A local patched copy of `sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` in `config/lib/` raises `max_transition` on `addr0`, `addr1`, and `wmask0` from `0.04 ns` to the library default `0.5 ns` (S9, S10), avoiding `RSZ-0090` failures during resizing. Both LibreLane configs reference it via relative `dir::lib/...` paths.
- **Side effect:** The macro timing tables still end at `0.04 ns` input transition, so any pin transition above `0.04 ns` on `addr0`, `addr1`, or `wmask0` is linearly extrapolated by OpenSTA during static timing analysis.

---

## 4. Input Alignment, Output Rescaling, and Stream Interfaces

- **Input aligner (`rtl/input_aligner.v`):** Uses a 3-byte residual register, 2-entry unreset skid FIFO, and 11-bit remaining-word counter to unpack `ceil(K^2 / 4)` kernel words (`ST_KER`), discard unused trailing kernel bytes, and write `ceil(N^2 / 4)` image words (`ST_IMG`) into the 16-row circular buffer. The same module is instantiated unchanged in both base and bonus designs.
- **Dual 3-stage output rescalers (`rtl/output_rescaler.v`):** Compute `out = min(round(acc * M / 2^s), 255)` with round-half-up (S4): Stage 1 splits the `24×8` product into two `12×8` partial products, Stage 2 combines them into the 32-bit product, and Stage 3 performs shift-first round-half-up with saturation to 255 (plus `s == 0` bypass).
- **Output packer (`rtl/output_packer.v`):** Filters out-of-bounds columns, packs valid pixels LSB-first four per 32-bit word across rows, zero-pads only the final partial word of a job, implements AXI4-Stream `out_valid`/`out_ready` backpressure (S7) with registered `global_stall` and a 1-beat output skid, and asserts `done` for one cycle after the final word transfers.
- **Job control (`rtl/ctrl_top.v`):** Implements the `start`/`ready`/`done` handshake (S8), latching job parameters on `start && ready` and running back-to-back jobs without requiring a reset.

---

## 5. Flip-Flop Audit (Post-PNR Netlists)

Exact sequential-cell breakdowns extracted from `final/nl/conv_accel.nl.v` (6,623 DFFs, 51 `dlclkp_4` ICGs) and `final_overlapped/nl/conv_accel.nl.v` (6,783 DFFs, 60 `dlclkp_4` ICGs), matching `design__instance__count__class:sequential_cell` in `metrics.json`:

| Module | Base FFs | Share | Bonus FFs | Share | Role |
|---|---:|---:|---:|---:|---|
| `u_systolic_array` (64 PEs) | 4,113 | 62.1% | 4,113 | 60.6% | Per-PE `w_reg` (8b), `w_shadow` (8b), `px_out` (8b), `prod_q` (16b), `psum_out` (24b), `valid_out`/`swap_out` (2b), boundary pipes |
| `u_pixel_serializer` | 1,184 | 17.9% | 1,183 | 17.4% | 8-row contra-flow working set (`px_cur`, `px_nxt`, `px_edge_bus`), descriptors, weight loader, `row_en_sr[55:0]` |
| `u_ctrl_top` | 445 | 6.7% | 504 | 7.4% | Latched job config, 3-mode FSMs, ring pointers (+59 in bonus: queued config bank, bank selects, registered release pointers) |
| `conv_accel` (top glue) | 340 | 5.1% | 359 | 5.3% | Pipeline registers between array, SRAM interface, and rescalers |
| `u_sram_subsystem` | 204 | 3.1% | 274 | 4.0% | Posedge capture and 1-cycle elastic skid (+70 in bonus for separate kernel/psum capture banks) |
| `u_input_aligner` | 117 | 1.8% | 130 | 1.9% | 3-byte residual unpacker, 2-entry skid FIFO, 11-bit word counter |
| `u_rescaler_a` | 88 | 1.3% | 88 | 1.3% | 3-stage output rescaler pipeline |
| `u_rescaler_b` | 84 | 1.3% | 84 | 1.2% | Second 3-stage output rescaler (`split_mode`) |
| `u_output_packer` | 48 | 0.7% | 48 | 0.7% | 3-byte residual packer, 1-beat output skid, `done` logic |
| **Total sequential FFs** | **6,623** | **100.0%** | **6,783** | **100.0%** | Working set, pipeline, and control registers only |
| **Bulk image/kernel/psum in FFs** | **0** | **0.0%** | **0** | **0.0%** | Stored in sky130 SRAM macros (2 KB base / 4 KB bonus) |

---

## 6. Flow Configuration, Signoff Checks, and Waivers

- **Base (`config/config.json`, run `ws_base_2sram`):** `CLOCK_PERIOD = 13.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = ["NO_SRAM_CLK1_ICG"]`, `DIE_AREA = [0, 0, 1350, 1160]`, `PL_TARGET_DENSITY_PCT = 58`, `RSZ_CORNERS = ["nom_tt_025C_1v80", "min_ff_n40C_1v95", "max_ff_n40C_1v95"]`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 5.55`, `PL/GRT_RESIZER_HOLD_SLACK_MARGIN = 0.15 / 0.24`, macros at `[65, 700]` and `[805, 700]` (`S`). Default generated SDC (`13.5000 / 0.2500 / 2.7000`).
- **Bonus (`config/config_overlapped.json`, run `ws_overlapped_4sram`):** `CLOCK_PERIOD = 12.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = []`, `DIE_AREA = [0, 0, 1700, 1500]`, `PL_TARGET_DENSITY_PCT = 48`, `RSZ_CORNERS = ["nom_tt_025C_1v80", "min_ff_n40C_1v95", "max_ff_n40C_1v95"]`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 4.95`, `PL/GRT_RESIZER_HOLD_SLACK_MARGIN = 0.15 / 0.26`, 4-corner macros (`u_img_bank0_a` `[80,1020] S`, `u_img_bank0_b` `[1140,1020] S`, `u_ker_bank` `[80,80] N`, `u_psum_bank` `[1140,80] N`). Default generated SDC (`12.5000 / 0.2500 / 2.5000`).
- **Portability:** Both configs use relative `dir::` and `pdk_dir::` paths only, with no custom SDC overrides.
- **Waivers:** None. Both designs pass all physical signoff checks with zero errors:
  - Detailed route DRC / Magic DRC / KLayout DRC: `0 / 0 / 0`
  - LVS / Antenna (nets and pins) / Magic overlap / XOR: `0 / 0 / 0 / 0`
  - Setup and hold violations across all 6 TT+FF corners (`nom/max/min_tt_025C_1v80`, `nom/max/min_ff_n40C_1v95`): `0 / 0` (base `hold_ws_tt = +0.3352 ns`, bonus `hold_ws_tt = +0.4508 ns`).
- **Non-blocking electrical warnings:**
  - Base (`final/metrics.json`): `nom_tt` `max_cap = 11` (44 across all corners), `max_slew = 692` (10,240 across all corners).
  - Bonus (`final_overlapped/metrics.json`): `nom_tt` `max_cap = 111` (147 across all corners), `max_slew = 929` (10,595 across all corners).
- **Corner note:** Timing closure targets the grading typical corner (`nom_tt_025C_1v80`) and is also clean across all 6 TT and FF corners; slow-corner (`ss_100C_1v60`) reports generated by multi-corner STA are non-blocking.

---

## 7. Base PPA Results and Verification (`ws_base_2sram`, `final/metrics.json`)

| Metric | Initial WS (`ws_v1_baseline`) | Submitted Base (`ws_base_2sram`) | Source / Formula |
|---|---:|---:|---|
| `CLOCK_PERIOD` | 13.5 ns | **13.5 ns** | `config/config.json` |
| Setup WS (`nom_tt_025C_1v80`) | +4.7088 ns | **+4.4381 ns** | `timing__setup__ws__corner:nom_tt_025C_1v80` (`TNS = 0`) |
| Effective period (`T_eff`) | 8.7912 ns | **9.0619 ns** | `13.5 - 4.438062 ns` |
| `p6` cycle count | 16,015 | **14,337** | `2,263 + 12,074` (-10.5% vs. `ws_v1_baseline`) |
| **Time (`p6`)** | 0.1408 ms | **0.1299 ms** | `14,337 * 9.061938 ns = 129,921 ns` |
| Stdcell area | 631,338 µm² (88,655 cells) | **591,756 µm² (79,969 cells)** | `design__instance__area__stdcell` |
| Macro area (2 × 1 KB SRAM) | 381,425 µm² | **381,425 µm²** | `design__instance__area__macros` |
| **Total Area** (stdcell + macros) | 1.0128 mm² | **0.9732 mm²** | `591,756 + 381,425 µm²` (die 1.5660 mm², util 63.9%) |
| **Power** (`power__total`, `max_ff`) | 31.709 mW | **12.395 mW** | Internal 8.421 + Switching 3.954 + Leakage 0.0201 mW |
| **Energy** (`power * time`) | 4.464 µJ | **1.610 µJ** | `12.395 mW * 0.129921 ms` (-63.9% vs. `ws_v1_baseline`) |
| Hold WS (`nom_tt_025C_1v80`) | +0.3897 ns | **+0.3352 ns** | 0 hold and 0 setup violations across all 6 TT+FF corners |
| Timing repair buffers | 24,762 | **21,266** | `design__instance__count__class:timing_repair_buffer` |
| Clock buffers / inverters / ICGs | 1,119 / 326 / 97 | **1,185 / 370 / 51** | `clkbuf` / `clkinv` / `dlclkp_4` |
| Routed wirelength | 1,730,451 µm | **1,564,926 µm** | `route__wirelength` |
| Signoff (`route/magic/KL/LVS/XOR/ant/ovl`) | 0/0/0/0/0/0/0 | **0/0/0/0/0/0/0** | All physical checks clean |

**Comparison against the specification §12 reference (`0.80 ms`, `0.95 mm²`, `12.0 µJ`):**
- Time: `0.1299 / 0.80 = 0.16x` (6.2× faster)
- Area: `0.9732 / 0.95 = 1.02x`
- Energy: `1.610 / 12.0 = 0.13x` (7.5× lower)

**Verification summary:**
- **Lint / Compile (`iverilog -g2005 -Wall`):** 0 RTL warnings.
- **RTL simulation (`-g2005 -DFUNCTIONAL`):** 38/38 suites PASS, 0 interface errors (6 public + 20 hidden `h01`–`h20` + 12 additional edge/stall/back-to-back stress suites including max-value `K=16` followed by zero-kernel/zero-image jobs).
- **Post-PNR gate-level simulation (`final/nl/conv_accel.nl.v`, `-DUNIT_DELAY=#1`):** 33/33 suites PASS, 0 interface errors (6 public + 20 hidden + 7 additional stress suites).

---

## 8. Bonus: 4-SRAM Ping-Pong Overlapped Execution (`ws_overlapped_4sram`, `final_overlapped/`)

### 8.1 Architecture

The bonus variant reuses the base `pe.v`, `systolic_array.v`, `input_aligner.v`, `output_rescaler.v`, and `output_packer.v` modules unchanged, and expands on-chip SRAM from 2 KB to **4 × 1 KB = 4 KB** (50% of the 8 KB limit) to support overlapped job ingestion and eliminate internal SRAM port contention:

- **Dedicated 4-SRAM organization (`rtl/sram_subsystem_overlapped.v`):**
  - `u_img_bank0_a` and `u_img_bank0_b`: Ping-pong 16-row circular image banks (`in_bank_sel` writes, `cmp_bank_sel` reads, maintaining `in_bank_sel ^ cmp_bank_sel == job_queued`).
  - `u_ker_bank`: Dedicated ping-pong kernel bank (Bank A `0..63`, Bank B `64..127`), separating kernel reads from partial-sum reads during `multi_blk` passes and saving 600 cycles on `p6` Job 1 alone.
  - `u_psum_bank`: Dedicated 256-word partial-sum / split-mode ring bank (`0..255`), double-buffering two `multi_blk` row-pairs via `cmd_pair` and an 8-bit read index.
  - **Per-port SRAM clock gating:** `VERILOG_DEFINES: []` enables `dlclkp_4` clock gating on all four `clk0` and all four `clk1` ports, keeping 4-SRAM macro power at 0.247 mW (`nom_tt`).
- **Overlapped job controller (`rtl/ctrl_top_overlapped.v`):**
  - Asserts `early_ready` during `ST_RUN` / `ST_WAIT_DONE` as soon as the current job's input stream finishes (`!job_queued && input_done`), allowing the next job's kernel and up to 16 image rows to preload in parallel while the active job computes and drains.
  - Transitions directly into `ST_RUN` when the queued job's kernel is already resident (`ker_done == 1`), skipping `ST_WAIT_KER`.
  - Uses registered `oldest_row_needed_q` / `r0_safe_wcol_q` pointers and unreset `ta_buf0/1`, `tb_buf0/1`, `dr_hi_hold` registers to preserve timing and low dynamic power.

### 8.2 Base vs. Bonus PPA Comparison

| Metric | Submitted Base (`ws_base_2sram`) | Earlier 2-SRAM Bonus (`ws_overlapped_2sram`) | **Submitted 4-SRAM Bonus (`ws_overlapped_4sram`)** | Change vs. Base |
|---|---:|---:|---:|---:|
| `CLOCK_PERIOD` / `T_eff` (`nom_tt`) | 13.5 / 9.0619 ns | 15.0 / 9.4082 ns | **12.5 / 8.4143 ns** (+4.0857 ns WS) | -7.1% `T_eff` |
| Hold WS / 6-corner TT+FF violations | +0.3352 ns / 0 | +0.0947 ns / 0 (`nom_tt`) | **+0.4508 ns / 0** | 0 violations (6/6) |
| SRAM capacity / Macro area | 2 KB / 381,425 µm² | 2 KB / 381,425 µm² | **4 KB / 762,850 µm²** | +2 KB (50% of limit) |
| **Total Area** (stdcell + macros) | 0.9732 mm² (591,756) | 0.9618 mm² (580,372) | **1.3884 mm² (625,524)** | +42.7% |
| Stdcell count / utilization | 79,969 / 63.9% | 76,871 / 54.5% | **93,378 / 55.7%** | — |
| Sequential FFs / `dlclkp_4` ICGs | 6,623 / 51 | 6,585 / 98 | **6,783 / 60** | +160 FFs / +9 ICGs |
| Routed wirelength | 1,564,926 µm | 1,677,909 µm | **1,894,912 µm** | +21.1% |
| **Power** (`max_ff` / `nom_tt`) | 12.395 mW / — | 28.833 mW / 24.831 mW | **10.699 mW / 9.039 mW** (Macro 0.247 mW) | -13.7% (`max_ff`) |
| `p6` batch cycles / **Time** | 14,338 / 0.1299 ms | 14,304 / 0.1346 ms | **13,732 (1 overlap) / 0.1155 ms** | -606 cyc / -11.1% |
| `p6` **Energy** (`max_ff`) | 1.610 µJ | 3.880 µJ | **1.236 µJ** (`nom_tt`: 1.044 µJ) | -23.2% |
| Signoff (`route/mag/KL/LVS/XOR/ant/ovl`) | 0/0/0/0/0/0/0 | 0/0/0/0/0/0/0 | **0/0/0/0/0/0/0** | Clean |

### 8.3 Batch-Cycle Speedup and Verification

| Batch Test | Jobs | Base Batch Cycles | 4-SRAM Overlapped Cycles | Overlapped Accepts | Reduction |
|---|---:|---:|---:|---:|---:|
| `p4` (public multi-job) | 3 | 2,120 | **2,002** | 2 | -118 cyc (-5.6%) |
| `p6` (public `N=64` pair) | 2 | 14,338 | **13,732** | 1 | -606 cyc (-4.2%) |
| `e1_full_preload` (`stall_out 85,20`) | 8 | 18,544 | **17,840** | 7/7 | -704 cyc (-3.8%) |
| `e2_64_outstall` (`stall_out 60,12`) | 3 | 51,086 | **49,666** | 2/2 | -1,420 cyc (-2.8%) |
| `e3_zero_delay_alt` (`in 20,3`, `out 70,15`) | 16 | 33,738 | **32,740** | 15/15 | -998 cyc (-3.0%) |

- **Lint / Compile (`iverilog -g2005 -Wall -f rtl/files_overlapped.f`):** 0 RTL warnings.
- **RTL simulation (`-g2005 -DFUNCTIONAL`):** 38/38 suites PASS, 0 interface errors.
- **Post-PNR gate-level simulation (`final_overlapped/nl/conv_accel.nl.v`, `-DUNIT_DELAY=#1`):** 36/36 suites PASS, 0 interface errors — 6/6 public (`p4 = 2,002` [2 overlaps], `p6 = 13,732` [1 overlap]), 20/20 hidden (`h01`–`h20`), and 10/10 additional stress tests (`e1 = 17,840` [7 overlaps], `e2 = 49,666` [2 overlaps], `e3 = 32,740` [15 overlaps], `r01`/`r02` max-value `K=16` followed by zero-kernel/zero-image jobs [9 overlaps each], `t01`–`t04` [`t04 = 71,116`], `t06 = 80,154` [19 overlaps]).

---

## 9. Layout Views

- `final/render/conv_accel.png` — Submitted base `1350 × 1160 µm` routed layout with 2 SRAM macros (`u_img_bank0` at `[65, 700]`, `u_img_bank1` at `[805, 700]`, orientation `S`).
- `final_overlapped/render/conv_accel.png` — Submitted 4-SRAM bonus `1700 × 1500 µm` routed layout with 4 corner SRAM macros (`[80, 1020] S`, `[1140, 1020] S`, `[80, 80] N`, `[1140, 80] N`).
- `docs/render/` — Detailed views from floorplan and SRAM channel placement analysis.

---

## 10. Repository Structure

```text
rtl/                          pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
                              pixel_serializer.v, output_rescaler.v, output_packer.v,
                              ctrl_top.v, conv_accel.v, files.f
                              (bonus: sram_subsystem_overlapped.v, pixel_serializer_overlapped.v,
                               ctrl_top_overlapped.v, conv_accel_overlapped.v, files_overlapped.f)
tb/                           tb_conv_accel.v and per-module unit testbenches
tests/public/                 Official public test vectors (unchanged)
tests/hidden/                 20 hidden corner-case and stall test suites (h01..h20)
config/config.json            Base LibreLane 3.0.14 config (ws_base_2sram, relative paths)
config/config_overlapped.json Bonus LibreLane 3.0.14 config (ws_overlapped_4sram, relative paths)
config/pin_order.cfg          IO pin placement order
config/lib/                   Patched sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib + .vh
final/                        Submitted base physical deliverables (gds/conv_accel.gds.gz; max 58 MB)
final_overlapped/             Submitted bonus physical deliverables (gds/conv_accel.gds.gz; max 73 MB)
scripts/opt_results.csv       Recorded LibreLane sweep metrics across design iterations
docs/design.md                This design document
```

---

## 11. Team Contributions

- **Ali Said:** Processing element (`pe.v`, 2-stage pipelined MAC and row-level clock gating), `input_aligner.v` (3-byte residual unpacker and 2-entry skid FIFO), `pixel_serializer.v` / `pixel_serializer_overlapped.v`, 4-SRAM ping-pong overlapped bonus (`*_overlapped.v`), and RTL/GLS signoff verification.
- **Ahmed El Naggar:** SRAM macro characterization and OpenRAM `.lib` `max_transition` fix (`config/lib/`), `sram_subsystem.v` (2-SRAM unified memory hierarchy and elastic read pipeline), top-level structural integration (`conv_accel.v`), physical floorplanning, base LibreLane timing/power closure (`ws_base_2sram`), and OpenROAD layout renders.
- **Hussein Mohamed:** `systolic_array.v` (8×8 nearest-neighbour array and unit testbench), `output_rescaler.v` (3-stage pipelined integer rescaler with round-half-up and saturation), `ctrl_top.v` (job manager, 3-mode tiling and large-kernel controller), and RTL integration reviews.
- **Seif Atef:** `output_packer.v` (stream packer, `out_valid`/`out_ready` skid backpressure, `done` handshake, and unit testbench), hidden and stress test suite development (`tests/hidden/` via `model/gold.py`), gate-level simulation checking, and design report documentation.
