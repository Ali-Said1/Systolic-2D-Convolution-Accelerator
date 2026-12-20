# Design Document: 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

- **Course / Project:** CMPG307 VLSI Course Project — 2D Convolution Accelerator (RTL to GDS, sky130A)
- **Repository:** `Systolic-2D-Convolution-Accelerator`
- **Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v` (overlapped bonus variant: `rtl/conv_accel_overlapped.v`)
- **Process / Tooling:** sky130A PDK, LibreLane 3.0.14, typical grading corner (`nom_tt_025C_1v80`)
- **Submitted base run:** `ws_base_2sram` (`final/metrics.json`)
- **Submitted bonus run:** `ws_overlapped_4sram` (`final_overlapped/metrics.json`)

---

## 1. Architecture: Dataflow, Mapping, Tiling, Large Kernels, and Controller

### 1.1 Dataflow Selection (8×8 Snaked Weight-Stationary Array)

The compute core is an 8×8 (64-PE) snaked weight-stationary (WS) systolic array of identical processing elements (`rtl/pe.v`, `rtl/systolic_array.v`). All inter-PE connections are strictly nearest-neighbour with one register hop per cycle, zero broadcast buses, and zero external reduction adders (S2, S3, S5).

- **Stationary weights with shadow preloading:** Each PE holds an active weight (`w_reg`) and a shadow weight (`w_shadow`). Next-pass weights shift North-to-South down all 8 columns over 8 cycles (`w_shift_en = 1`) while the current pass computes.
- **Wave-pipelined weight swap:** `swap_in` travels one cycle ahead of `psum_in`, loading `w_reg <= w_shadow` on the exact first pixel of the next pass with 0 flush cycles.
- **Snaked partial sums:** 24-bit partial sums enter `PE(0,0)`, travel East along even rows, step South at column 7, travel West along odd rows, step South at column 0, and exit `PE(7,0)`. For `K <= 4`, the array splits into two independent 4×8 chains delivering 2 pixels/cycle.
- **Contra-flowing pixels:** Pixels enter from the East on even rows (flowing West) and from the West on odd rows (flowing East) so each pixel meets its stationary weight on the matching partial-sum cycle.

**Numbers behind WS over OS.** An earlier output-stationary (OS) 3-SRAM prototype required 22,185 cycles on `p6` (`N=64, K=3` + `N=64, K=16`), 84 FFs/PE (due to accumulator drain multiplexers), 53.505 mW total power, and 10.308 µJ energy. Switching to the snaked WS dataflow (`ws_base_2sram`) achieved:

- **-35.4% cycles on `p6`:** 22,185 → **14,337 cycles** (`2,263 + 12,074`) via 0-flush wave-pipelined swaps, dual-chain `split_mode` (`K <= 4`), row-reuse pixel forwarding, and word-level row-0 wrap release.
- **-21.4% FFs per PE:** 84 → **66 FFs/PE** (4,113 total array FFs across 64 PEs).
- **-76.8% power and -84.4% energy:** 53.505 mW / 10.308 µJ → **12.395 mW / 1.610 µJ** via per-row PE clock gating and low-duty gated datapath banks.

### 1.2 Pipelined Processing Element and Clock Gating (`rtl/pe.v`, `rtl/systolic_array.v`)

Because `px_in` arrives one cycle ahead of `psum_in`, each PE decouples the 8×8 unsigned multiply from the 24-bit add across two stages with zero extra partial-sum pipeline registers:

- **Stage 1 (cycle `t`):** `prod_q <= px_in * w_use` (16-bit), `px_out <= px_in` (8-bit), with `w_use = swap_in ? w_shadow : w_reg`.
- **Stage 2 (cycle `t+1`):** `psum_out <= psum_in + {8'd0, prod_q}` (24-bit), `valid_out <= valid_in`, `swap_out <= swap_in`.
- **Accumulator width:** Worst-case `K = 16` accumulation is `16^2 * 255 * 255 = 16,646,400 < 2^24 - 1 = 16,777,215`, so 24 bits is exact with zero overflow.
- **Row-level PE clock gating:** `w_shadow` shifts on one shared 512-FF `dlclkp_4` clock gate (`en && w_shift_en`), while datapath registers (`px_out`, `prod_q`, `psum_out`, `w_reg`) use 8 balanced per-row `dlclkp_4` gates (`row_en = en & row_clk_en[r]`, ~448 FFs/row) driven by a 56-bit shift chain (`row_en_sr[55:0]`) matching the 8-cycle per-row wave offset.

### 1.3 Mapping, Tiling, and Large Kernels (`rtl/ctrl_top.v`, `rtl/pixel_serializer.v`)

The controller selects the array mapping automatically from latched `cfg_k_q` (`K = 2..16`):

| Mode | Condition | Array Mapping | Peak Throughput | Ring / Partial-Sum Buffer |
|---|---|---|---|---|
| `split_mode` | `K <= 4` | Two independent 4×8 chains (`u_rescaler_a` top, `u_rescaler_b` bottom), 4 output rows per pass | 2 px/cycle | 12-slot × 16-word ring (192 words, 4×8-bit/word) |
| `mid_mode` | `5 <= K <= 8` | Single 8×8 snaked chain (all `K^2 <= 64` weights resident in one pass) | 1 px/cycle | 3-slot × 64-word ring (192 words) for 0-gap row-pair launches |
| `multi_blk` | `9 <= K <= 16` | Up to four 8×8 weight tiles (`2×2` blocks, `rb, cb in {0,1}`) across sequential passes | 1 px/cycle/pass | 24-bit partial sums in SRAM (`addr 64..191` base; 2-pair double-buffered `0..255` bonus) |

- **Image tiling and halo reuse (S1):** Input images (`N = 16..64`) stream into a 16-row circular SRAM buffer (`256 × 32` bits = 16 rows × 16 words/row = 64 pixels/row). Because `K <= 16`, a 16-row rolling window holds all active kernel rows with zero image re-fetches. Inside `pixel_serializer.v`, vertical row forwarding (`px_cur_o[r-1] -> px_cur_e[r]`) cuts Bank 0 Port 0 read occupancy from 100% to 12.5% (`K >= 5`) and from 75% to 25% (`K <= 4`).
- **Large kernels (`K = 9..16`):** Partitioned into up to four 8×8 weight tiles (`rb, cb in {0,1}`). Pass 0 initializes partial sums; passes 1–3 read stored 24-bit partial sums from SRAM into `PE(0,0)` and write back updated sums or route the final pass directly to the rescaler.

### 1.4 Controller, Stream Interfaces, and Physical Hardening

- **Input aligner (`rtl/input_aligner.v`):** Unpacks `ceil(K^2 / 4)` kernel words (`ST_KER`), drops unused trailing bytes, and writes `ceil(N^2 / 4)` image words (`ST_IMG`) into the circular image buffer via a 3-byte residual register, a 2-entry unreset input skid FIFO (`skid_d0`, `skid_d1`), and an 11-bit remaining-word counter (`in_words_rem`). The 2-entry skid decouples external `in_ready` from internal SRAM/control signals (`g_ph`, `img_p0_busy`, `r0_safe_wcol`, `core_ready`), closing setup timing at `T_eff = 9.06 ns` (base) and `8.41 ns` (bonus).
- **Controller (`rtl/ctrl_top.v`):** Implements the `start`/`ready`/`done` block handshake (S8), latching job parameters on `start && ready` and running back-to-back jobs without reset. Word-level row-0 release (`r0_safe_wcol` / `wrap_word_ok`), sticky `done_seen` tracking, and mutually gated Bank 1 Port 1 arbitration keep backpressured runs and narrow outputs (`O in {1..5}`) lossless.
- **Dual 3-stage output rescalers (`rtl/output_rescaler.v`):** Compute `out = min(round(acc * M / 2^s), 255)` with round-half-up (S4): Stage 1 splits `24×8` into two `12×8` partial products, Stage 2 sums them into the 32-bit product, and Stage 3 performs shift-first round-half-up + saturation to 255 (`s == 0` bypass). `u_rescaler_b.acc_in` is operand-isolated to `24'd0` outside `split_mode`.
- **Output packer (`rtl/output_packer.v`):** Drops out-of-bounds columns, packs valid pixels LSB-first four per 32-bit word continuously across rows, zero-pads only the final partial word, handles AXI4-Stream `out_valid`/`out_ready` backpressure (S7) with registered `global_stall` and a 1-beat skid, and pulses `done` for 1 cycle after the last word transfers.
- **Unreset low-duty datapath FFs & IO hold buffers:** Pure datapath registers (`px_cur` 512 FFs, `px_nxt` 288 FFs, `px_edge_bus` 64 FFs, `wl_lo_word`/`w_load_bus` 96 FFs, `sa_psum_in` 24 FFs, `ta_buf0/1`, `tb_buf0/1`, `dr_hi_hold` 112 FFs) omit async resets so Yosys infers low-duty `dlclkp_4` ICGs (51 ICGs base, 60 bonus). Synthesis-only delay elements (`3x dlygate4sd3_1` on `in_data[31:0]`, `2x` on non-reset control inputs, `rst_n` unbuffered; 131 cells base, 142 bonus) close hold timing across all 6 TT+FF corners.

---

## 2. Memory Hierarchy, Macros Used, and `.lib` Side Effect

### 2.1 Macros Used and Total Capacity

- **Submitted base (`ws_base_2sram`, `rtl/sram_subsystem.v`):** **2 × `sky130_sram_1kbyte_1rw1r_32x256_8`** = **2 KB** total SRAM capacity (25% of the 8 KB limit; macro area 381,425 µm²). Unifying kernel storage (`0..63`) and partial sums / split ring (`64..255`) inside Bank 1 saves 1 KB (190,712 µm²) over a 3-SRAM layout.
- **Submitted bonus (`ws_overlapped_4sram`, `rtl/sram_subsystem_overlapped.v`):** **4 × `sky130_sram_1kbyte_1rw1r_32x256_8`** = **4 KB** total SRAM capacity (50% of the 8 KB limit; macro area 762,850 µm²), enabling ping-pong image buffering, dedicated ping-pong kernel storage, and double-buffered partial sums (Section 6).

| Base Macro Instance | Capacity | Address Map | Port 0 (RW) | Port 1 (R) |
|---|---|---|---|---|
| `u_sram_subsystem.u_img_bank0` | 1 KB (`256×32`) | `0..255`: 16-row circular image buffer (`{row[3:0], wcol[3:0]}`) | `img_wr` / `img_rd0` | `img_rd1` |
| `u_sram_subsystem.u_img_bank1` | 1 KB (`256×32`) | `0..63`: row-aligned kernel (`{kr[3:0], kc[3:2]}`); `64..255`: partial sums / split ring | `ker_wr` / `psum_wr` | `ker_rd` / `psum_rd` |

- **Elastic read pipeline:** Because the OpenRAM macro updates `dout` on `negedge clk`, each read port uses a fanout-1 posedge capture register plus a 1-cycle skid register for exact 2-cycle read latency and lossless `global_stall` recovery.
- **SRAM clock gating:** Base gates `clk0` on both macros (`VERILOG_DEFINES: ["NO_SRAM_CLK1_ICG"]`). Bonus gates all four `clk0` and all four `clk1` ports individually (`VERILOG_DEFINES: []`), holding 4-macro dynamic power to 0.247 mW (`nom_tt`, 2.7% of total power).

### 2.2 SRAM `.lib` Fix and Extrapolated-Slew Side Effect

- **Fix applied:** A patched copy of `sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` in `config/lib/` raises `max_transition` on `addr0`, `addr1`, and `wmask0` from `0.04 ns` to the library default `0.5 ns` (S9, S10), preventing `RSZ-0090` aborts. Both configs reference it via relative `dir::lib/...` paths.
- **Extrapolated-slew side effect:** The `.lib` timing lookup tables still terminate at `0.04 ns` input transition. Consequently, any input transition slower than `0.04 ns` on `addr0`, `addr1`, or `wmask0` is linearly extrapolated by OpenSTA during static timing analysis.

---

## 3. Flip-Flop Count per Block (Synthesis Report Audit)

Yosys flattens `conv_accel` during synthesis and OpenROAD preserves all flip-flops 1-to-1 through placement and routing, so the synthesis report (`06-yosys-synthesis/reports/stat.rpt`) and post-PNR netlist sequential counts are identical:

- **Base (`ws_base_2sram`):** **6,623 flip-flops** (`5,851 dfxtp` + `736 dfrtp` + `36 dfstp`, plus `51 dlclkp_4` ICGs), matching `design__instance__count__class:sequential_cell = 6623` in `final/metrics.json`.
- **Bonus (`ws_overlapped_4sram`):** **6,783 flip-flops** (`5,915 dfxtp` + `814 dfrtp` + `54 dfstp`, plus `60 dlclkp_4` ICGs), matching both `06-yosys-synthesis/reports/stat.rpt` (`814 + 54 + 5,915 = 6,783`) and `design__instance__count__class:sequential_cell = 6783` in `final_overlapped/metrics.json`.

Per-block breakdown by hierarchical instance prefix:

| Block | Base FFs | Share | Bonus FFs | Share | What the Block Stores |
|---|---:|---:|---:|---:|---|
| `u_systolic_array` (64 PEs) | 4,113 | 62.1% | 4,113 | 60.6% | Per-PE `w_reg` (8b), `w_shadow` (8b), `px_out` (8b), `prod_q` (16b), `psum_out` (24b), `valid_out`/`swap_out` (2b), boundary pipeline FFs |
| `u_pixel_serializer` | 1,184 | 17.9% | 1,183 | 17.4% | 8-row contra-flow working set (`px_cur`, `px_nxt`, `px_edge_bus`), row pass descriptors, weight-load shifter, `row_en_sr[55:0]` |
| `u_ctrl_top` | 445 | 6.7% | 504 | 7.4% | Latched job config, 3-mode FSMs, ring/wrap pointers (+59 in bonus for queued config bank, bank selects, registered release pointers) |
| `conv_accel` (top glue) | 340 | 5.1% | 359 | 5.3% | Pipeline boundary registers between array, SRAM subsystem, and rescalers |
| `u_sram_subsystem` | 204 | 3.1% | 274 | 4.0% | Posedge read capture and 1-cycle elastic skid (+70 in bonus for dedicated kernel and psum capture banks) |
| `u_input_aligner` | 117 | 1.8% | 130 | 1.9% | 3-byte residual unpacker, 2-entry input skid FIFO (`skid_d0/d1`), 11-bit remaining-word counter |
| `u_rescaler_a` | 88 | 1.3% | 88 | 1.3% | 3-stage output rescaler pipeline |
| `u_rescaler_b` | 84 | 1.3% | 84 | 1.2% | Second 3-stage output rescaler (`split_mode`) |
| `u_output_packer` | 48 | 0.7% | 48 | 0.7% | 3-byte residual packer, 1-beat output skid buffer, `done` state |
| **Total sequential FFs** | **6,623** | **100.0%** | **6,783** | **100.0%** | **100% compute/pipeline/control working set** |
| **Bulk image / kernel / psum in FFs** | **0** | **0.0%** | **0** | **0.0%** | **100% in sky130 SRAM macros (2 KB base / 4 KB bonus)** |

---

## 4. Flow Configuration, Waived Checks, and Signoff Evidence

- **Base (`config/config.json`, `ws_base_2sram`):** `CLOCK_PERIOD = 13.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = ["NO_SRAM_CLK1_ICG"]`, `DIE_AREA = [0, 0, 1350, 1160]`, `PL_TARGET_DENSITY_PCT = 58`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 5.55`, `PL/GRT_RESIZER_HOLD_SLACK_MARGIN = 0.15 / 0.24`, macros at `[65, 700]` and `[805, 700]` (`S`). Default generated SDC (`13.5000 / 0.2500 / 2.7000`), relative paths only.
- **Bonus (`config/config_overlapped.json`, `ws_overlapped_4sram`):** `CLOCK_PERIOD = 12.5 ns`, `SYNTH_STRATEGY = "AREA 2"`, `SYNTH_CLOCKGATE_MIN_WIDTH = 24`, `VERILOG_DEFINES = []`, `DIE_AREA = [0, 0, 1700, 1500]`, `PL_TARGET_DENSITY_PCT = 48`, `PL/GRT_RESIZER_SETUP_SLACK_MARGIN = 4.95`, `PL/GRT_RESIZER_HOLD_SLACK_MARGIN = 0.15 / 0.26`, 4-corner macros (`[80,1020] S`, `[1140,1020] S`, `[80,80] N`, `[1140,80] N`). Default generated SDC (`12.5000 / 0.2500 / 2.5000`), relative paths only.

**Waived flow checks (with reason and evidence):**

No `ERROR_ON_*` flow checker is disabled or waived in either `config/config.json` or `config/config_overlapped.json`. Every blocking physical and logical signoff check passes with zero errors (`synthesis__check_error = 0`, Detailed Route DRC = `0`, Magic DRC = `0`, KLayout DRC = `0`, LVS = `0`, KLayout XOR = `0`, Antenna nets/pins = `0`, Magic overlap = `0`). The following non-default flow settings and non-blocking multi-corner reports are documented explicitly:

| Setting / Non-Blocking Check | Reason | Evidence |
|---|---|---|
| `MAGIC_DRC_MAGLEFS` (`sky130_sram_1kbyte_1rw1r_32x256_8.mag`) | Standard LibreLane macro flow (S11): uses the PDK abstract view so Magic verifies top-level routing around SRAM boundaries without flagging internal OpenRAM cell geometry | KLayout full-GDS DRC = `0`, Magic DRC = `0`, KLayout XOR = `0`, LVS = `0` on both runs |
| `GRT_RESIZER_ALLOW_SETUP_VIOS: true` (both) & `PL_RESIZER_ALLOW_SETUP_VIOS: true` (bonus) | Allows intermediate hold repair to prioritize hold closure when targeting aggressive setup margins (`5.55 ns` base / `4.95 ns` bonus) | Final post-RCX STA has `0` setup and `0` hold violations across all 6 TT+FF corners (base `+4.4381 / +0.3352 ns`, bonus `+4.0857 / +0.4508 ns`) |
| `RSZ_CORNERS = [nom_tt, min_ff, max_ff]` (slow-corner `ss_100C_1v60` STA non-blocking) | OpenRAM provides only a `TT_1p8V_25C` macro `.lib`, and grading evaluates `nom_tt_025C_1v80`; resizer optimizes typical setup plus fast/typical hold | `0` setup and `0` hold violations in all 6 corners (`nom/max/min_tt_025C_1v80`, `nom/max/min_ff_n40C_1v95`) in both `metrics.json` files |
| Non-blocking electrical warnings (`max_cap`, `max_slew`) | Not waived via config; reported by OpenSTA post-RCX | Base `nom_tt`: `max_cap = 11` (44 all-corner), `max_slew = 692` (10,240 all-corner); Bonus `nom_tt`: `max_cap = 111` (147 all-corner), `max_slew = 929` (10,595 all-corner); post-PNR `#1` GLS passes `33/33` (base) and `36/36` (bonus) with `0` interface errors |

---

## 5. Submitted Base PPA Numbers and Verification (`ws_base_2sram`, `final/metrics.json`)

| Metric | Submitted Base (`ws_base_2sram`) | Source / Formula |
|---|---:|---|
| `CLOCK_PERIOD` | **13.5 ns** | `config/config.json` |
| Setup WS (`nom_tt_025C_1v80`) | **+4.4381 ns** (`TNS = 0`) | `timing__setup__ws__corner:nom_tt_025C_1v80` |
| Effective period (`T_eff`) | **9.0619 ns** | `13.5 - 4.438062 ns` |
| `p6` cycle count | **14,337 cycles** | `2,263 + 12,074` |
| **Time (`p6`)** | **0.1299 ms** | `14,337 * 9.061938 ns = 129,921 ns` |
| Stdcell area | **591,756 µm²** (79,969 cells) | `design__instance__area__stdcell` |
| Macro area (2 × 1 KB SRAM) | **381,425 µm²** | `design__instance__area__macros` |
| **Total Area** (stdcell + macros) | **0.9732 mm²** | `591,756 + 381,425 µm²` (die 1.5660 mm², util 63.9%) |
| **Power** (`power__total`, `max_ff` / `nom_tt`) | **12.395 mW** / **10.903 mW** | `max_ff`: Int 8.421 + Sw 3.954 + Lk 0.0201 mW; `nom_tt` Macro: 3.094 mW |
| **Energy** (`power * time`) | **1.610 µJ** (`nom_tt`: 1.417 µJ) | `12.395 mW * 0.129921 ms` (`nom_tt`: `10.903 mW * 0.129921 ms`) |
| Hold WS (`nom_tt_025C_1v80`) | **+0.3352 ns** | `0` hold & `0` setup violations across all 6 TT+FF corners |
| Timing repair buffers | **21,266** | `design__instance__count__class:timing_repair_buffer` |
| Clock buffers / inverters / ICGs | **1,185 / 370 / 51** | `clkbuf` / `clkinv` / `dlclkp_4` |
| Routed wirelength | **1,564,926 µm** | `route__wirelength` |
| Signoff (`route/magic/KL/LVS/XOR/ant/ovl`) | **0/0/0/0/0/0/0** | All blocking checks clean |

**Comparison against the specification §12 reference (`0.80 ms`, `0.95 mm²`, `12.0 µJ`):** Time `0.16×` (6.2× faster), Area `1.02×`, Energy `0.13×` (7.5× lower).

**Base verification:** `0` RTL warnings (`iverilog -g2005 -Wall`); `38/38` RTL suites PASS (`6` public + `20` hidden + `12` edge/stall/back-to-back suites); `33/33` post-PNR gate-level simulation suites PASS (`final/nl/conv_accel.nl.v`, `-DUNIT_DELAY=#1`, `6` public + `20` hidden + `7` additional stress suites, `0` interface errors).

---

## 6. Bonus: Overlapped 4-SRAM Variant Beside Base (`ws_overlapped_4sram`, `final_overlapped/`)

### 6.1 Overlapped Architecture

Built on the exact same `pe.v`, `systolic_array.v`, `input_aligner.v`, `output_rescaler.v`, and `output_packer.v` modules as the base design, the bonus variant uses **4 × 1 KB SRAMs = 4 KB** (50% of the 8 KB limit) to overlap job `j+1` ingestion with job `j` execution and eliminate internal `ker_rd`/`psum_rd` contention:

- **Ping-pong image banks (`u_img_bank0_a`, `u_img_bank0_b`):** `in_bank_sel` writes the incoming job while `cmp_bank_sel` reads the computing job (`in_bank_sel ^ cmp_bank_sel == job_queued`).
- **Dedicated ping-pong kernel bank (`u_ker_bank`, A `0..63` / B `64..127`):** Removes kernel/partial-sum Port 1 contention in `multi_blk`, saving 600 cycles on `p6` Job 1.
- **Dedicated 256-word partial-sum / ring bank (`u_psum_bank`):** Double-buffers two `multi_blk` row-pairs (`0..127` / `128..255`).
- **Early acceptance (`rtl/ctrl_top_overlapped.v`):** Asserts `early_ready` once job `j`'s input stream completes (`!job_queued && input_done`), preloading job `j+1`'s kernel and up to 16 image rows in parallel while job `j` computes and drains, and skips `ST_WAIT_KER` whenever `ker_done == 1`.

### 6.2 Base vs. Overlapped Bonus Comparison

| Metric | Submitted Base (`ws_base_2sram`) | Submitted Overlapped Bonus (`ws_overlapped_4sram`) | Delta |
|---|---:|---:|---:|
| `CLOCK_PERIOD` / `T_eff` (`nom_tt`) | 13.5 / 9.0619 ns | **12.5 / 8.4143 ns** (+4.0857 ns WS) | -7.1% `T_eff` |
| Hold WS / 6-corner TT+FF violations | +0.3352 ns / 0 | **+0.4508 ns / 0** | 0 violations (6/6) |
| SRAM macros / total capacity | 2 × 1 KB (2 KB) | **4 × 1 KB (4 KB)** | +2 KB (50% of limit) |
| **Area** (stdcell + macros) | **0.9732 mm²** (591,756 + 381,425 µm²) | **1.3884 mm²** (625,524 + 762,850 µm²) | +42.7% |
| Stdcell count / utilization | 79,969 / 63.9% | **93,378 / 55.7%** | — |
| Sequential FFs / `dlclkp_4` ICGs | 6,623 / 51 | **6,783 / 60** | +160 FFs / +9 ICGs |
| Routed wirelength | 1,564,926 µm | **1,894,912 µm** | +21.1% |
| **Power** (`max_ff` / `nom_tt`) | **12.395 mW / 10.903 mW** (Macro 3.094 mW) | **10.699 mW / 9.039 mW** (Macro 0.247 mW) | -13.7% (`max_ff`) / -17.1% (`nom_tt`) |
| **`p6` batch total cycles** | **14,338** | **13,732** (1 overlap) | **-606 cycles (-4.2%)** |
| **`p6` Time** | **0.1299 ms** | **0.1155 ms** | **-11.1%** |
| **`p6` Energy** (`max_ff` / `nom_tt`) | **1.610 µJ / 1.417 µJ** | **1.236 µJ / 1.044 µJ** | **-23.2% / -26.3%** |
| Signoff (`route/magic/KL/LVS/XOR/ant/ovl`) | 0/0/0/0/0/0/0 | **0/0/0/0/0/0/0** | Clean |

### 6.3 Batch Total Cycles Across Multi-Job Suites & Bonus Verification

| Batch Test | Jobs | Base Batch Cycles | Overlapped Batch Cycles | Overlapped Accepts | Reduction |
|---|---:|---:|---:|---:|---:|
| `p4` (public multi-job) | 3 | 2,120 | **2,002** | 2 | -118 cyc (-5.6%) |
| `p6` (public `N=64` pair) | 2 | 14,338 | **13,732** | 1 | -606 cyc (-4.2%) |
| `e1_full_preload` (`stall_out 85,20`) | 8 | 18,544 | **17,840** | 7/7 | -704 cyc (-3.8%) |
| `e2_64_outstall` (`stall_out 60,12`) | 3 | 51,086 | **49,666** | 2/2 | -1,420 cyc (-2.8%) |
| `e3_zero_delay_alt` (`in 20,3`, `out 70,15`) | 16 | 33,738 | **32,740** | 15/15 | -998 cyc (-3.0%) |

**Bonus verification:** `0` RTL warnings (`iverilog -g2005 -Wall -f rtl/files_overlapped.f`); `38/38` RTL suites PASS; **`36/36` post-PNR gate-level simulation suites PASS** (`final_overlapped/nl/conv_accel.nl.v`, `-DUNIT_DELAY=#1`, `0` interface errors: `6/6` public + `20/20` hidden + `10/10` additional stress tests including max-value `K=16` followed by zero-kernel/zero-image jobs and 20-job backpressured marathons).

---

## 7. Layout Views and Repository Structure

- `final/render/conv_accel.png` — Submitted base `1350 × 1160 µm` routed layout with 2 SRAM macros (`[65, 700] S`, `[805, 700] S`).
- `final_overlapped/render/conv_accel.png` — Submitted bonus `1700 × 1500 µm` routed layout with 4 corner SRAM macros (`[80, 1020] S`, `[1140, 1020] S`, `[80, 80] N`, `[1140, 80] N`).
- `docs/render/` — Close-up placement and SRAM channel views.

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
final/                        Submitted base deliverables (gds/conv_accel.gds.gz; max 58 MB)
final_overlapped/             Submitted bonus deliverables (gds/conv_accel.gds.gz; max 73 MB)
scripts/opt_results.csv       Submitted base and bonus LibreLane signoff metrics
docs/design.md                This design document
```

---

## 8. Team Contributions

- **Ali Said:** Processing element (`pe.v`, 2-stage pipelined MAC and row-level clock gating), `input_aligner.v` (3-byte residual unpacker and 2-entry skid FIFO), `pixel_serializer.v` / `pixel_serializer_overlapped.v`, 4-SRAM ping-pong overlapped bonus (`*_overlapped.v`), and RTL/GLS signoff verification.
- **Ahmed El Naggar:** SRAM macro characterization and OpenRAM `.lib` `max_transition` fix (`config/lib/`), `sram_subsystem.v` (2-SRAM unified memory hierarchy and elastic read pipeline), top-level structural integration (`conv_accel.v`), physical floorplanning, base LibreLane timing/power closure (`ws_base_2sram`), and OpenROAD layout renders.
- **Hussein Mohamed:** `systolic_array.v` (8×8 nearest-neighbour array and unit testbench), `output_rescaler.v` (3-stage pipelined integer rescaler with round-half-up and saturation), `ctrl_top.v` (job manager, 3-mode tiling and large-kernel controller), and RTL integration reviews.
- **Seif Atef:** `output_packer.v` (stream packer, `out_valid`/`out_ready` skid backpressure, `done` handshake, and unit testbench), hidden and stress test suite development (`tests/hidden/` via `model/gold.py`), gate-level simulation checking, and design report documentation.

---

## 9. References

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
