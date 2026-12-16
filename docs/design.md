# Design Document — 2D Convolution Systolic Accelerator (CMPG307, Fall 2026)

**Project:** CMPG307 VLSI Course Project — Convolution Accelerator (RTL to GDS, sky130A)
**Team repo:** `Systolic-2D-Convolution-Accelerator`  
**Top module:** `conv_accel` (Verilog-2005), `rtl/conv_accel.v`  
**Process / flow:** sky130A PDK, LibreLane 3.0.14, typical corner  
**Required per:** project handout §13 Table 2 (`docs/design.md`) and §5/§6/§7/§8

This document records every design decision, states whether it is **fixed by the project
specification** or **taken from a research paper / authoritative source**, cites the exact
part of the source, links the full paper, and shows where each decision is implemented in
the RTL.

---

## Source papers & authoritative references (full links)

| # | Source | Role in this design | Link |
|---|--------|--------------------|------|
| S1 | V. Dumoulin & F. Visin, "A guide to convolution arithmetic for deep learning," 2016 | Convolution arithmetic (output size, MAC count, tiling/halo), kernel-not-flipped convention | https://arxiv.org/abs/1603.07285 (DOI 10.48550/arXiv.1603.07285) |
| S2 | N. P. Jouppi et al., "In-Datacenter Performance Analysis of a Tensor Processing Unit," ISCA 2017 | 256×256 systolic array of 8-bit MACs — scaled down here to 8×8 | https://arxiv.org/abs/1704.04760 (DOI 10.48550/arXiv.1704.04760) |
| S3 | H. Genc et al., "Gemmini: Enabling Systematic Deep-Learning Architecture Evaluation via Full-Stack Integration," DAC 2021 (arXiv 2019) | Systolic-array dataflows: output-stationary / weight-stationary, identical neighbour-only PEs | https://arxiv.org/abs/1911.09925 (DOI 10.48550/arXiv.1911.09925) |
| S4 | B. Jacob et al., "Quantization and Training of Neural Networks for Efficient Integer-Arithmetic-Only Inference," CVPR 2018 (arXiv 2017) | Integer-only rescaling `out = min(round(acc·M/2ˢ), 255)`, round-half-up, saturation | https://arxiv.org/abs/1712.05877 (DOI 10.48550/arXiv.1712.05877) |
| S5 | H. T. Kung, "Why Systolic Architectures?," IEEE Computer, vol. 15, no. 1, 1982 | Systolic array definition: identical cells, data to neighbours only, one PE hop/cycle, data reuse | cited in project handout §4 References |
| S6 | Y.-H. Chen, J. Emer, V. Sze, "Eyeriss: A Spatial Architecture for Energy-Efficient Dataflow for Convolutional Neural Networks," ISCA 2016 | Row-stationary / output-stationary / weight-stationary CNN dataflows | cited in project handout §4 References |
| S7 | Arm, AMBA AXI4-Stream Protocol Specification (IHI 0051), §2 handshake process | valid/ready stream handshake (TVALID/TREADY) | https://developer.arm.com/documentation/ihi0051/latest |
| S8 | AMD, Vitis HLS User Guide (UG1399), Block-Level Control Protocols | start/ready/done block-level job control protocol | https://docs.amd.com/r/2022.2-English/ug1399-vitis-hls/Block-Level-Control-Protocols |
| S9 | VLSIDA/OpenRAM PR #306: "Do not emit an input max_transition below the library default" | SRAM .lib max_transition fix (0.04 → 0.5 ns), RSZ-0090 | https://github.com/VLSIDA/OpenRAM/pull/306 |
| S10 | VLSIDA/sky130_sram_macros issue #4 | sky130 SRAM max_transition on addr/wmask pins | https://github.com/VLSIDA/sky130_sram_macros/issues/4 |
| S11 | LibreLane 3.0.14 docs, "Using Macros" | SRAM macro integration (LEF/GDS/.lib, power pins) | https://github.com/librelane/librelane/blob/3.0.14/docs/source/usage/using_macros.md |

---

## 1. Compute core — systolic array & PE

### 1.1 Output-stationary 8×8 systolic array of identical PEs

**Decision.** The compute core is exactly one 8×8 = 64-PE systolic array. Every PE is
identical, exchanges data only with its direct neighbours, only edge PEs talk to the
outside world, and every value moves exactly one PE per clock cycle.

**Source.** S5 Kung 1982 defines the systolic array: "a grid of identical PEs... data enter
at the edges and move through the array like a pulse... every connection between two PEs
passes through a register, so a value moves exactly one PE per clock cycle... Each value is
read once and used by every PE it passes: this is data reuse" (project handout §4, "Systolic
Array"). S3 Gemmini 2021 builds arrays that run output-stationary or weight-stationary with
neighbour-only connections. S2 Jouppi/TPU 2017 shows the real-world anchor: a 256×256
systolic array of 8-bit MACs for CNN inference; this project scales that down to 8×8.

**Mapping to this project (output-stationary).** Each PE keeps its **partial sum (`acc`)** in
place (stationary) and accumulates `acc += pixel × weight`; pixels flow east (west edge in),
weights flow south/north (14-stage north skew chain), partial sums leave only when complete
(shift-up drain out of Row 0). This matches S3's output-stationary column: "partial sum
stays in the PE; pixels and weights move; suited to: each output needs many MACs, sums leave
only when complete" (handout §4 "Dataflow" table).

**Handout-fixed:** compute core must be exactly 8×8 identical PEs; nearest-neighbour only; one
PE hop/cycle; every convolution MAC inside the array (project handout §4 "In this project"
and §Specification). **Paper-derived:** output-stationary choice and the neighbour-only /
one-hop-per-cycle discipline (S3, S5).

**Implementation:** `rtl/systolic_array.v` (8×8 `pe` generate grid, 14-stage north weight skew,
Row-0 drain mux), `rtl/pe.v` (one PE), wired in `rtl/conv_accel.v:230-244`.

### 1.2 PE — 24-bit accumulator, single-cycle 8×8 MAC

**Decision.** Each PE performs one unsigned 8×8 multiply per cycle into a 24-bit running
sum (`acc`), with a shadow `drain_reg` for shift-up draining, `last_mac` token, and
`job_clear` between jobs.

**Source.** S4 Jacob 2018 / the handout §5 require 8-bit pixel × 8-bit weight products summed
into a full integer accumulator before rescaling. The 24-bit width is a **design calculation,
not a paper value**: worst-case `K=16` sum = `16² × 255 × 255 = 256 × 65,025 = 16,646,400 <
2²⁴ − 1 = 16,777,215`, so 24 bits is exact with zero overflow (stated in `rtl/pe.v:4` and
implementation plan §1.2 "Dataflow").

**Opt8 pipeline split (this team's timing fix).** In `opt8` the 8×8 multiply is registered
(`prod_q`) into Stage 1 and the 24-bit add into Stage 2, dropping the PE MAC path
10.17 ns → 8.18 ns at the cost of +1,152 FFs (docs/opt6_vs_opt8_walkthrough.md §3.4). The
systolic hop tokens (`px_out`, `w_out`, `valid_out`, `last_mac_out`) remain 1 hop/cycle
unchanged.

**Implementation:** `rtl/pe.v` (Stage-1 `prod_q`, Stage-2 `acc`/`drain_reg`, `valid_p`/`last_mac_p`);
`rtl/conv_accel.v:249-280` (drain-pair pipeline register).

### 1.3 Scheduling — `t = j + 2c + r`, 14-stage tapped weight skew

**Decision.** Weight stream enters the north edge through a 14-stage tapped shift chain
(taps at stages 0, 2, 4, …, 14), creating a 2-cycle/column horizontal skew. Pixels enter the
west edge with 1-cycle/row skew. The rendezvous at PE(r,c) is
`t = k + (i−1) + (j−1)` in the handout's notation; implemented as `t = j + 2c + r`
(1-cyc row skew left, 2-cyc col skew top).

**Source.** S5 Kung 1982 one-hop-per-cycle register between PEs is what makes the skew and
wave deterministic (handout §4 "Systolic Array": "The skew, the wave and the cycle counts all
follow from this one fact"). The rendezvous math `t = k + (i−1) + (j−1)` is handout §4
"Step 4: the full 4×4 array". The 2-cycle column skew (taps every 2 stages) is this team's
mapping to an 8×8 physical grid with a scalar north weight feed.

**Implementation:** `rtl/systolic_array.v:47-69` (14-stage `w_pipe`/`v_pipe`/`lm_pipe`, taps
`2c−1`), `rtl/ctrl_top.v` shadow-drain hazard guard (`drain_guard_cyc = 17 + 4·R`).

### 1.4 Row-0 shift-up drain

**Decision.** When a tile's MACs complete, each PE snapshots `acc` into `drain_reg` on
`last_mac` and clears `acc`; Row 0 then shifts its `drain_reg` values upward (south→north)
out of the array via a 4:1 pair mux (`drain_pair_sel`), 2 pixels/cycle, 32 cycles/tile,
guarded by `drain_busy`.

**Source.** S5 Kung 1982 / S3 Gemmini: sums "leave [the PE] only when complete" (output-stationary,
handout §4 dataflow table). The handout §4 "Step 2" notes results "leave through the PE's bottom
connection as soon as they are complete"; this project instead drains up out of Row 0 — a
**design choice** (handout §4 "The results still leave once complete; how they leave the array
is a design choice").

**Opt8 fix.** The drain trigger tap moved from PE(3,7) to PE(4,7) so `shift_up #1` fires at
P+23, one cycle after PE(7,7)'s Stage-2 `drain_reg` capture at P+22 (docs/opt6_vs_opt8_walkthrough
§3.5). Zero extra FFs.

**Implementation:** `rtl/systolic_array.v:128-140` (drain mux, `tile_drain_ready` tap at
`valid_v[47]` = PE(4,7)), `rtl/pe.v:85-89` (`drain_reg` capture on `valid_p&&last_mac_p` else
`shift_up`), `rtl/ctrl_top.v:135-142` (drain sequencer).

---

## 2. Data movement — tiling, halo, large kernels

### 2.1 Tiling — 1×64 horizontal strip tiles on the 8×8 grid

**Decision.** Output work is split into 1-row × 64-col strip tiles; tile row0 maps to PE row
`r` producing `out[row0][8r+c]`, c=0..7. `PE(r,c)` computes `out[row0][8r+c]`. Out-of-bounds
columns (`8r+c ≥ O`) are masked at the output packer. Tile counts: K=3 → 62 tiles; K=16 → 49 tiles.

**Source.** S1 Dumoulin & Visin 2016 gives the output-size formula `(N−K+1)²` and per-output
`K²` MACs (handout §1 "Convolution"). The handout §4 "Convolution on the Array" defines
tiling: "A T×T tile of outputs needs a (T+K−1)×(T+K−1) block of input pixels. Neighbouring tiles
share K−1 rows or columns of input" (the halo). Tiling is required because a job has up to
3,969 outputs (N=64,K=2) against only 64 PEs — a **design choice** left free by the handout.

**Implementation:** `rtl/ctrl_top.v` tile launcher (`tile_start`, `tile_row0`, `next_fetch_row0`
0..`cfg_o_m1`), `rtl/output_packer.v` OOB masking (`pxN_oob_ok`, `cur_col_a/b <= cfg_o_m1`).

### 2.2 Large kernels (K up to 16 > 64 PEs)

**Decision.** A 16×16 kernel = 256 weights > 64 PEs, so weights are streamed serially through
the 14-stage north skew chain (1 word every 4 cycles, `csb1` idle 75% of the time) rather than
all resident in the array at once.

**Source.** Handout §4 "Convolution on the Array": "A 16×16 kernel has 256 weights, more than
the 64 PEs. How this case is handled is a design choice." The serial weight feed through a
skew chain is the systolic answer (S5 one-hop-per-cycle; S3 Gemmini spatial dataflow).

**Implementation:** `rtl/pixel_serializer.v` kernel unpacker (`w_byte`, `w_valid`, `w_last_mac`,
`ker_rd_en`, `ker_prefetch_next`), `rtl/systolic_array.v` north weight chain.

---

## 3. Memory — SRAM macros only for bulk data (≤ 8 KB)

### 3.1 Memory hierarchy — registers = working set, SRAM = bulk

**Decision.** Flip-flops hold only the working set (operands in the array, weights in PEs,
accumulators, pipeline/control regs). All bulk data (image rows, kernel, partial sums, results
waiting to be sent) lives in SRAM macros. No flip-flop buffers for bulk data.

**Source.** Project handout §6 "Memory hierarchy" and "In this project": "Registers hold only
the working set... Bulk data is stored in SRAM macros... Total SRAM limited to 8 KB... A buffer
built from flip-flops, in any form, is not accepted." The general principle (fast/small
registers next to arithmetic; large/cheap SRAM for bulk) matches S2 TPU's 28 MiB on-chip storage
and every processor (handout §6 "In the real world"). **Handout-fixed**, not paper-derived.

**Quantitative basis (handout §6):** 1 KB in registers = 0.50 mm², 35 mW, 33 min flow; 1 KB in
SRAM macro = 0.19 mm², 1.6 mW, 4 min flow → registers cost 2.6× area, 22× power, 8× flow time.

### 3.2 Macro choice — 3× sky130_sram_1kbyte_1rw1r_32x256_8 (1 KB each, 3 KB base)

**Decision.** Three 256×32 (1 KB) 1rw1r sky130 SRAM macros: 2× image banks (bank-interleaved by
`col[3]`) + 1× kernel SRAM. Total base SRAM = 3 KB (≈0.51 mm²), under the 8 KB cap. Chosen over
`sram_1rw1r_32_256_8_sky130` because: half the .lib internal-clock power (9.59 vs 19.03 pJ/edge),
faster access/setup (0.339 vs 0.449 ns), native vccd1/vssd1 pins, clean .lib (no phantom wmask1),
safe T_HOLD=1 ns in the Verilog model (avoids zero-delay `dout1 = 32'bx` race in GLS).

**Source.** Handout §6 SRAM macros table lists the PDK macros and areas; the selection rationale
is this team's engineering choice documented in `rtl/sram_subsystem.v:8-13`. Macro integration
per S11 LibreLane "Using Macros".

### 3.3 Bank interleaving & circular 32-row buffer

**Decision.** Image columns interleaved into Bank 0 / Bank 1 by `col[3]` so adjacent PE rows
(8 cols apart) hit opposite banks → zero read conflicts. Circular 32-row buffer with guard
`rows_written − row0 < 31`; address `addr0 = {row[4:0], col[5:4], col[2]}`.

**Source.** Tiling/halo sharing (handout §4 Figure 13; S1) motivates keeping reused input rows
on-chip in a circular buffer — this team's mapping. Bank interleaving to avoid read conflicts is
a standard SRAM multi-port technique (this team's choice).

### 3.4 Port-1 posedge capture + 2-slot elastic skid (opt8 timing fix)

**Decision.** OpenRAM updates `dout1` on `negedge clk1` and emits `32'bx` on `posedge clk1`.
A dedicated fanout-1 posedge capture register (`cap_*`) sits directly on `raw_dout1_*` (zero muxes
on the half-cycle wire), plus a 1-entry full-cycle skid register (`skid_*`) for 2-cycle-latency
elastic back-pressure. +101 FFs (204 vs 103), cuts SRAM half-cycle overhead from T/2+3.44 ns to
T/2+1.21 ns (−2.23 ns).

**Source.** OpenRAM behaviour (S9/S10); skid-register elastic buffering is a standard
back-pressure technique (this team's implementation; handout §3 "Back Pressure"). Timing fix
documented in docs/opt6_vs_opt8_walkthrough.md §3.1.

### 3.5 The .lib max_transition fix (mandatory, handout §6 "Known issue")

**Decision.** A fixed copy of each `.lib` used is kept in `config/lib/` with
`max_transition` on `addr0`, `addr1`, `wmask0` set from 0.04 → 0.5 ns (library default), and
`config/config.json` points to the copy. Side effect: timing tables stop at 0.04 ns, so slower
edges are extrapolated — this is stated in the design document (this paragraph) per the
handout's requirement.

**Source.** Handout §6 "Known issue in the .lib files" and §6 References S9/S10
(VLSIDA/OpenRAM PR #306, sky130_sram_macros issue #4). **Handout-mandated fix.**

**Implementation:** `config/config.json:72-75` lib path → `dir::lib/..._TT_1p8V_25C.lib`;
`config/lib/sky130_sram_1kbyte_1rw1r_32x256_8_TT_1p8V_25C.lib` (fixed copy).

---

## 4. Output stage — rescaling & packing

### 4.1 Rescaling — `out = min(round(acc·M/2ˢ), 255)`, round-half-up

**Decision.** The 24-bit accumulator is multiplied by `M = cfg_scale` (1–255) and right-shifted
by `s = cfg_shift` (0–31), rounded to nearest (exact half rounds up), saturated to 255. Dual
2-stage 33-bit rescalers produce 2 pixels/cycle; `s == 0` bypasses the shift.

**Source.** S4 Jacob 2018 integer-only inference: accumulator rescaled with an integer
multiplier and a power-of-two (shift) — "Multiply by an integer M, then divide by 2ˢ... One
multiplier, no divider, and fine steps" (handout §5 "Why M/2s", citing S4). Round-half-up and
saturation are handout §5 "The Rule"/"Examples", computed exactly by `gold.py:58-68` using
`Fraction`. **Output rule is handout-fixed**; the M/2ˢ integer implementation follows S4.

**Opt8 pipeline.** Stage 1 splits the 24×8 multiply into two 12×8 partial products
(`prod_lo`, `prod_hi`); Stage 2 combines, shifts first, round-half-up + sat to 255
(`rtl/output_rescaler.v`). Registering the drain pair before the rescaler (opt8 §3.6) broke
the 10.34 ns drain→rescaler path to 7.73 ns.

**Implementation:** `rtl/output_rescaler.v`; `rtl/conv_accel.v:249-317` drain pipeline + dual
rescaler instantiation; `gold.py:66-68` reference.

### 4.2 Output packing — LSB-first, 4 px/word, zero-pad ONLY final word, done @ last+1

**Decision.** Keeps in-bounds pixels (OOB columns dropped), packs them LSB-first 4 per word
continuously across rows, zero-pads only the final word of a job, runs the valid/ready output
handshake, and pulses `done` for exactly one cycle at (last word transferred)+1. Generates
registered `global_stall` to freeze upstream on output back-pressure. 1-beat input skid
buffer captures a live beat on the first `out_valid && !out_ready` cycle.

**Source.** Handout §3 "Pixels in Words" / "Output" (packing, pixel p in word ⌊p/4⌋,
LSB-first, unused bytes 0); §3 "done: one cycle, after the last output word"; §3
"Back Pressure". valid/ready handshake from S7 AXI4-Stream. **Handout-fixed behaviour.**

**Implementation:** `rtl/output_packer.v`; `rtl/conv_accel.v:322-337`.

---

## 5. Interface — fixed ports & protocols

### 5.1 Ports (handout-fixed, exact)

`clk`, `rst_n` (async active-low); `cfg_image_size[6:0]` (N 16–64), `cfg_kernel_size[4:0]`
(K 2–16), `cfg_scale[7:0]` (M 1–255), `cfg_shift[4:0]` (s 0–31); `start`/`ready`/`done`;
`in_data[31:0]`/`in_valid`/`in_ready`; `out_data[31:0]`/`out_valid`/`out_ready`.

**Source.** Project handout §Specification (ports table) — **fixed, governs over all else**
(handout §Specification: "If any wording elsewhere in this handout differs, this page
governs").

### 5.2 valid/ready stream handshake (S7 AXI4-Stream)

**Decision.** Sender drives data+valid, receiver drives ready; word transfers on an edge with
valid=ready=1; valid not withdrawn and data unchanged before transfer; receiver may raise/lower
ready at any time; back pressure travels opposite the data.

**Source.** S7 Arm AXI4-Stream IHI 0051 §2 handshake process (handout §3 References). Implemented
on both streams and in `rtl/output_packer.v` (`global_stall`, skid) and `rtl/input_aligner.v`
(`in_ready`).

### 5.3 Job control — start/ready/done (S8 Vitis HLS)

**Decision.** `ready`=1 when idle; job accepted on edge `start=ready=1`, configuration sampled
then; input words only after acceptance; `done` one cycle after last output word; jobs back to
back without reset; nothing from one job changes the next. Base design: `ready`=1 only while
idle.

**Source.** S8 AMD Vitis HLS UG1399 Block-Level Control Protocols (handout §3 References);
handout §3 "Jobs: start, ready, done" and §Specification. **Handout-fixed behaviour; base
vs overlapped is a design choice** (§8 "Beyond the Base Design" — overlapped = +3 bonus).

**Implementation:** `rtl/ctrl_top.v` Job Manager FSM (`ST_RESET`/`ST_IDLE`/`ST_RUN`,
`ready = (state==ST_IDLE)`, `job_start`, `job_clear`), `rtl/conv_accel.v:111-142`.

### 5.4 Two layers of control (Job phases FSM + per-stage valid bits)

**Decision.** Job phases (accept → kernel in → image in → compute → results out → done) run as a
small FSM; data movement uses 1-bit valid tokens travelling with data through pipelines and the
array (1 bit per stage), so a 5-stage pipeline's 2^25 state combinations collapse to a few FSM
states + valid bits.

**Source.** Handout §7 "Two Layers of Control" — **handout-described mechanism**, this team's
organization (4 decoupled FSMs + 1-bit tokens) is a design choice. Bonus adds a 2-entry Config
Queue (handout §1.2 "Control & +3 Bonus").

**Implementation:** `rtl/ctrl_top.v` (Job Manager + Compute/Skew Sequencer + Row-0 Drain
Sequencer + Output control); `rtl/pe.v` valid/last_mac tokens; `rtl/systolic_array.v` skew
chain valid/last_mac tokens.

---

## 6. Build order & verification

Per handout §9 "Build Order": PE → systolic array → output stage → input/output sides → memory →
controller & full system → RTL-to-GDS → bonus. Verification per §10: gate-level simulation of
the submitted `final/` netlist with the provided testbench + PDK macro models, public + hidden
tests. Hidden tests cover the full legal range of N, K, M, s, stalls on both streams, and jobs
back to back.

**Implementation:** `rtl/files.f` (compile order), `tb/` (per-module + top testbenches),
`model/gold.py` (gold model + test writer), `tests/public/p1..p6`, `scripts/check.py`.

---

## 7. Flip-flop audit (zero bulk storage in FFs)

Per handout §6 and implementation plan §3.3:

| Block | Approx. FFs | What it stores (spec-legal category) |
|-------|-------------|--------------------------------------|
| systolic_array (64 PEs + 14-stage W) | ~4,364 | 24b acc, 24b drain_reg, 8b operand hops, valid/last_mac, 14×8b W skew |
| pixel_serializer | ~448 | 32B working-set serializer (8×4B shift + 6×4B hold), built-in 1-cyc row skew |
| sram_subsystem (3× dout1 skid) | ~204 | 3× cap (96) + 3× skid (96) + 12 control |
| input_aligner | ~58 | 24 residual data + 34 FSM/counter/config |
| output_rescaler (×2) + output_packer | ~242 | prod_q/hi/lo, 3B residual, out_data/valid/done |
| ctrl_top (FSMs & counters) | ~58 | latched cfg_*, states, row0, i, t_krow, drain_busy |
| Bulk image/kernel storage | **0 FFs** | 100% in PDK SRAM macros (3 KB base / 4 KB bonus) |

**Implementation:** `rtl/sram_subsystem.v:26` (FF count comment), `rtl/pe.v:8` (66 FFs/PE),
`rtl/output_packer.v:32-33`, implementation plan §3.3.

---

## 8. Waived flow checks & .lib side effect

- `.lib` max_transition fix applied (mandatory, §3.5 above); side effect = extrapolated slews
  beyond 0.04 ns, stated here per handout requirement.
- Every other flow check (DRC Magic/KLayout, LVS, antenna, XOR) runs clean on the locked run
  (0 errors); any waiver requires a written reason with evidence in this document — none are
  waived on the locked run.

**Source.** Handout §11 "From RTL to GDS" ("A check that is waived needs a written reason... in
the design document"), §6 "Known issue in the .lib files".

---

## 9. PPA numbers (locked run `opt8_14.5ns`, from `final/metrics.json`)

| Metric | Value | Reference point |
|--------|-------|-----------------|
| CLOCK_PERIOD | 14.5 ns | tuned knee (walkthrough §1) |
| t_eff (nom_tt) | 8.684 ns | CLOCK_PERIOD − setup_ws (14.5 − 5.8159) |
| p6 cycles (2 jobs) | 22,185 | K=3 + K=16 reference workload |
| Time | 0.1927 ms | cycles × t_eff |
| Area (stdcell + macros) | 1.139 mm² | 566,827 + 572,138 µm² |
| Power (max_ff) | 53.505 mW | power__total |
| Energy | 10.308 µJ | power × time |
| GLS | 6/6 pass, clean flow | 0 DRC/LVS/antenna/XOR/GLS errors |

**PPA vs project.pdf worked example (best fully correct: time 0.80 ms, area 0.95 mm²,
energy 12.0 µJ):** time 1.14×, area 1.20×, energy 0.86× — all within 2× → 0.75 per axis
→ PPA ≈ 1 + 0.75×3 = **3.25 / 4** (handout §12 PPA rubric).

**Source.** Handout §12 PPA; `final/metrics.json`; `docs/ppa_metrics.csv`; docs/opt6_vs_opt8_walkthrough.md §1.

---

## 10. Repository layout (per handout §13 Table 2)

```
rtl/          pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
              pixel_serializer.v, output_rescaler.v, output_packer.v,
              ctrl_top.v, conv_accel.v, files.f
tb/           per-module + top testbenches
config/config.json   (relative dir:: / pdk_dir:: paths only)
config/lib/          fixed SRAM .lib copy
final/               submitted run's runs/<tag>/final/
docs/design.md       this document
bonus/               overlapped-jobs version (+3)
```

All paths relative (no `/home/...` absolute paths). Verilog-2005 throughout.

---

## 11. Team contributions (per implementation plan §4)

- Member A (Compute Core): `pe.v`, `systolic_array.v`, unit TBs (K=3, 16), bonus overlap stress tests
- Member B (Memory & Input): Day-1 PDK macro check + .lib patch, `sram_subsystem.v`, `input_aligner.v`,
  `pixel_serializer.v`, bonus 2 KB kernel ping-pong
- Member C (Output & Control): `output_rescaler.v`, `output_packer.v`, `ctrl_top.v`, `conv_accel.v`,
  full integration, bonus config queue
- Member D (PD, PPA & Verif.): hidden-stress suite (gold.py), RTL/GLS/PPA scripts, `config/config.json`,
  floorplan & CLOCK_PERIOD sweeps, DRC/LVS/antenna/XOR closure, base & bonus GLS sign-off, this document

---

**Decision provenance summary.** Fixed-by-spec: ports, protocols, 8×8 array, SRAM-only bulk ≤8KB,
Verilog-2005, output rule, .lib fix, base ready-while-idle. Paper-derived (S1–S5): systolic
array/one-hop/data reuse (S5/S3), output-stationary dataflow (S3), TPU 256×256 anchor scaled to 8×8
(S2), convolution arithmetic & tiling/halo (S1), integer M/2ˢ rescaling (S4), valid/ready handshake
(S7), start/ready/done job control (S8). Team engineering (timing/area/PPA): 24-bit acc, `t=j+2c+r`,
14-stage skew, shift-up drain, 3×1KB macros + bank interleaving, posedge capture + skid, 2-stage PE
MAC, 33-bit rescaler, global_stall packer, CLOCK_PERIOD 14.5 ns.
