<div align="center">

# Systolic 2D Convolution Accelerator

**64-PE Snaked Weight-Stationary RTL-to-GDS Accelerator on Sky130A**

[![Live Simulator](https://img.shields.io/badge/▶%20Live%20Simulator-Interactive-0F766E?style=flat-square)](https://htmlpreview.github.io/?https://github.com/Ali-Said1/Systolic-2D-Convolution-Accelerator/blob/main/docs/systolic_sim.html)
[![Verilog-2005](https://img.shields.io/badge/HDL-Verilog--2005-1572B6?style=flat-square&logo=verilog&logoColor=white)](#architecture-at-a-glance)
[![AXI4-Stream](https://img.shields.io/badge/Interface-AXI4--Stream-7C3AED?style=flat-square&logo=arm&logoColor=white)](#specifications)
[![Sky130A](https://img.shields.io/badge/PDK-SkyWater%20sky130A-0F766E?style=flat-square&logo=raspberrypi&logoColor=white)](#physical-signoff--ppa)
[![LibreLane](https://img.shields.io/badge/ASIC%20Flow-LibreLane%203.0.14-2563EB?style=flat-square&logo=chipotle&logoColor=white)](#run-rtl-to-gds-librelane)
[![Icarus Verilog](https://img.shields.io/badge/Sim-Icarus%20Verilog-4B5563?style=flat-square&logo=gnu&logoColor=white)](#quick-start-open--run)
[![OpenRAM](https://img.shields.io/badge/Memory-OpenRAM%201KB%20SRAM-D97706?style=flat-square&logo=databricks&logoColor=white)](#memory-hierarchy)
[![Python](https://img.shields.io/badge/Gold%20Model-Python%203-3776AB?style=flat-square&logo=python&logoColor=white)](#custom-tests--waveforms)
[![KLayout](https://img.shields.io/badge/Signoff-KLayout%20%7C%20Magic%20%7C%20LVS-059669?style=flat-square&logo=checkmarx&logoColor=white)](#physical-signoff--ppa)

_CMPG307 VLSI Course Project (Fall 2026) — CMP28 VLSI Class Course Project_

**[Launch Interactive Cycle Simulator (`docs/systolic_sim.html`)](docs/systolic_sim.html)** · **[Full Design Report](docs/design.md)** · **[Base Metrics](final/metrics.json)** · **[Bonus Metrics](final_overlapped/metrics.json)**

</div>

---

## Why This Design Stands Out

Most systolic arrays stall on weight reloads, duplicate image fetches, or burn power across idle PEs. Our **8×8 Snaked Weight-Stationary (WS)** accelerator solves all three:

- **6.2× faster** than the spec §12 reference (`0.1299 ms` vs `0.80 ms` on `p6`) and **7.5× lower energy** (`1.610 µJ` vs `12.0 µJ`).
- **Zero flush cycles:** Shadow weights (`w_shadow`) shift North→South while the array computes, and a wave-pipelined `swap_in` token activates the next pass on the exact first pixel.
- **2-Stage Pipelined PE (`66 FFs/PE`):** Pixels arrive 1 cycle ahead of partial sums, decoupling the `8×8` multiply (`prod_q`) from the `24-bit` add (`psum_out`) with zero extra pipeline registers.
- **Row-Level Clock Gating (`dlclkp_4`):** 8 balanced per-row clock gates track the wave offset; unreset datapath FFs cut total power by **76.8%** vs our earlier output-stationary prototype.
- **Two Clean Signoff Runs (`0/0/0/0/0/0/0` DRC/LVS/XOR/Antenna):**
  - **Base (`ws_base_2sram`):** `2 × 1 KB` SRAMs, `0.9732 mm²`, `9.06 ns` effective period (`110.4 MHz`).
  - **Bonus (`ws_overlapped_4sram`):** `4 × 1 KB` ping-pong SRAMs overlapping job `j+1` ingestion with job `j` compute, `8.41 ns` (`118.8 MHz`), `1.044 µJ` (`nom_tt`).

---

## Interactive Cycle & Mode Simulator

[![Open Live Simulator](https://img.shields.io/badge/▶%20Launch%20Live%20Simulator-systolic__sim.html-0F766E?style=flat-square)](https://htmlpreview.github.io/?https://github.com/Ali-Said1/Systolic-2D-Convolution-Accelerator/blob/main/docs/systolic_sim.html)

Open [`docs/systolic_sim.html`](docs/systolic_sim.html) in any browser (or launch it directly above) for a live, cycle-accurate visualization of the 8×8 array:

- **Switch modes live:** `split_mode` (`K ≤ 4`, dual `4×8` chains @ `2 px/cyc`), `mid_mode` (`5 ≤ K ≤ 8`, single `8×8` snake @ `1 px/cyc`), and `multi_blk` (`9 ≤ K ≤ 16`, 4-tile SRAM accumulation).
- **Control & animate:** Play/Pause, Step `+1` cycle, adjust speed, trigger **Shift Shadow Weights** (`w_shift_en`), and fire **Wave Swap** (`swap_in`).
- **Inspect any PE:** Click any `PE(r, c)` cell to watch Stage 1 (`prod_q`), Stage 2 (`psum_out`), `w_reg` / `w_shadow`, and per-row `dlclkp_4` clock gating (`row_en`) update in real time.

<details>
<summary>Quick Inline Preview: 8×8 Snaked Array & 2-Stage PE Cycle Flow</summary>

```text
  w_load_bus[63:0] ──► (Shifts North→South in 8 cycles while current pass computes)
  ┌─────────────────────────────────────────────────────────────────────┐
  │ Row 0 (E→W px): PE(0,0) ──► PE(0,1) ──► ... ──► PE(0,7)             │
  │                                                   │ (step South)    │
  │ Row 1 (W→E px): PE(1,0) ◄── PE(1,1) ◄── ... ◄── PE(1,7)             │
  │   │                                                                 │
  │  ...  (split_mode breaks snake at Row 3 → PE(3,0) exits to Res A)   │
  │   ▼                                                                 │
  │ Row 7 (W→E px): PE(7,0) ◄── PE(7,1) ◄── ... ◄── PE(7,7)             │
  └───────────────────│─────────────────────────────────────────────────┘
                      ▼
             Rescaler A / B ──► Output Packer (4×8b/word)
```

</details>

---

## Architecture at a Glance

### 1. Top-Level Dataflow Pipeline

```mermaid
flowchart LR
    IN["in_data[31:0]<br/>in_valid / in_ready"] --> IA["input_aligner<br/>2-entry skid + 3B unpacker"]
    IA -->|"Kernel + 16-row Image"| SRAM["sram_subsystem<br/>2×1KB (Base) / 4×1KB (Bonus)"]
    SRAM -->|"Row-reuse + w_load"| SER["pixel_serializer<br/>8-row contra-flow + row_en_sr"]
    SER -->|"px_edge_bus + w_load_bus"| SA["systolic_array<br/>8×8 Snaked WS (64 PEs)"]
    SA -->|"PE(3,0) & PE(7,0)"| RES["output_rescaler A & B<br/>3-stage round-half-up + sat"]
    RES -->|"Valid pixels"| PK["output_packer<br/>4×8b pack + 1-beat skid"]
    PK --> OUT["out_data[31:0]<br/>out_valid / out_ready / done"]
    CTRL["ctrl_top<br/>start / ready / 3-mode FSM"] -.-> IA & SRAM & SER & SA & PK
```

### 2. Inside the 8×8 Snaked Array & 2-Stage PE

Pixels flow **East→West** on even rows and **West→East** on odd rows (contra-flow), while 24-bit partial sums snake **East** on even rows and **West** on odd rows. In `split_mode` (`K ≤ 4`), the snake breaks between Row 3 and Row 4 to emit **2 pixels/cycle**.

```mermaid
flowchart TB
    W["w_load_bus[63:0] (North → South, 8 cycles)"] --> R0
    subgraph TOP["Top Half (Rows 0–3) → Rescaler A"]
        direction TB
        R0["Row 0: PE(0,0) → ... → PE(0,7)  |  px: E → W"] --> R1["Row 1: PE(1,0) ← ... ← PE(1,7)  |  px: W → E"]
        R1 --> R2["Row 2: PE(2,0) → ... → PE(2,7)  |  px: E → W"] --> R3["Row 3: PE(3,0) ← ... ← PE(3,7)  |  px: W → E"]
    end
    R3 -->|"split_mode = 1: exit PE(3,0) to Rescaler A"| RESA["Rescaler A"]
    R3 -.->|"split_mode = 0: snake continues to PE(4,0)"| R4
    subgraph BOT["Bottom Half (Rows 4–7) → Rescaler B / Final Exit"]
        direction TB
        R4["Row 4: PE(4,0) → ... → PE(4,7)  |  px: E → W"] --> R5["Row 5: PE(5,0) ← ... ← PE(5,7)  |  px: W → E"]
        R5 --> R6["Row 6: PE(6,0) → ... → PE(6,7)  |  px: E → W"] --> R7["Row 7: PE(7,0) ← ... ← PE(7,7)  |  px: W → E"]
    end
    R7 -->|"exit PE(7,0)"| RESB["Rescaler B (split) / Rescaler A (full)"]
```

Inside each `pe.v` (`66 FFs`):

- **Stage 1 (Cycle `t`):** `prod_q <= px_in * (swap_in ? w_shadow : w_reg)` and `px_out <= px_in`.
- **Stage 2 (Cycle `t+1`):** `psum_out <= psum_in + {8'd0, prod_q}`, `valid_out <= valid_in`, `swap_out <= swap_in`.

### 3. Automatic 3-Mode Tiling & Memory Hierarchy

```mermaid
flowchart LR
    CFG["Latched cfg_kernel_size (K)"] --> M1{"K <= 4 ?"}
    M1 -->|"Yes"| SPLIT["split_mode<br/>Two 4×8 chains · 2 px/cyc<br/>12×16-word split ring"]
    M1 -->|"No"| M2{"K <= 8 ?"}
    M2 -->|"Yes"| MID["mid_mode<br/>Single 8×8 snake · 1 px/cyc<br/>3×64-word zero-gap ring"]
    M2 -->|"No (9..16)"| MULTI["multi_blk<br/>Up to four 8×8 tiles (2×2)<br/>24-bit psum in SRAM"]
```

- **Base (`rtl/sram_subsystem.v`):** `2 × 1 KB` (`sky130_sram_1kbyte_1rw1r_32x256_8`). Bank 0 holds a 16-row rolling image window (zero image re-fetches); Bank 1 unifies kernel (`0..63`) and partial sums / split ring (`64..255`).
- **Overlapped Bonus (`rtl/sram_subsystem_overlapped.v`):** `4 × 1 KB` adds ping-pong image banks, a dedicated ping-pong kernel bank, and a double-buffered partial-sum bank—accepting job `j+1` as soon as job `j`'s input stream finishes.

---

## Specifications

| Parameter / Interface                                   | Specification                                                                |
| ------------------------------------------------------- | ---------------------------------------------------------------------------- |
| **Image Size (`cfg_image_size`, `N`)**                  | `16` to `64` (8-bit unsigned pixels, packed 4/word LSB-first)                |
| **Kernel Size (`cfg_kernel_size`, `K`)**                | `2` to `16` (8-bit unsigned weights, non-flipped 2D convolution)             |
| **Output Rescaling (`cfg_scale` `M`, `cfg_shift` `s`)** | `out = min(round(acc * M / 2^s), 255)` with round-half-up & 24-bit exact MAC |
| **Block Handshake**                                     | `start` / `ready` / `done` (back-to-back jobs without reset)                 |
| **Streaming Interfaces**                                | AXI4-Stream-style `in_valid` / `in_ready` & `out_valid` / `out_ready`        |
| **Target Technology**                                   | SkyWater `sky130A` (`sky130_fd_sc_hd` + `sky130_sram_1kbyte_1rw1r_32x256_8`) |

---

## Physical Signoff & PPA

Evaluated at the grading corner (`nom_tt_025C_1v80`) on `p6` (`N=64, K=3` + `N=64, K=16`):

| Metric                                | Spec §12 Ref |        Base (`ws_base_2sram`) |     Bonus (`ws_overlapped_4sram`) |
| ------------------------------------- | -----------: | ----------------------------: | --------------------------------: |
| **Effective Period (`T_eff`)**        |            — |     `9.0619 ns` (`110.4 MHz`) |     **`8.4143 ns`** (`118.8 MHz`) |
| **Setup / Hold Slack (`nom_tt`)**     |       `>= 0` |   `+4.4381 ns` / `+0.3352 ns` |   **`+4.0857 ns` / `+0.4508 ns`** |
| **6-Corner TT+FF Violations**         |          `0` |          `0` setup / `0` hold |          **`0` setup / `0` hold** |
| **SRAM Macros (Limit: 8 KB)**         |            — |           `2 × 1 KB` (`2 KB`) |               `4 × 1 KB` (`4 KB`) |
| **Total Area (Stdcell + Macro)**      |   `0.95 mm²` |    **`0.9732 mm²`** (`1.02×`) |                      `1.3884 mm²` |
| **`p6` Cycle Count**                  |            — |                      `14,337` |         **`13,732`** (`-606 cyc`) |
| **`p6` Execution Time**               |    `0.80 ms` | `0.1299 ms` (**6.2× faster**) | **`0.1155 ms`** (**6.9× faster**) |
| **Total Power (`max_ff` / `nom_tt`)** |            — |     `12.395 mW` / `10.903 mW` |      **`10.699 mW` / `9.039 mW`** |
| **`p6` Energy (`max_ff` / `nom_tt`)** |    `12.0 µJ` |   `1.610 µJ` (**7.5× lower**) |       **`1.236 µJ` / `1.044 µJ`** |
| **DRC / LVS / XOR / Antenna**         |          `0` |           **`0/0/0/0/0/0/0`** |               **`0/0/0/0/0/0/0`** |

<details>
<summary>View Routed Die Renders (Base 2-SRAM & Bonus 4-SRAM)</summary>

| Base (`1350 × 1160 µm`, 2 SRAMs)            | Overlapped Bonus (`1700 × 1500 µm`, 4 SRAMs)            |
| ------------------------------------------- | ------------------------------------------------------- |
| ![Base Layout](final/render/conv_accel.png) | ![Bonus Layout](final_overlapped/render/conv_accel.png) |

</details>

---

## Quick Start: Open & Run

### 1. Open the Interactive Simulator

```bash
# macOS
open docs/systolic_sim.html
# Linux
xdg-open docs/systolic_sim.html
```

### 2. Prerequisites & PDK Paths

Requires `iverilog` (Icarus Verilog), `python3`, `gtkwave` (optional), and the `sky130A` PDK:

```bash
PDK=$(ls -d ~/.ciel/ciel/sky130/versions/*/sky130A | head -1)
MACROS="$PDK/libs.ref/sky130_sram_macros/verilog/*.v"
CELLS="$PDK/libs.ref/sky130_fd_sc_hd/verilog"
```

### 3. RTL Simulation (`38/38` Suites Passing)

```bash
# Base (2-SRAM)
iverilog -g2005 -Wall -s tb_conv_accel -o sim.vvp -c rtl/files.f tb/tb_conv_accel.v $MACROS
for t in tests/public/*.in tests/hidden/*.in; do vvp -n sim.vvp +test=${t%.in}; done | grep -Ev " (Reading|Writing) "
python3 scripts/check.py tests/public tests/hidden

# Overlapped Bonus (4-SRAM)
iverilog -g2005 -Wall -s tb_conv_accel -o sim_ovl.vvp -c rtl/files_overlapped.f tb/tb_conv_accel.v $MACROS
for t in tests/public/*.in tests/hidden/*.in; do vvp -n sim_ovl.vvp +test=${t%.in}; done | grep -Ev " (Reading|Writing) "
python3 scripts/check.py tests/public tests/hidden
```

### 4. Gate-Level Simulation (`33/33` Base, `36/36` Bonus)

```bash
# Automated GLS runner (auto-detects PDK & patches OpenRAM behavioral model)
bash scripts/gls.sh final/nl/conv_accel.nl.v
bash scripts/gls.sh final_overlapped/nl/conv_accel.nl.v
```

### 5. Custom Tests & Waveforms

```bash
# Generate a custom randomized + stalled test using the Python gold model
python3 model/gold.py make tests/mine/t1 --job N=24,K=7,M=200,s=14,data=ramp --stall-in 30,4 --stall-out 50,8 --seed 5
vvp -n sim.vvp +test=tests/mine/t1 +vcd | grep -Ev " (Reading|Writing) "
python3 scripts/check.py tests/mine/t1
gtkwave tb_conv_accel.vcd
```

### 6. Run RTL-to-GDS (LibreLane 3.0.14)

```bash
librelane config/config.json              # Base (ws_base_2sram)
librelane config/config_overlapped.json   # Bonus (ws_overlapped_4sram)
```

---

## Repository Structure

```text
rtl/                 Core RTL (pe.v, systolic_array.v, sram_subsystem.v, input_aligner.v,
                     pixel_serializer.v, output_rescaler.v, output_packer.v, ctrl_top.v, conv_accel.v)
                     + *_overlapped.v for the 4-SRAM bonus variant
tb/                  tb_conv_accel.v + per-module unit testbenches
model/gold.py        Cycle-exact Python reference model & test generator
tests/               public/ (p1..p6) & hidden/ (h01..h20 corner & stall suites)
config/              LibreLane 3.0.14 configs, pin_order.cfg, and patched SRAM .lib
final/               Base signoff deliverables (GDS, netlist, SPEF, SDF, LIB, metrics.json)
final_overlapped/    Overlapped bonus signoff deliverables
docs/                design.md, layout renders, and interactive systolic_sim.html
scripts/             check.py, gls.sh, and LibreLane sweep scripts
```

---

## References

| #       | Source                                                                                                                                                                    | Role in Design                                                                |
| ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------- |
| **S1**  | V. Dumoulin & F. Visin, _"A guide to convolution arithmetic for deep learning,"_ 2016 ([arXiv:1603.07285](https://arxiv.org/abs/1603.07285))                              | Output dimensions, MAC counts, tiling halo, non-flipped kernel convention     |
| **S2**  | N. P. Jouppi et al., _"In-Datacenter Performance Analysis of a Tensor Processing Unit,"_ ISCA 2017 ([arXiv:1704.04760](https://arxiv.org/abs/1704.04760))                 | Weight-stationary 8-bit systolic MAC array architecture                       |
| **S3**  | H. Genc et al., _"Gemmini: Enabling Systematic Deep-Learning Architecture Evaluation,"_ DAC 2021 ([arXiv:1911.09925](https://arxiv.org/abs/1911.09925))                   | WS vs. OS dataflow trade-offs and neighbour-only PE arrays                    |
| **S4**  | B. Jacob et al., _"Quantization and Training of Neural Networks for Integer-Arithmetic-Only Inference,"_ CVPR 2018 ([arXiv:1712.05877](https://arxiv.org/abs/1712.05877)) | Integer rescaling `min(round(acc * M / 2^s), 255)`, round-half-up, saturation |
| **S5**  | H. T. Kung, _"Why Systolic Architectures?,"_ IEEE Computer, vol. 15, no. 1, 1982                                                                                          | Systolic rules: identical cells, nearest-neighbour links, one hop/cycle       |
| **S6**  | Y.-H. Chen, J. Emer, V. Sze, _"Eyeriss: A Spatial Architecture for Energy-Efficient Dataflow,"_ ISCA 2016                                                                 | Spatial CNN dataflows and data-reuse analysis                                 |
| **S7**  | Arm, _AMBA AXI4-Stream Protocol Specification_ (IHI 0051), §2 ([Docs](https://developer.arm.com/documentation/ihi0051/latest))                                            | `valid`/`ready` streaming handshake semantics                                 |
| **S8**  | AMD, _Vitis HLS User Guide_ (UG1399) ([Docs](https://docs.amd.com/r/2022.2-English/ug1399-vitis-hls/Block-Level-Control-Protocols))                                       | `start`/`ready`/`done` block-level job handshake                              |
| **S9**  | VLSIDA/OpenRAM PR #306 ([GitHub](https://github.com/VLSIDA/OpenRAM/pull/306))                                                                                             | SRAM `.lib` `max_transition` fix (`0.04 → 0.5 ns`) resolving `RSZ-0090`       |
| **S10** | VLSIDA/sky130_sram_macros Issue #4 ([GitHub](https://github.com/VLSIDA/sky130_sram_macros/issues/4))                                                                      | `max_transition` limits on sky130 SRAM `addr`/`wmask` pins                    |
| **S11** | LibreLane 3.0.14 Documentation ([Using Macros](https://github.com/librelane/librelane/blob/3.0.14/docs/source/usage/using_macros.md))                                     | Hard macro integration (`LEF`, `GDS`, `.lib`, PDN power connections)          |

---

## Team

<table align="center">
  <tr>
    <td align="center" width="25%">
      <a href="https://github.com/Ali-Said1">
        <img src="https://github.com/Ali-Said1.png?size=100" width="90" alt="Ali Said"/><br/>
        <sub><b>Ali Said</b></sub>
      </a><br/>
      <sub><code>PE · Serializer · 4-SRAM Bonus</code></sub><br/><br/>
      <sub><code>pe.v</code> (2-stage MAC &amp; row ICG), <code>input_aligner.v</code>, <code>pixel_serializer.v</code>, 4-SRAM ping-pong bonus, RTL &amp; GLS signoff.</sub>
    </td>
    <td align="center" width="25%">
      <a href="https://github.com/seif-a096">
        <img src="https://github.com/seif-a096.png?size=100" width="90" alt="Seif Atef"/><br/>
        <sub><b>Seif Atef</b></sub>
      </a><br/>
      <sub><code>Output Packer · Verification · Docs</code></sub><br/><br/>
      <sub><code>output_packer.v</code> (skid backpressure &amp; <code>done</code> handshake), hidden/stress suites (<code>tests/hidden/</code>), GLS checking, report &amp; docs.</sub>
    </td>
    <td align="center" width="25%">
      <a href="https://github.com/The-Naggar">
        <img src="https://github.com/The-Naggar.png?size=100" width="90" alt="Ahmed Mahmoud El Naggar"/><br/>
        <sub><b>Ahmed Mahmoud El Naggar</b></sub>
      </a><br/>
      <sub><code>SRAM · Physical Design · Closure</code></sub><br/><br/>
      <sub>OpenRAM <code>.lib</code> fix, <code>sram_subsystem.v</code>, top-level integration (<code>conv_accel.v</code>), floorplanning, LibreLane closure, die renders.</sub>
    </td>
    <td align="center" width="25%">
      <a href="https://github.com/Hussein-M-H">
        <img src="https://github.com/Hussein-M-H.png?size=100" width="90" alt="Hussein Mohamed"/><br/>
        <sub><b>Hussein Mohamed</b></sub>
      </a><br/>
      <sub><code>Systolic Array · Rescaler · Control</code></sub><br/><br/>
      <sub><code>systolic_array.v</code> (8×8 snaked grid &amp; unit TB), <code>output_rescaler.v</code> (3-stage round-half-up), <code>ctrl_top.v</code> (3-mode FSM), RTL reviews.</sub>
    </td>
  </tr>
</table>

<div align="center">

<br/>

**Made with all love** ❤️
<sub>CMP28 · CMPG307 VLSI · Cairo University Faculty of Engineering · Fall 2026</sub>

</div>
