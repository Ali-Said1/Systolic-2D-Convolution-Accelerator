# Course Project: Starter Kit

Convolution accelerator, CMPG307 VLSI, Fall 2026. The specification is the project handout.

## Contents

| Path | Content |
|---|---|
| `rtl/conv_accel.v` | Interface stub: the top module with its exact ports |
| `rtl/files.f` | File list: one RTL file per line, relative to the repository root, in compile order |
| `tb/tb_conv_accel.v` | Icarus testbench: runs the jobs of one test back to back, records every output word and the cycles of each job |
| `model/gold.py` | Gold model: the exact output of any job; writes new tests |
| `tests/public/` | Public tests: `<name>.in` (jobs and stalls, read by the testbench) and `<name>.exp` (expected outputs) |
| `scripts/check.py` | Compares the recorded outputs with the expected ones; pass or fail per job and per test |

The kit files are copied into the team repository with the same paths. Every command below
is run from the repository root, on the course machine (Course Guide: Tool Setup).

## Paths

```bash
PDK=$(ls -d ~/.ciel/ciel/sky130/versions/*/sky130A | head -1)
MACROS="$PDK/libs.ref/sky130_sram_macros/verilog/*.v"       # SRAM macro models
CELLS="$PDK/libs.ref/sky130_fd_sc_hd/verilog"                # standard-cell models
```

## RTL Simulation

```bash
iverilog -g2005 -s tb_conv_accel -o sim.vvp -c rtl/files.f tb/tb_conv_accel.v $MACROS
vvp -n sim.vvp +test=tests/public/p1 | grep -Ev " (Reading|Writing) "         # one test
for t in tests/public/*.in; do vvp -n sim.vvp +test=${t%.in}; done | grep -Ev " (Reading|Writing) "
python3 scripts/check.py tests/public
```

- `+test=<path>` reads `<path>.in` and writes `<path>.out`.
- The SRAM macro models print a line for every read and write; `grep -Ev` hides those lines.
- `+vcd` also writes `tb_conv_accel.vcd` (waveforms, for GTKWave).
- `+out=<file>` writes the recorded outputs to another file.

## Gate-Level Simulation

The netlist of the submitted run, `final/nl/conv_accel.nl.v`, with the same testbench and tests:

```bash
iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY=#1 -s tb_conv_accel -o gls.vvp \
  tb/tb_conv_accel.v final/nl/conv_accel.nl.v \
  $CELLS/primitives.v $CELLS/sky130_fd_sc_hd.v $MACROS
for t in tests/public/*.in; do vvp -n gls.vvp +test=${t%.in}; done | grep -Ev " (Reading|Writing) "
python3 scripts/check.py tests/public
```

## Checking

```bash
python3 scripts/check.py tests/public                  # every test in a folder
python3 scripts/check.py tests/public/p1 tests/mine/t1   # chosen tests
```

- A job passes when every output word matches and its `done` comes after its last word.
- A test passes when every job passes and the testbench reported no interface error.
- The cycles of a job are counted from its acceptance to its `done`.

## New Tests

```bash
python3 model/gold.py make tests/mine/t1 --job N=20,K=5,M=77,s=9 --job N=16,K=2,M=1,s=0
python3 model/gold.py make tests/mine/t2 --job N=24,K=7,M=200,s=14,data=ramp \
  --stall-in 30,4 --stall-out 50,8 --seed 5
python3 model/gold.py --help
```

- Each `--job` adds one job; the jobs run back to back in the given order.
- Job fields: `N`, `K`, `M`, `s`; `data` = `random` (0 to 255), `small` (0 to 7), `ones`, `max` or `ramp`; `seed` for the data.
- `--stall-in P,L`: before each input word, with probability P %, `in_valid` is 0 for 1 to L cycles.
- `--stall-out P,L`: on each cycle, with probability P %, `out_ready` is 0 for 1 to L cycles.
- `--start-delay D`: `start` of each job is raised 0 to D cycles late.
- Any kernel and image can be written from Python with `gold.write_test()` (see `model/gold.py`).

## Testbench Behaviour

- One reset at power-up; the jobs of a test then run back to back without reset.
- Every input changes between clock edges. `start` of the next job is raised once the input
  words of the current job are sent, and is held until the job is accepted.
- After a job is accepted, the configuration inputs change to unrelated values. While
  `in_valid` is 0, `in_data` carries unrelated values.
- Interface errors written to `<test>.out`: outputs not 0 during reset, `out_valid` lowered or
  `out_data` changed before the transfer, `done` before the last word or longer than one
  cycle, words or `done` with no job running.
- A test stops after 1,000,000 cycles without any activity; its unfinished jobs fail.
