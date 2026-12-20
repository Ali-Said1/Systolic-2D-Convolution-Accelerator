#!/usr/bin/env bash
# Auto-detects the latest completed LibreLane run (or uses $1 as run tag/netlist path)
# and runs #1 (matching README.md) Gate-Level Simulation across all tests/public/p*.exp.

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

# 1. Locate netlist (explicit arg or newest final/nl/conv_accel.nl.v)
NL=""
TAG=""
if [[ $# -ge 1 ]]; then
  if [[ -f "$1" ]]; then
    NL="$1"
    TAG="$(basename "$(dirname "$(dirname "$(dirname "$NL")")")")"
  elif [[ -f "config/runs/$1/final/nl/conv_accel.nl.v" ]]; then
    NL="config/runs/$1/final/nl/conv_accel.nl.v"
    TAG="$1"
  elif [[ -f "runs/$1/final/nl/conv_accel.nl.v" ]]; then
    NL="runs/$1/final/nl/conv_accel.nl.v"
    TAG="$1"
  else
    echo "[ERR] Could not find netlist for '$1'" >&2
    exit 1
  fi
else
  NL="$(find config/runs runs -maxdepth 4 -path '*/final/nl/conv_accel.nl.v' -type f -printf '%T@ %p\n' 2>/dev/null \
    | sort -nr | head -n 1 | cut -d' ' -f2-)"
  if [[ -z "$NL" ]]; then
    echo "[ERR] No final/nl/conv_accel.nl.v found under config/runs/ or runs/" >&2
    exit 1
  fi
  TAG="$(basename "$(dirname "$(dirname "$(dirname "$NL")")")")"
fi

# 2. Detect Sky130 PDK
detect_pdk() {
  if [[ -n "${PDK_ROOT:-}" && -d "${PDK_ROOT}/sky130A/libs.ref/sky130_fd_sc_hd/verilog" ]]; then
    echo "$PDK_ROOT"; return 0
  fi
  for cand in \
    "$HOME/.ciel/ciel/sky130/versions/"* \
    "$HOME/.volare/volare/sky130/versions/"* \
    "$HOME/.pdk" \
    "/usr/share/pdk"
  do
    if [[ -d "${cand}/sky130A/libs.ref/sky130_fd_sc_hd/verilog" ]]; then
      echo "$cand"; return 0
    fi
  done
  return 1
}

PDK_DIR="$(detect_pdk)" || { echo "[ERR] Sky130 PDK not found. Export PDK_ROOT." >&2; exit 1; }

PRIM="$PDK_DIR/sky130A/libs.ref/sky130_fd_sc_hd/verilog/primitives.v"
CELLS="$PDK_DIR/sky130A/libs.ref/sky130_fd_sc_hd/verilog/sky130_fd_sc_hd.v"
SRAM_V="$PDK_DIR/sky130A/libs.ref/sky130_sram_macros/verilog/sky130_sram_1kbyte_1rw1r_32x256_8.v"

TMP_DIR="$(mktemp -d "/tmp/gls_${TAG}_XXXXXX")"
trap 'rm -rf "$TMP_DIR"' EXIT

echo "================================================================="
echo "[GLS] Run Tag : $TAG"
echo "[GLS] Netlist : $NL"
echo "[GLS] PDK     : $PDK_DIR"
echo "================================================================="

# 3. Patch SRAM behavioral model for iverilog
python3 - "$SRAM_V" "$TMP_DIR/sram_fixed.v" << 'PYSRAM'
import sys
lines = open(sys.argv[1]).readlines()
mem_line = [l for l in lines if "reg [DATA_WIDTH-1:0]" in l and "mem" in l]
if mem_line:
    out, inserted = [], False
    for l in lines:
        if l in mem_line and inserted:
            continue
        out.append(l)
        if not inserted and "addr0_reg;" in l:
            out.append(mem_line[0])
            inserted = True
    open(sys.argv[2], "w").writelines(out)
else:
    open(sys.argv[2], "w").writelines(lines)
PYSRAM

# 4. Compile
echo "[GLS] Compiling with iverilog..."
/usr/bin/iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY="#1" \
  -o "$TMP_DIR/gls.vvp" \
  "$PRIM" "$CELLS" "$TMP_DIR/sram_fixed.v" "$NL" tb/tb_conv_accel.v

# 5. Run all public tests
PASS=0
TOTAL=0
for exp in tests/public/p*.exp; do
  base="${exp%.exp}"
  name="$(basename "$base")"
  out="$TMP_DIR/${name}.out"
  ln -sf "$REPO_ROOT/$exp" "$TMP_DIR/${name}.exp"
  TOTAL=$((TOTAL + 1))

  if vvp -n "$TMP_DIR/gls.vvp" "+test=${base}" "+out=${out}" > "$TMP_DIR/${name}.log" 2>&1; then
    chk="$(python3 scripts/check.py "$TMP_DIR/${name}" 2>&1 || true)"
    echo "[$name] $chk"
    if echo "$chk" | grep -qiE "pass|ok" && ! echo "$chk" | grep -qiE "fail|err"; then
      PASS=$((PASS + 1))
    fi
  else
    echo "[$name] VVP_FAIL (see tail below)"
    tail -n 10 "$TMP_DIR/${name}.log"
  fi
done

echo "================================================================="
if [[ "$PASS" -eq "$TOTAL" && "$TOTAL" -gt 0 ]]; then
  echo "[GLS] RESULT: PASS (${PASS}/${TOTAL})"
  exit 0
else
  echo "[GLS] RESULT: FAIL (${PASS}/${TOTAL})"
  exit 1
fi