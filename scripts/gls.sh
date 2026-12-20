#!/usr/bin/env bash
# Runs #0 Gate-Level Simulation on the submitted final/nl/conv_accel.nl.v
# (or an explicit run tag / netlist path) across tests/public/ and tests/hidden/.
#
# Usage:
#   ./scripts/gls.sh                             # final/nl/conv_accel.nl.v, public + hidden
#   ./scripts/gls.sh --public                    # public tests only
#   ./scripts/gls.sh --hidden                    # hidden tests only
#   ./scripts/gls.sh finalllllll_13p5_sm6p5_dly5_hm27   # specific run tag
#   JOBS=8 ./scripts/gls.sh                      # parallel vvp workers (default 6)

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

SUITE="all"
TARGET=""
for arg in "$@"; do
  case "$arg" in
    --public) SUITE="public" ;;
    --hidden) SUITE="hidden" ;;
    --all)    SUITE="all" ;;
    *)        TARGET="$arg" ;;
  esac
done

JOBS="${JOBS:-6}"

# 1. Locate netlist (explicit arg -> submitted final/nl -> newest run)
NL=""
TAG=""
if [[ -n "$TARGET" ]]; then
  if [[ -f "$TARGET" ]]; then
    NL="$TARGET"
    TAG="$(basename "$(dirname "$(dirname "$(dirname "$NL")")")")"
  elif [[ -f "config/runs/$TARGET/final/nl/conv_accel.nl.v" ]]; then
    NL="config/runs/$TARGET/final/nl/conv_accel.nl.v"
    TAG="$TARGET"
  elif [[ -f "runs/$TARGET/final/nl/conv_accel.nl.v" ]]; then
    NL="runs/$TARGET/final/nl/conv_accel.nl.v"
    TAG="$TARGET"
  else
    echo "[ERR] Could not find netlist for '$TARGET'" >&2
    exit 1
  fi
elif [[ -f "final/nl/conv_accel.nl.v" ]]; then
  NL="final/nl/conv_accel.nl.v"
  TAG="final"
else
  NL="$(find config/runs runs -maxdepth 4 -path '*/final/nl/conv_accel.nl.v' -type f -printf '%T@ %p\n' 2>/dev/null \
    | sort -nr | head -n 1 | cut -d' ' -f2-)"
  if [[ -z "$NL" ]]; then
    echo "[ERR] No final/nl/conv_accel.nl.v found" >&2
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

# Collect test list
TESTS=()
if [[ "$SUITE" == "all" || "$SUITE" == "public" ]]; then
  for exp in tests/public/p*.exp; do
    [[ -f "$exp" ]] && TESTS+=("$exp")
  done
fi
if [[ "$SUITE" == "all" || "$SUITE" == "hidden" ]]; then
  for exp in tests/hidden/h*.exp; do
    [[ -f "$exp" ]] && TESTS+=("$exp")
  done
fi

echo "================================================================="
echo "[GLS] Run Tag : $TAG"
echo "[GLS] Netlist : $NL"
echo "[GLS] PDK     : $PDK_DIR"
echo "[GLS] Suite   : $SUITE (${#TESTS[@]} tests, jobs=$JOBS)"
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

# 4. Compile once
echo "[GLS] Compiling with iverilog..."
iverilog -g2012 -DFUNCTIONAL -DUNIT_DELAY="#0" \
  -o "$TMP_DIR/gls.vvp" \
  "$PRIM" "$CELLS" "$TMP_DIR/sram_fixed.v" "$NL" tb/tb_conv_accel.v

# 5. Run tests (up to $JOBS in parallel)
run_one_test() {
  local exp="$1"
  local base="${exp%.exp}"
  local group
  group="$(basename "$(dirname "$exp")")"
  local name="${group}_$(basename "$base")"
  local out="$TMP_DIR/${name}.out"
  ln -sf "$REPO_ROOT/$exp" "$TMP_DIR/${name}.exp"

  if vvp -n "$TMP_DIR/gls.vvp" "+test=${base}" "+out=${out}" > "$TMP_DIR/${name}.log" 2>&1; then
    local chk
    chk="$(python3 scripts/check.py "$TMP_DIR/${name}" 2>&1 || true)"
    echo "$chk" > "$TMP_DIR/${name}.res"
    if echo "$chk" | grep -qiE "pass|ok" && ! echo "$chk" | grep -qiE "fail|err"; then
      echo "PASS" > "$TMP_DIR/${name}.status"
    else
      echo "FAIL" > "$TMP_DIR/${name}.status"
    fi
  else
    echo "VVP_FAIL" > "$TMP_DIR/${name}.res"
    tail -n 10 "$TMP_DIR/${name}.log" >> "$TMP_DIR/${name}.res"
    echo "FAIL" > "$TMP_DIR/${name}.status"
  fi
}

active=0
for exp in "${TESTS[@]}"; do
  run_one_test "$exp" &
  active=$((active + 1))
  if [[ "$active" -ge "$JOBS" ]]; then
    wait -n || true
    active=$((active - 1))
  fi
done
wait

# 6. Print ordered summary
PASS=0
TOTAL=0
for exp in "${TESTS[@]}"; do
  group="$(basename "$(dirname "$exp")")"
  base_name="$(basename "${exp%.exp}")"
  name="${group}_${base_name}"
  TOTAL=$((TOTAL + 1))
  st="$(cat "$TMP_DIR/${name}.status" 2>/dev/null || echo FAIL)"
  res="$(cat "$TMP_DIR/${name}.res" 2>/dev/null || echo NO_RESULT)"
  if [[ "$st" == "PASS" ]]; then
    PASS=$((PASS + 1))
    echo "[PASS] ${group}/${base_name}: ${res}"
  else
    echo "[FAIL] ${group}/${base_name}: ${res}"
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
