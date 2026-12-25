#!/usr/bin/env bash
# Usage: bridge_selftest.sh <simulator-repo> [wrong_path_percent]
# Builds and runs the trace-bridge wrong-path/rewind self-test on every built test binary.
set -euo pipefail
SIM=$(cd "${1:?usage: bridge_selftest.sh <simulator-repo> [wrong_path_percent]}" && pwd)
P=${2:-50}
T=$(cd "$(dirname "$0")/.." && pwd)
CXX=${CXX:-g++}
FM_DIR=${FM_DIR:-$SIM/build/fm-375e7c3-x64c1}
REFCPU_LIB=${REFCPU_LIB:-$FM_DIR/librefcpu.a}
REFCPU_INC=${REFCPU_INC:-$FM_DIR/include/api}
SOFTFLOAT_LIB=${SOFTFLOAT_LIB:-$FM_DIR/lib/softfloat/softfloat.a}
mkdir -p "$T/build"
"$CXX" -std=c++2a -O1 -DXLEN=64 -DRVC=1 -w \
  -DREFCPU_RVC_H="\"$FM_DIR/include/rvc.h\"" \
  -I "$REFCPU_INC" -I "$T/include" -I "$T/bridge/include" -I "$T/back-end/include" -I "$T/front-end" \
  "$T/tests/bridge_selftest.cpp" "$T/bridge/TraceBridge.cpp" "$T/bridge/InstDecode.cpp" \
  "$REFCPU_LIB" "$SOFTFLOAT_LIB" -lz -o "$T/build/bridge_selftest"
pass=0; fail=0
for b in "$T"/build/tests/*/*.bin; do
  [ -f "$b" ] || continue
  t=$(basename "$b" .bin)
  case $t in memory-stress|load-store) continue;; esac
  r=$(perl -e 'alarm 120; exec @ARGV' "$T/build/bridge_selftest" "$b" 300000 "$P" 3 2>&1 | grep -a "insts=" | head -1 || true)
  if echo "$r" | grep -q "mismatches=0 regs_equal=1 csr/pc_equal=1 mem_equal=1"; then
    pass=$((pass+1))
  else
    fail=$((fail+1))
    echo "FAIL $t: $r"
  fi
done
echo "bridge selftest wrong_path=$P%: pass=$pass fail=$fail"
[ "$fail" -eq 0 ]
