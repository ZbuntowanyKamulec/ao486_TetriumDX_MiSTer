#!/bin/bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# self-modifying code: the idioms of bench/smc.s against the single-stepped run, several bus
# latencies; then random programs (tests/smcgen.py) in lockstep with the model: stores into a line
# during its fill and into a line fetched already, without and with spurious snoops (DMANOISE)
# usage: tests/smc.sh [seeds] [jobs]      (SIM= simulator, SMCD= directory for the programs,
#        NOFPU=1: an SX build, no x87 stores)
cd "$(dirname "$0")/.."
export SIM=${SIM:-build/sim/Vtetrium_core} D=${SMCD:-build/smc}
NS=${1:-12}; JOBS=${2:-$(nproc)}
mkdir -p "$D"
as --32 -o build/smc.o bench/smc.s && objcopy -O binary build/smc.o bench/smc.com
ok=0; n=4
for l in 1 2 4 7; do
  out=$($SIM -b -l $l bench/smc.com | head -1)
  if echo "$out" | grep -qE "MISMATCH|TIMEOUT"; then echo "FAIL l=$l: $out"; else ok=$((ok+1)); fi
done
KINDS="fill line"; [ -n "${NOFPU:-}" ] || KINDS="$KINDS x87"
for k in $KINDS; do for s in $(seq 1 "$NS"); do
  b=$D/$k$s
  python3 -I tests/smcgen.py $k $s > $b.s && as --32 -o $b.o $b.s && objcopy -O binary $b.o $b.com || exit 1
done; done
one() {      # <program> <bus> <noise>
  o=$(DMANOISE=$3 timeout 300 $SIM -k $2 "$D/$1.com" 2>&1 | head -3 | cut -c1-260)
  if echo "$o" | grep -q "LOCK OK"; then echo OK; else echo "FAIL $1 $2 noise=$3: $(echo "$o" | tr '\n' ' ')"; fi
}
export -f one
for k in $KINDS; do for s in $(seq 1 "$NS"); do for b in "-l 1" "-l 3" "-l 6" "-rb"; do for z in 0 11; do echo "$k$s|$b|$z"; done; done; done; done |
  xargs -P "$JOBS" -d '\n' -I{} bash -c 'IFS="|" read -r p b z <<< "{}"; one "$p" "$b" "$z"' > "$D/res.txt"
grep FAIL "$D/res.txt" | head -20
ok=$((ok + $(grep -c '^OK' "$D/res.txt"))); n=$((n + $(wc -l < "$D/res.txt")))
echo "smc runs OK: $ok / $n"
