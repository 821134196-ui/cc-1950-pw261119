#!/bin/sh
# Compile and run the directed testbenches with iverilog.
# Usage: scripts/run_tests.sh [test ...]   (default: all)
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
IVERILOG=${IVERILOG:-iverilog}
VVP=${VVP:-vvp}
IVFLAGS=${IVFLAGS:-}
OUT=${OUT:-/tmp/arb_build}
mkdir -p "$OUT"

cd "$ROOT" || exit 1

tests=${*:-"wrap all_due jitter same_bank"}
rc=0
for t in $tests; do
    printf '=== %s: compile\n' "$t"
    # shellcheck disable=SC2086
    if ! "$IVERILOG" $IVFLAGS -g2012 -I tb -o "$OUT/$t.out" \
            "tb/tb_$t.sv" rtl/refresh_bank_arbiter.sv > "$OUT/$t.cmp.log" 2>&1; then
        cat "$OUT/$t.cmp.log"
        rc=1
        continue
    fi
    printf '=== %s: run\n' "$t"
    if timeout 300 "$VVP" "$OUT/$t.out" > "$OUT/$t.log" 2>&1; then
        tail -3 "$OUT/$t.log"
    else
        cat "$OUT/$t.log"
        rc=1
    fi
done
exit $rc
