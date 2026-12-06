#!/bin/bash
# Headless demo: unit tests (C++ + Python bindings), README example, random-transition benchmark.
set -u
N=${BENCH_N:-1000}
SEED=${BENCH_SEED:-0}
rc=0
echo "[demo] === ctest (transition-quasi-static, transition, bezier-symbolic, py-binding_tests) ==="
ctest --test-dir /croc/build --output-on-failure || rc=1
echo "[demo] === README zero-step-capturability example (Python) ==="
python3 /croc/docker/readme_example.py || rc=1
echo "[demo] === Random contact-transition benchmark: CROC vs quasi-static (N=$N) ==="
/croc/build/docker/croc_bench "$N" "$SEED" || rc=1
if [ $rc -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $rc
