#!/usr/bin/env bash
# Build and run the C++ tests for the LD2451 firmware helpers.
# Usage: ./run-tests.sh
set -euo pipefail
cd "$(dirname "$0")"

fail=0
for t in ld2451_counter_test ld2451_raw_test rool_upload_test; do
  if ! g++ -std=c++17 -O2 -Wall -Wextra -o "/tmp/$t" "$t.cpp"; then
    echo "FAIL  $t (build)"
    fail=1
    continue
  fi
  if out=$("/tmp/$t"); then
    echo "PASS  $t — $(printf '%s' "$out" | tail -1)"
  else
    echo "FAIL  $t"
    printf '%s\n' "$out"
    fail=1
  fi
done
exit $fail
