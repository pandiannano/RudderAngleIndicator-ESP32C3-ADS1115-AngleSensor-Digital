#!/bin/sh
# Runs the host-side tests (Linux / macOS / MSYS2 with g++).
set -e
cd "$(dirname "$0")"
OUT=${TMPDIR:-/tmp}

# 1. firmware maths
g++ -std=c++11 -Wall -Wextra -I../RudderAngleIndicator test_logic.cpp -o "$OUT/test_logic"
"$OUT/test_logic"

# 2. the configurator's output parser vs. the firmware's printf formats.
#    First make sure the formats copied into the test still exist in console.cpp.
missing=0
grep -o '^#define FW_[A-Z_]* *"[^"]*\\n"' test_configurator_parse.cpp |
  sed 's/^#define FW_[A-Z_]* *"//; s/\\n"$//; s/^ *//' | while IFS= read -r f; do
  if ! grep -qF -- "$f" ../RudderAngleIndicator/console.cpp; then
    echo "format no longer in console.cpp: $f"; exit 1
  fi
done || missing=1
[ "$missing" = 0 ] || { echo "FAIL: firmware output formats changed - update the configurator"; exit 1; }
g++ -std=c++11 -Wall -Wextra -I../tools/RaiConfigurator test_configurator_parse.cpp -o "$OUT/test_parse"
"$OUT/test_parse"
