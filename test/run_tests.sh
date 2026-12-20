#!/bin/sh
# Runs the host-side tests (Linux / macOS / Windows with MSYS2 or WSL).
set -e
cd "$(dirname "$0")"
OUT=${TMPDIR:-/tmp}

# 1. firmware maths (rai_logic.h)
g++ -std=c++11 -Wall -Wextra -I../RudderAngleIndicator test_logic.cpp -o "$OUT/test_logic"
"$OUT/test_logic"

# 2. RAI Config tool: protocol parser + command builders, and a check that the
#    firmware's console output formats have not changed underneath it
python3 -m pytest -q test_rai_protocol.py
