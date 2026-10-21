#!/usr/bin/env bash
# Build the host simulator with the controller sources of the PX4 module (same BlfCore.cpp).
set -e
source "$(dirname "${BASH_SOURCE[0]}")/../scripts/paths.sh"
M=$PX4/src/modules/blf_control
g++ -O2 -std=c++17 -Wall -Wextra -Wno-unused-parameter -I"$ROOT/sim_host/stub" -I"$PX4/src/lib/matrix" -I"$M" \
	"$ROOT/sim_host/blf_sim.cpp" "$M/BlfCore.cpp" -o "$ROOT/sim_host/blf_sim"
echo "built $ROOT/sim_host/blf_sim"
