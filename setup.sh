#!/usr/bin/env bash
# Clone PX4 v1.17.0 into PX4-Autopilot/ at the root of this repository, where the scripts look for it, apply the patch
# with the blf_control module, get the submodules (the patch points Tools/simulation/gz to the Gazebo models of this
# work) and build the SITL target.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
PATCH="$PWD/px4/px4_v1.17.0_blf_control.patch"
if [ ! -d PX4-Autopilot ]; then
	git clone --branch v1.17.0 https://github.com/PX4/PX4-Autopilot.git PX4-Autopilot
fi
cd PX4-Autopilot
if [ ! -d src/modules/blf_control ]; then
	git apply --index "$PATCH"
fi
git submodule sync --recursive
git submodule update --init --recursive
make px4_sitl_default
