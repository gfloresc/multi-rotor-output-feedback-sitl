#!/usr/bin/env bash
# Clone the PX4 fork (branch blf-output-feedback, based on PX4 v1.17.0, with the Gazebo models submodule) into
# PX4-Autopilot/ at the root of this repository, where the scripts look for it, and build the SITL target. The forks are private: the
# GitHub account must have access (e.g. gh auth login).
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
if [ ! -d PX4-Autopilot ]; then
	git clone --branch blf-output-feedback --recurse-submodules https://github.com/gfloresc/PX4-Autopilot.git PX4-Autopilot
fi
cd PX4-Autopilot
make px4_sitl_default
