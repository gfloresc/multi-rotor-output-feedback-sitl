# Common paths of the shell scripts (sourced): the repository root is the parent of scripts/.
#   S     scripts directory
#   ROOT  repository root (logs/, results/ live here); exported as BLF_ROOT for the Gazebo plugins,
#         which resolve relative log paths of the worlds against it
#   PX4   PX4-Autopilot tree: $PX4_DIR if set, else <root>/PX4-Autopilot
S=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(dirname "$S")
PX4=${PX4_DIR:-$ROOT/PX4-Autopilot}
export BLF_ROOT=$ROOT
# project-local Python packages (scipy; pip --target, no venv available without sudo)
export PYTHONPATH=$ROOT/.pydeps${PYTHONPATH:+:$PYTHONPATH}
# airframe of the SITL experiments (env BLF_AIRFRAME): 4060 = x500_blf (thrust-to-weight 1.69, GPS + baro
# + magnetometer EKF2), 4061 = x500_blf_tw35 (thrust-to-weight 3.5, mocap-like external-vision EKF2),
# 4062 = 4061 flown by the PX4 cascade (S2), 4063 = 4061 with the xi-barrier law (journal version)
AIRFRAME=${BLF_AIRFRAME:-4060}
case "$AIRFRAME" in
4061 | 4062 | 4063) SIM_TARGET=gz_x500_blf_tw35 ;;
*) SIM_TARGET=gz_x500_blf ;;
esac
