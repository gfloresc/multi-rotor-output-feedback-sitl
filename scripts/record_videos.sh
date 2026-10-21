#!/usr/bin/env bash
# Record the camera frames of the video runs (world blf_world_video from make_video_world.py, Gazebo server with
# offscreen rendering on the GPU, real time, SITL instance 1).
#   [VID=v1|v2|v3] [BLF_GAMP=A] [BLF_WSPD=W] record_videos.sh <scenario of video_flight.py> [controllers]
#   controllers: blf, px4 (= px4t, PX4 tuned), px4d (PX4 default); default: v1 "blf px4", v2/v3 "blf px4t px4d"
#   blf: airframe 4061 (law of the conference paper) in v1/v2, 4063 (xi-barrier law of the journal version) in v3
#   BLF_GAMP/BLF_WSPD: gust amplitude and mean wind of the gust scenarios [m/s] (default 3 and 6)
# Output: logs/video[/v2]/<scenario>_<ctrl>.ulg and .../frames_<scenario>_<ctrl>/ (JPEG + frames.csv, simulation time)
set -e
source "$(dirname "${BASH_SOURCE[0]}")/paths.sh"   # S, ROOT, PX4
VID=${VID:-v1}
if [ "$VID" = v1 ]; then OUT=$ROOT/logs/video; DEF="blf px4"; else OUT=$ROOT/logs/video/$VID; DEF="blf px4t px4d"; fi
SC=${1:?scenario}; shift
# model-error video: the Gazebo vehicle has mass x1.3 and inertia x1.2 (make_model_variants.py); controllers nominal
if [ "$SC" = helix_gusts_model ]; then export BLF_SIM_MODEL=${BLF_SIM_MODEL:-gz_x500_blf_tw35_m130j120}; fi
CTRLS=${*:-$DEF}
mkdir -p "$OUT"
# shellcheck disable=SC1091
source "$S/gpu_env.sh"
python3 "$S/make_video_world.py" "$VID" > /dev/null
for c in $CTRLS; do
	case $c in blf) [ "$VID" = v3 ] && AF=4063 || AF=4061 ;; px4|px4t|px4d) AF=4062 ;; *) echo "unknown controller $c"; exit 1 ;; esac
	"$S/sitl_multi.sh" stop 1 > /dev/null
	( source "$PX4/build/px4_sitl_default/rootfs/gz_env.sh" && GZ_PARTITION=blf_1 GZ_IP=127.0.0.1 setsid nohup env -u DISPLAY \
		gz sim -s -r --headless-rendering --seed 70001 "$PX4/Tools/simulation/gz/worlds/blf_world_video.sdf" \
		> "$OUT/gz_${SC}_$c.log" 2>&1 < /dev/null & )
	sleep 6
	BLF_AIRFRAME=$AF BLF_WORLD=blf_world_video SIM_SPEED=1 BLF_SEED=70001 "$S/sitl_multi.sh" start 1
	rm -rf "$OUT/frames_${SC}_$c"
	GZ_PARTITION=blf_1 GZ_IP=127.0.0.1 python3 "$S/record_camera.py" "$OUT/frames_${SC}_$c" &
	REC=$!
	python3 "$S/video_flight.py" "$SC" "$c" "${SC}_$c" "$OUT"
	kill -TERM $REC; wait $REC || true
	"$S/sitl_multi.sh" stop 1 > /dev/null
	pkill -f "gz sim -s -r --headless-rendering" || true
	sleep 3
	pkill -9 -f "gz sim -s -r --headless-rendering" || true
	echo "$SC $c: $(($(wc -l < "$OUT/frames_${SC}_$c/frames.csv") - 1)) frames"
done
