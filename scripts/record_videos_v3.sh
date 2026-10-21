#!/usr/bin/env bash
# Video set v3: the seven v2 scenarios with the BLF panel flown by the xi-barrier law (airframe 4063). The PX4 panels
# (tuned, default) reuse the v2 recordings (same world, seed and PX4 cascade): their ULogs and frames are linked
# from logs/video/v2. Output: results/videos/v3/<scenario>_comparison.mp4.
set -e
source "$(dirname "${BASH_SOURCE[0]}")/paths.sh"   # S, ROOT, PX4
V2=$ROOT/logs/video/v2; V3=$ROOT/logs/video/v3
mkdir -p "$V3"
for sc in s1 s1_scale03 hover_wind9 hover_gusts helix_wind9 helix_gusts helix_gusts_model; do
	case $sc in hover_gusts | helix_gusts) export BLF_GAMP=9 ;; *) unset BLF_GAMP ;; esac
	VID=v3 "$S/record_videos.sh" $sc blf
	for c in px4t px4d; do
		ln -sfn "$V2/${sc}_$c.ulg" "$V3/${sc}_$c.ulg"
		ln -sfn "$V2/frames_${sc}_$c" "$V3/frames_${sc}_$c"
	done
	case $sc in hover_gusts | helix_gusts) G="--gamp 9" ;; *) G="" ;; esac
	BLF_VIDEO_LOGS=$V3 BLF_VIDEO_OUT=$ROOT/results/videos/v3 python3 "$S/compose_video_v2.py" $sc $G
done
echo "VIDEOS V3 DONE"
