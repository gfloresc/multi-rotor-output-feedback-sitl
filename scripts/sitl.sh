#!/usr/bin/env bash
# Start/stop the PX4 SITL + Gazebo (headless).
#   sitl.sh start [world] [autostart] [target]   (defaults: blf_world, $BLF_AIRFRAME (4060 = blf_control on
#                                                 the x500, 4061 = x500_blf_tw35 with mocap-like EKF2) and its
#                                                 make target; stock x500: default 4001 gz_x500)
#   sitl.sh stop
# SIM_SPEED=<k> runs k times faster than real time (PX4 follows the Gazebo clock); GUI=1 shows the GUI.
set -u
source "$(dirname "${BASH_SOURCE[0]}")/paths.sh"   # S, ROOT, PX4 (BLF_ROOT exported), AIRFRAME, SIM_TARGET
LOG=$ROOT/logs/sitl_console.log
PIDF=$ROOT/logs/sitl.pgid
TARGET=${4:-$SIM_TARGET}

case "${1:-}" in
start)
	mkdir -p "$(dirname "$LOG")"
	cd "$PX4" || exit 1
	[ "${GUI:-0}" = 1 ] || export HEADLESS=1
	export PX4_GZ_WORLD="${2:-blf_world}"
	export PX4_SYS_AUTOSTART="${3:-$AIRFRAME}"
	# faster than real time (gz real_time_factor); PX4 follows the simulation clock
	export PX4_SIM_SPEED_FACTOR="${SIM_SPEED:-1}"
	# start from the airframe defaults: drop parameters saved by previous runs
	rm -f "$PX4"/build/px4_sitl_default/rootfs/parameters*.bson
	# 'sleep infinity' keeps the pxh shell's stdin open; own session (process group) for stop
	setsid nohup bash -c "sleep infinity | make px4_sitl $TARGET" > "$LOG" 2>&1 < /dev/null &
	echo $! > "$PIDF"
	for _ in $(seq 1 90); do
		if grep -q "Ready for takeoff" "$LOG" 2>/dev/null; then
			echo "SITL ready (world ${PX4_GZ_WORLD}, airframe ${PX4_SYS_AUTOSTART}, target ${TARGET})"
			exit 0
		fi
		if grep -q -E "ERROR \[init\]|gz_bridge failed" "$LOG" 2>/dev/null; then
			echo "SITL failed to start, see $LOG"
			exit 1
		fi
		sleep 2
	done
	echo "timeout waiting for SITL, see $LOG"
	exit 1
	;;
stop)
	if [ -f "$PIDF" ]; then
		PG=$(cat "$PIDF")
		kill -INT -- -"$PG" 2>/dev/null
		sleep 2
		kill -TERM -- -"$PG" 2>/dev/null
		sleep 1
		kill -9 -- -"$PG" 2>/dev/null
		rm -f "$PIDF"
	fi
	# leftovers (patterns anchored at the start of the command line: they never match a shell)
	pkill -9 -f '^[^ ]*px4_sitl_default/bin/px4( |$)' 2>/dev/null
	pkill -9 -f '^(ruby [^ ]*)?gz sim' 2>/dev/null
	echo "SITL stopped"
	;;
*)
	echo "usage: $0 start [world] [autostart] [target] | stop"
	exit 1
	;;
esac
