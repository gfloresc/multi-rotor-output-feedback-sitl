#!/usr/bin/env bash
# Parallel PX4 SITL + Gazebo instances (headless), each with its own Gazebo server (GZ_PARTITION),
# working directory (logs, parameters) and MAVLink ports (offboard API: udp 14540 + N).
#   sitl_multi.sh start N    (SIM_SPEED=<k> faster than real time; airframe $BLF_AIRFRAME (default 4060),
#                            world blf_world; BLF_SEED: random seed of the Gazebo server and of the gz_bridge noise;
#                            BLF_SIM_MODEL: Gazebo model instead of the airframe one, e.g. gz_x500_blf_tw35_m130)
#   sitl_multi.sh stop N
#   sitl_multi.sh stopall
set -u
source "$(dirname "${BASH_SOURCE[0]}")/paths.sh"   # S, ROOT, PX4, AIRFRAME, SIM_TARGET
BUILD=$PX4/build/px4_sitl_default
N=${2:-0}
LOG=$ROOT/logs/sitl_$N.log
PIDF=$ROOT/logs/sitl_$N.pgid
WD=$BUILD/rootfs/inst$N

stop_one() {
	local pf=$ROOT/logs/sitl_$1.pgid
	if [ -f "$pf" ]; then
		local pg
		pg=$(cat "$pf")
		kill -INT -- -"$pg" 2>/dev/null
		sleep 1
		kill -9 -- -"$pg" 2>/dev/null
		rm -f "$pf"
	fi
}

case "${1:-}" in
start)
	stop_one "$N"
	mkdir -p "$WD" "$(dirname "$LOG")"
	rm -f "$WD"/parameters*.bson
	# pin each instance (px4 and its gz server) to two physical performance cores (i7-13850HX: CPUs
	# 0-15 = 8 P-cores with HT; 16-27 E-cores): parallel instances then keep the single-instance fidelity
	if [ "$N" -ge 1 ] && [ "$N" -le 4 ]; then CPUS="$(( (N - 1) * 4 ))-$(( (N - 1) * 4 + 3 ))"; else CPUS="16-27"; fi
	# own session: stop kills px4 and its gz server together
	taskset -c "$CPUS" setsid nohup env PX4_SYS_AUTOSTART="${AUTOSTART:-$AIRFRAME}" PX4_SIM_MODEL="${BLF_SIM_MODEL:-$SIM_TARGET}" PX4_GZ_WORLD="${BLF_WORLD:-blf_world}" PX4_GZ_SEED="${BLF_SEED:-}" \
		GZ_PARTITION="blf_$N" GZ_IP=127.0.0.1 HEADLESS=1 PX4_SIM_SPEED_FACTOR="${SIM_SPEED:-1}" \
		"$BUILD/bin/px4" -d -i "$N" -w "$WD" "$BUILD/etc" > "$LOG" 2>&1 < /dev/null &
	echo $! > "$PIDF"
	for _ in $(seq 1 90); do
		if grep -q "Ready for takeoff" "$LOG" 2>/dev/null; then
			echo "SITL $N ready"
			exit 0
		fi
		if grep -q -E "ERROR \[init\]|gz_bridge failed" "$LOG" 2>/dev/null; then
			echo "SITL $N failed to start, see $LOG"
			exit 1
		fi
		sleep 2
	done
	echo "timeout waiting for SITL $N, see $LOG"
	exit 1
	;;
stop)
	stop_one "$N"
	echo "SITL $N stopped"
	;;
stopall)
	for f in "$ROOT"/logs/sitl_*.pgid; do
		[ -e "$f" ] || continue
		n=$(basename "$f" .pgid)
		stop_one "${n#sitl_}"
	done
	echo "all SITL instances stopped"
	;;
*)
	echo "usage: $0 start N | stop N | stopall"
	exit 1
	;;
esac
