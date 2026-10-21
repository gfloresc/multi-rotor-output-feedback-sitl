# Sourced by the SITL batch scripts: run a batch only while the host is free of other heavy jobs (SITL faster than
# real time degrades silently when the host is loaded) and re-fly it when other jobs took more than 6 cores.
#   guarded '<result files to discard on a retry>' <command ...>      (log: logs/sitl_guard.log)
_GS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
GUARD_LOG=${GUARD_LOG:-$_GS/../logs/sitl_guard.log}
GUARD_INVALID=${GUARD_INVALID:-$_GS/../results/invalid_cpu_load}
wait_free() { local _oc; while :; do _oc=$(python3 "$_GS/other_cpu.py" 10); awk -v o="$_oc" 'BEGIN{exit !(o < 3)}' && break; sleep 50; done; }
guarded() {
	local files=$1; shift
	local attempt
	for attempt in 1 2 3 4 5; do
		wait_free
		( while :; do python3 "$_GS/other_cpu.py" 10; sleep 10; done ) > "$GUARD_LOG.cur" 2>/dev/null &
		local mon=$!
		echo "$(date '+%F %T') start [$attempt] $*" >> "$GUARD_LOG"
		"$@"
		kill $mon 2>/dev/null; wait $mon 2>/dev/null || true
		local mx; mx=$(sort -n "$GUARD_LOG.cur" | tail -1)
		echo "$(date '+%F %T') done, other jobs max ${mx:-0} cores" >> "$GUARD_LOG"
		awk -v o="${mx:-0}" 'BEGIN{exit !(o <= 6)}' && return 0
		mkdir -p "$GUARD_INVALID"
		mv $files "$GUARD_INVALID/" 2>/dev/null
		echo "$(date '+%F %T') discarded (other jobs ${mx} cores), retry" >> "$GUARD_LOG"
	done
	return 1
}
