#!/bin/bash
# soak.sh <name> <max minutes> [wind table minutes] [wrap true|false] : one MATLAB desktop on the real display flies tools/dev/soak_flight.m, under the shared lock and a memory cap.
# Evidence goes to ~/.cache/uav-soak/<name>/: flight.csv, matlab.log, run.log (exit code, peak memory, oom kills), crash dumps, screenshots.
[[ $1 =~ ^[A-Za-z0-9._-]+$ && ${2:-12} =~ ^[0-9]+$ && ${3:-0} =~ ^[0-9]+$ && ${4:-false} =~ ^(true|false)$ ]] || { echo "usage: soak.sh <name> [minutes] [table minutes] [true|false]"; exit 2; }
name=$1; mins=${2:-12}; table=${3:-0}; wrap=${4:-false}; root=$(cd "$(dirname "$0")/../.." && pwd); R=$HOME/.cache/uav-soak/$name
mkdir -p "$R/shots"
exec 8>>/tmp/uav-matlab-slot1.lock || exit 1; echo "$(date +%T) waiting for the lock" > "$R/run.log"; flock 8 || exit 1      # blocking
while pgrep -f "glnxa64/MATLAB" >/dev/null; do sleep 5; done                                              # never next to another MATLAB
echo "$(date +%T) lock taken" >> "$R/run.log"
export DISPLAY=${DISPLAY:-:0}; cd "$root" || exit 9
touch "$R/start.stamp"; u=soak-$name-$$
( while sleep 30; do python3 "$root/tools/dev/soak_shot.py" "$R/shots" "t$(date +%H%M%S)" $(pgrep -f "glnxa64/MATLAB") >/dev/null 2>&1; done ) 8>&- &
shots=$!
trap 'kill $shots 2>/dev/null; systemctl --user stop $u.scope 2>/dev/null' INT TERM
CODE="addpath('$root/tools/dev'); try, soak_flight('$R/flight.csv', $mins, 5, $table, $wrap); catch e, disp(getReport(e)); exit(1); end; exit"
echo "$CODE" >> "$R/run.log"
systemd-run --user --scope -q --unit=$u -p MemoryMax=9G -p MemorySwapMax=1G -p OOMPolicy=kill bash -c '
timeout -k 30 $(( $2 + 10 ))m matlab -desktop -logfile "$3/matlab.log" -prefersoftwareopengl -r "$1"
c=$?; cg=/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)
echo "EXIT $c peak_MB $(( $(cat $cg/memory.peak)/1048576 )) $(awk "/^oom_kill /{print \"oom_kill\",\$2}" $cg/memory.events) $(git rev-parse --short HEAD) $(date +%T)"; exit $c' x "$CODE" "$mins" "$R" >> "$R/run.log" 2>&1 8>&-
c=$?
python3 "$root/tools/dev/soak_shot.py" "$R/shots" "after_exit" ANY >> "$R/run.log" 2>&1
kill $shots 2>/dev/null; systemctl --user stop $u.scope 2>/dev/null
find "$HOME" -maxdepth 1 -name 'matlab_crash_dump*' -newer "$R/start.stamp" -exec cp {} "$R/" \;
[ $c -eq 137 ] && echo "exit 137: the scope was killed with SIGKILL, probably by the 9 GB cap (OOMPolicy=kill kills the reporter too); check: journalctl --user -b | grep -i oom" >> "$R/run.log"
ls "$root"/models/*.autosave >> "$R/run.log" 2>&1; (cd "$root" && echo "git status of the worktree after the run:" && git status --short) >> "$R/run.log" 2>&1
echo "$(date +%T) done, exit $c" >> "$R/run.log"; exit $c
