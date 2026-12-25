#!/bin/bash
# esca-visiond with esca-camerad (a GStreamer test source), pretend Vehicle1
# and Guard1 on a private session bus: plugins in worker processes, results,
# FCW from an approaching car, line crossings, a crashing plugin restarted
# alone, rates by level, and pipelines freed when their client leaves.
#   test/integration.sh <vision build dir> <camera build dir>
set -u
BUILD=$(cd "${1:?vision build}" && pwd)
CAM=$(cd "${2:?camera build}" && pwd)
SRC=$(cd "$(dirname "$0")/.." && pwd)
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ] || [ -z "${ESCA_IN_SESSION:-}" ]; then
    ESCA_IN_SESSION=1 exec dbus-run-session -- "$0" "$@"
fi
T=$(mktemp -d)
trap 'kill $(jobs -p) 2>/dev/null; wait 2>/dev/null; rm -rf "$T"' EXIT
pass=0 fail=0
check() { if eval "$2"; then echo "PASS $1"; pass=$((pass + 1)); else echo "FAIL $1"; fail=$((fail + 1)); fi; }
wait_for() { for _ in $(seq ${2:-50}); do eval "$1" && return 0; sleep 0.1; done; return 1; }
mkdir -p "$T/sources"; echo 0 > "$T/level"
echo '{"id": "front", "uri": "test://ball", "width": 320, "height": 240, "fps": 30, "cpu_width": 160, "cpu_height": 120}' > "$T/sources/front.json"
python3 -u "$SRC/test/fake_vehicle.py" "$T/level" > "$T/vehicle.out" 2>&1 &
"$CAM/esca-camerad" --session --sources "$T/sources" --clips "$T/clips" > "$T/camerad.out" 2>&1 &
wait_for 'grep -q "source front live" "$T/camerad.out"' 100
"$BUILD/esca-visiond" --session --plugins "$BUILD" --worker "$BUILD/esca-vision-worker" > "$T/visiond.out" 2>&1 &
V="busctl --user call vn.sparc.esca.Vision1 /vn/sparc/esca/Vision1 vn.sparc.esca.Vision1"
wait_for '$V ListPlugins >/dev/null 2>&1'
mkfifo "$T/in"
python3 -u "$SRC/test/client.py" < "$T/in" > "$T/client.out" 2>&1 &
CLIENT=$!
exec 7> "$T/in"
wait_for 'grep -q ready "$T/client.out"'
say() { echo "$*" >&7; }

check "ListPlugins finds motion and replay" '[[ "$($V ListPlugins)" == *motion*general*replay*any* ]]'
say "create gen front general motion"
check "CreatePipeline returns an id and starts a worker" 'wait_for "grep -q \"created gen p\" \"$T/client.out\"" && pgrep -f "^esca-vision-worker" > /dev/null'
check "the motion plugin sees the moving ball" 'wait_for "grep -q \"results p1 1 motion\" \"$T/client.out\"" 80'
say "create fcw front adas replay {\"file\": \"$SRC/test/approach.json\"}"
check "an approaching car raises FCW with its TTC" 'wait_for "grep -q \"warning p2 fcw\" \"$T/client.out\"" 80'
check "FCW is not raised on every frame (hysteresis)" 'sleep 1.5; [ $(grep -c "warning p2 fcw" "$T/client.out") -le 2 ]'
say "create walk front general replay {\"file\": \"$SRC/test/walk.json\"}"
say "lines walk 0.5 0 0.5 1"
check "a person crossing a line is an Event(cross) and counted" 'wait_for "grep -q \"event p3 cross\" \"$T/client.out\"" 80 && say "stats walk" && wait_for "grep -q \"stats walk.*person\" \"$T/client.out\""'
say "create bad front general replay {\"file\": \"$SRC/test/walk.json\", \"crash_after\": 5}"
check "a crashing plugin restarts alone" 'wait_for "grep -q \"event p4 restart\" \"$T/client.out\"" 80 && n=$(grep -c "results p1" "$T/client.out"); sleep 1; [ $(grep -c "results p1" "$T/client.out") -gt $n ]'
say "stats gen"
check "GetStats has the rate and latencies" 'wait_for "grep -q \"stats gen\" \"$T/client.out\"" && grep "stats gen" "$T/client.out" | python3 -c "import json,sys; s=json.loads(sys.stdin.read().split(\" \",2)[2]); sys.exit(0 if s[\"fps\"]>1 and s[\"allowed_fps\"]==30 else 1)"'
echo 2 > "$T/level"
check "at L2 the general pipeline pauses, ADAS runs at 10 fps" 'sleep 1; say "stats gen"; say "stats fcw"; wait_for "grep \"stats gen\" \"$T/client.out\" | tail -1 | grep -q \"allowed_fps\\\": 0\"" && grep "stats fcw" "$T/client.out" | tail -1 | grep -q "allowed_fps\": 10"'
echo 0 > "$T/level"
check "CreatePipeline refuses a wrong kind or plugin" '[[ "$($V CreatePipeline sssa{sv} front sideways motion 0 2>&1)" == *"adas or general"* ]] && [[ "$($V CreatePipeline sssa{sv} front general nope 0 2>&1)" == *"no plugin"* ]]'
say quit; exec 7>&-; wait $CLIENT
check "the client leaving frees its pipelines and workers" 'wait_for "! pgrep -f "^esca-vision-worker" > /dev/null" 50'

echo "$pass passed, $fail failed"
[ $fail -eq 0 ] || { tail -20 "$T/visiond.out"; tail -20 "$T/client.out"; }
[ $fail -eq 0 ]
