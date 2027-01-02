#!/bin/bash
# Mock goaway robot on this PC (Sim2Sim, no real robot): unitree_rl_mjlab's simulator (walled room,
# L1 cloud) on the host, the robot's stack (sim2sim.launch.py, mock motion switcher, auto stand) in
# goaway_build, goaway_ui on :3001. Same endpoints as the Go2: rosbridge :9090, UI + map API :3001,
# robot_agent -> C2 at C2_IP:C2_PORT (app/goaway_ws/bootup.env). Ctrl-C stops everything.
#
# usage: devops/run_mock_robot.sh [extra sim2sim.launch.py args, e.g. c2_bypass:=0]
#   C2 POI photos: fake_camera:=true c2_cameras:=front=/mock_cam/compressed (test image camera)
#   VA=1         also the stand-in video analytics, buttons on :8090 (app/va_mock)
#   MJLAB_PATH   unitree_rl_mjlab checkout (default: next to goaway_ws)
#   SIM_CONFIG   simulator config (default: $MJLAB_PATH/simulate/config_goaway.yaml)
#   CAMERA=0     skip the stand-in front camera (devops/sim_camera.py, for the chat's photos)
#   SIM_PYTHON   python with mujoco, websockets and PIL (default: conda env unitree_rl_mjlab)
#   AUTO_STAND=0 leave HTX in Off, as after a real start with HTX active
#   UI=0         skip goaway_ui
#   HEADLESS=1   no simulator window (needs a display server anyway: uses Xvfb if installed)
set -u
WS=$(cd "$(dirname "$0")/.." && pwd)
MJLAB=${MJLAB_PATH:-$(cd "$WS/.." && pwd)/unitree_rl_mjlab}
SIM_BIN=$MJLAB/simulate/build/unitree_mujoco
SIM_CONFIG=${SIM_CONFIG:-$MJLAB/simulate/config_goaway.yaml}
UI=${UI:-1}
VA=${VA:-0}
CAMERA=${CAMERA:-1}
AUTO_STAND=${AUTO_STAND:-1}
SIM_PYTHON=${SIM_PYTHON:-$HOME/miniconda3/envs/unitree_rl_mjlab/bin/python}
C_WS=/home/htxgrrt/.htxgrrt/app/goaway_ws
LOG=$WS/log/goaway_mock
C_LOG=$C_WS/log/goaway_mock
UI_COMPOSE=$WS/app/goaway_ui/goaway_ui_local_test-compose.yaml
VA_COMPOSE=$WS/app/va_mock/va_mock-compose.yaml
mkdir -p "$LOG"

die() { echo "run_mock_robot: $*" >&2; exit 1; }
[ -x "$SIM_BIN" ] || die "no simulator at $SIM_BIN (build unitree_rl_mjlab/simulate)"
[ -f "$SIM_CONFIG" ] || die "no simulator config $SIM_CONFIG"
docker ps --format '{{.Names}}' | grep -qx goaway_build || die "goaway_build is not running (devops/goaway_ws-devops-compose.yaml)"
pgrep -x unitree_mujoco > /dev/null && die "a simulator is already running"
docker exec goaway_build test -f "$C_LOG/stack.pgid" && \
    docker exec goaway_build bash -c "kill -0 -\$(cat $C_LOG/stack.pgid)" 2>/dev/null && \
    die "a mock stack is already running in goaway_build"

cleanup() {
    trap - EXIT INT TERM
    echo; echo "run_mock_robot: stopping"
    docker exec goaway_build bash -c "
        f=$C_LOG/stack.pgid; [ -f \$f ] || exit 0; g=\$(cat \$f)
        kill -INT -\$g 2>/dev/null
        for i in \$(seq 20); do kill -0 -\$g 2>/dev/null || break; sleep 0.5; done
        kill -KILL -\$g 2>/dev/null; rm -f \$f" 2>/dev/null
    [ -n "${CAMERA_PID:-}" ] && kill "$CAMERA_PID" 2>/dev/null
    [ -n "${SIM_PID:-}" ] && kill -INT "$SIM_PID" 2>/dev/null && sleep 1 && kill -KILL "$SIM_PID" 2>/dev/null
    [ -n "${XVFB_PID:-}" ] && kill "$XVFB_PID" 2>/dev/null
    [ "$UI" = 1 ] && GOAWAY_WS_PATH=$WS docker compose -f "$UI_COMPOSE" down > /dev/null 2>&1
    [ "$VA" = 1 ] && GOAWAY_WS_PATH=$WS GOAWAY_IFACE=lo docker compose -f "$VA_COMPOSE" down > /dev/null 2>&1
    [ -n "${TAIL_PID:-}" ] && kill "$TAIL_PID" 2>/dev/null
    echo "run_mock_robot: logs in $LOG"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if [ "${HEADLESS:-0}" = 1 ]; then
    command -v Xvfb > /dev/null || die "HEADLESS=1 needs Xvfb (sudo apt install xvfb)"
    Xvfb :97 -screen 0 1280x720x24 > /dev/null 2>&1 &
    XVFB_PID=$!
    export DISPLAY=:97
fi

# Simulator: the room and L1 cloud come from SIM_CONFIG
(cd "$MJLAB/simulate" && exec "$SIM_BIN" -c "$SIM_CONFIG") > "$LOG/sim.log" 2>&1 &
SIM_PID=$!
sleep 3
kill -0 "$SIM_PID" 2>/dev/null || { tail -20 "$LOG/sim.log"; die "simulator exited"; }

# Robot stack, in its own process group (cleanup signals the whole group)
docker exec goaway_build bash -c "rm -f $C_LOG/stack.log; mkdir -p $C_LOG"
docker exec -d goaway_build bash -c "
    export GOAWAY_IFACE=lo
    source $C_WS/custom.env > /dev/null 2>&1
    set -a; source $C_WS/app/goaway_ws/bootup.env; set +a
    exec setsid bash -c 'echo \$\$ > $C_LOG/stack.pgid; exec ros2 launch goaway_master sim2sim.launch.py \
        auto_stand:=$([ "$AUTO_STAND" = 1 ] && echo true || echo false) mock_switcher:=htx robot_id:=\$ROBOT_ID c2_bypass:=\${C2_BYPASS:-1} $*' \
        > $C_LOG/stack.log 2>&1"

if [ "$CAMERA" = 1 ]; then
    if [ -x "$SIM_PYTHON" ]; then
        "$SIM_PYTHON" "$WS/devops/sim_camera.py" --config "$SIM_CONFIG" --mjlab "$MJLAB" > "$LOG/camera.log" 2>&1 &
        CAMERA_PID=$!
    else
        echo "run_mock_robot: no python at $SIM_PYTHON, so no front camera (SIM_PYTHON)"
    fi
fi

if [ "$UI" = 1 ]; then
    GOAWAY_WS_PATH=$WS docker compose -f "$UI_COMPOSE" up -d > "$LOG/ui.log" 2>&1 \
        || echo "run_mock_robot: goaway_ui did not start, see $LOG/ui.log"
fi

if [ "$VA" = 1 ]; then
    GOAWAY_WS_PATH=$WS GOAWAY_IFACE=lo docker compose -f "$VA_COMPOSE" up -d > "$LOG/va.log" 2>&1 \
        || echo "run_mock_robot: va_mock did not start, see $LOG/va.log"
fi

if [ "$AUTO_STAND" != 1 ]; then
    echo "run_mock_robot: started, HTX stays in Off (UI http://localhost:3001, in a minute or two)"
    wait "$SIM_PID"
    exit
fi
echo "run_mock_robot: waiting for the robot to stand (emulated build: a minute or two)"
for i in $(seq 240); do
    grep -q "standing on the walk policy" "$LOG/stack.log" 2>/dev/null && break
    grep -q "gave up on\|not in Velocity" "$LOG/stack.log" 2>/dev/null && { echo "run_mock_robot: auto stand failed, see $LOG/stack.log"; break; }
    kill -0 "$SIM_PID" 2>/dev/null || die "simulator exited, see $LOG/sim.log"
    sleep 1
done
grep -q "standing on the walk policy" "$LOG/stack.log" 2>/dev/null && cat <<EOF

  mock robot up ($(grep -E '^ROBOT_ID=' "$WS/app/goaway_ws/bootup.env" | cut -d= -f2), standing on the walk policy)
    UI          http://localhost:3001/?lowstate=/lowstate   (navplan tester: /navplan_tester.html)
    rosbridge   ws://localhost:9090
    logs        $LOG
  Ctrl-C stops the simulator, the stack and the UI.

EOF
tail -n 0 -F "$LOG/stack.log" | grep --line-buffered -iE "error|fatal|refused|gave up|standing|c2_status" &
TAIL_PID=$!
wait "$SIM_PID"
echo "run_mock_robot: simulator closed"
