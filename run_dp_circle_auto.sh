#!/usr/bin/env bash
set -eo pipefail

ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROUTE_NAME="circle"
ROS_DISTRO="${ROS_DISTRO:-foxy}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"

log() {
    printf '[%s] [INFO] %s\n' "$(date '+%Y-%m-%d %H:%M:%S%z')" "$*"
}

warn() {
    printf '[%s] [WARN] %s\n' "$(date '+%Y-%m-%d %H:%M:%S%z')" "$*" >&2
}

fail() {
    printf '[%s] [ERROR] %s\n' "$(date '+%Y-%m-%d %H:%M:%S%z')" "$*" >&2
    exit 1
}

log "Starting ${ROUTE_NAME} pose-following route launcher (no obstacle avoidance)"
log "Repository: ${ROOT_DIR}"
log "ROS distribution: ${ROS_DISTRO}"
[[ -f "$ROS_SETUP" ]] \
    || fail "ROS setup not found: ${ROS_SETUP}. Install that ROS 2 distribution or set ROS_DISTRO."
if ! source "$ROS_SETUP"; then
    fail "Failed to load ROS environment: ${ROS_SETUP}"
fi
log "Loaded ROS environment from ${ROS_SETUP}"

if [[ -f "$ROOT_DIR/cyclonedds_ws/install/setup.bash" ]]; then
    if ! source "$ROOT_DIR/cyclonedds_ws/install/setup.bash"; then
        fail "Failed to load Unitree workspace: ${ROOT_DIR}/cyclonedds_ws/install/setup.bash"
    fi
    log "Loaded Unitree workspace: ${ROOT_DIR}/cyclonedds_ws/install/setup.bash"
elif [[ -f "$HOME/cyclonedds_ws/install/setup.bash" ]]; then
    if ! source "$HOME/cyclonedds_ws/install/setup.bash"; then
        fail "Failed to load Unitree workspace: ${HOME}/cyclonedds_ws/install/setup.bash"
    fi
    log "Loaded Unitree workspace: ${HOME}/cyclonedds_ws/install/setup.bash"
else
    fail "Unitree ROS 2 workspace setup.bash not found. Build cyclonedds_ws first."
fi

if [[ -f "$ROOT_DIR/.env/bin/activate" ]]; then
    if ! source "$ROOT_DIR/.env/bin/activate"; then
        fail "Failed to activate project virtual environment: ${ROOT_DIR}/.env"
    fi
    log "Activated project virtual environment: ${ROOT_DIR}/.env"
else
    warn "Project virtual environment not found at ${ROOT_DIR}/.env; using the current Python environment."
fi

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [[ -z "${CYCLONEDDS_URI:-}" ]]; then
    if [[ -f "$HOME/cyclonedds_ws/cyclonedds.xml" ]]; then
        export CYCLONEDDS_URI="$HOME/cyclonedds_ws/cyclonedds.xml"
    elif [[ -f "$ROOT_DIR/cyclonedds_ws/src/cyclonedds.xml" ]]; then
        export CYCLONEDDS_URI="$ROOT_DIR/cyclonedds_ws/src/cyclonedds.xml"
    fi
fi

log "ROS middleware: ${RMW_IMPLEMENTATION}"
if [[ -n "${CYCLONEDDS_URI:-}" ]]; then
    log "CycloneDDS configuration is set."
else
    warn "CYCLONEDDS_URI is not set; DDS will use its default interface selection."
fi

for required_command in python ros2 timeout grep ip; do
    command -v "$required_command" >/dev/null 2>&1 \
        || fail "Required command '${required_command}' was not found on PATH."
done
log "Python executable: $(command -v python)"
log "ROS 2 CLI executable: $(command -v ros2)"
cd "$ROOT_DIR"

for required_file in \
    "$ROOT_DIR/tools/udp_controller_client.py" \
    "$ROOT_DIR/tools/udp_controller_server.py" \
    "$ROOT_DIR/dp_route_pose_navigation.py" \
    "$ROOT_DIR/dp_route_navigation.py" \
    "$ROOT_DIR/sport_client.py" \
    "$ROOT_DIR/route_configs/circle.json"; do
    [[ -s "$required_file" ]] || fail "Required file is missing or empty: ${required_file}"
    log "Found required file: ${required_file#$ROOT_DIR/}"
done

log "Checking Python imports required by pose navigation..."
if ! python -c 'import numpy, rclpy; from geometry_msgs.msg import Vector3; from unitree_api.msg import Request; from unitree_go.msg import LowState, SportModeState, WirelessController; print("Python dependencies and Unitree ROS messages imported successfully.")'; then
    fail "Python dependency check failed. Verify the active interpreter and ROS environment."
fi

log "Validating route configuration and command-line overrides before starting the controller..."
if ! python "$ROOT_DIR/dp_route_pose_navigation.py" "$ROUTE_NAME" --check-config "$@"; then
    fail "Circle route configuration is invalid. No controller was started."
fi
for arg in "$@"; do
    if [[ "$arg" == "--check-config" ]]; then
        log "Route configuration validated; check-only requested. No controller was started."
        exit 0
    fi
done

DISCOVERY_TIMEOUT="${ROUTE_TOPIC_DISCOVERY_TIMEOUT:-20}"
[[ "$DISCOVERY_TIMEOUT" =~ ^[0-9]+$ ]] \
    || fail "ROUTE_TOPIC_DISCOVERY_TIMEOUT must be a positive integer (seconds)."
(( DISCOVERY_TIMEOUT > 0 )) \
    || fail "ROUTE_TOPIC_DISCOVERY_TIMEOUT must be greater than zero."
log "Waiting up to ${DISCOVERY_TIMEOUT}s for robot state topics to appear in the ROS graph..."
deadline=$((SECONDS + DISCOVERY_TIMEOUT))
missing_topics="/lf/lowstate /lf/sportmodestate /wirelesscontroller"
while (( SECONDS < deadline )); do
    topic_output="$(timeout 4s ros2 topic list 2>&1)" || {
        warn "Could not query the ROS topic graph yet: ${topic_output//$'\n'/; }"
        sleep 1
        continue
    }
    missing_topics=""
    for required_topic in /lf/lowstate /lf/sportmodestate /wirelesscontroller; do
        if ! grep -Fxq "$required_topic" <<<"$topic_output"; then
            missing_topics="${missing_topics} ${required_topic}"
        fi
    done
    if [[ -z "$missing_topics" ]]; then
        log "Robot state and controller topics discovered."
        break
    fi
    warn "Still waiting for ROS topics:${missing_topics}. Check robot power, remote-controller topic, network, DDS interface, and ROS domain."
    sleep 1
done
[[ -z "$missing_topics" ]] \
    || fail "Required robot/controller topics were not discovered within ${DISCOVERY_TIMEOUT}s. No controller was started."

UDP_CLIENT_PID=""
UDP_SERVER_PID=""
cleanup_started=0
cleanup() {
    local exit_status=$?
    if (( cleanup_started )); then
        return
    fi
    cleanup_started=1
    trap - EXIT INT TERM
    if [[ -n "$UDP_SERVER_PID" ]]; then
        log "Stopping UDP controller sender..."
        kill "$UDP_SERVER_PID" 2>/dev/null || true
        wait "$UDP_SERVER_PID" 2>/dev/null || true
    fi
    if [[ -n "$UDP_CLIENT_PID" ]]; then
        log "Stopping UDP controller receiver..."
        kill "$UDP_CLIENT_PID" 2>/dev/null || true
        wait "$UDP_CLIENT_PID" 2>/dev/null || true
    fi
    log "Launcher cleanup finished (exit status ${exit_status})."
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

log "Starting UDP controller receiver. Its initialization sends one StandDown request."
python tools/udp_controller_client.py &
UDP_CLIENT_PID=$!

sleep 1
if ! kill -0 "$UDP_CLIENT_PID" 2>/dev/null; then
    wait "$UDP_CLIENT_PID" || true
    fail "UDP controller receiver exited during startup. Check UDP port 37021."
fi
log "UDP controller receiver is running (PID ${UDP_CLIENT_PID})."

log "Starting UDP controller sender from /wirelesscontroller..."
python tools/udp_controller_server.py &
UDP_SERVER_PID=$!
sleep 1
if ! kill -0 "$UDP_SERVER_PID" 2>/dev/null; then
    wait "$UDP_SERVER_PID" || true
    fail "UDP controller sender exited during startup. Check /wirelesscontroller and wlan0 broadcast configuration."
fi
log "UDP controller sender is running (PID ${UDP_SERVER_PID})."

log "Launching pose-following route node for circle."
if python "$ROOT_DIR/dp_route_pose_navigation.py" "$ROUTE_NAME" "$@"; then
    log "Python route node exited normally."
else
    route_exit_status=$?
    warn "Python route node exited with status ${route_exit_status}."
    exit "$route_exit_status"
fi
