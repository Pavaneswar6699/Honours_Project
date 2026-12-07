#!/usr/bin/env bash
# Start PX4 v1.15.4 SITL + Gazebo (gz) + Micro XRCE-DDS Agent inside container uav_px4.
#
# Usage (host, any directory; re-executes itself inside the container):
#   env/start_sitl.sh gz_x500                       quadrotor (airframe 4001)
#   env/start_sitl.sh gz_rc_cessna                  fixed-wing (airframe 4003)
#   env/start_sitl.sh sihsim_quadx | sihsim_airplane   PX4 SIH, no Gazebo (airframes 10040 / 10041)
#   HEADLESS=0 env/start_sitl.sh gz_x500            with the Gazebo GUI (needs X: xhost +local:root on the host)
# Optional environment (run_batch.py passes these with docker exec -e):
#   WORLD_FILE=/root/honours_worlds/<x>.sdf   start Gazebo on this world first (e.g. PX4 default.sdf + <wind>);
#                                             PX4 then attaches to the running world (px4-rc.simulator: "gazebo
#                                             already running world") and spawns the vehicle into it.
#   MODELS_DIR=/root/honours_models/<batch>   prepended to GZ_SIM_RESOURCE_PATH so model://x500_base etc.
#                                             resolve to the noise-scaled copies (experiments/sils/noise_models.py)
# Logs (bind mount, also visible on the host under ~/px4_work/):
#   /root/px4_work/px4_sitl_<target>.log   PX4 console; ready when it contains "Startup script returned successfully"
#   /root/px4_work/xrce_agent.log          MicroXRCEAgent (UDP 8888; PX4 uxrce_dds_client connects to it)
#   /root/px4_work/gz_server.log           only with WORLD_FILE
# Stop: run_batch.py's stop_sitl(), or  docker exec uav_px4 pkill -x px4  (also kill gz / MicroXRCEAgent / sleep).
#
# References: PX4 v1.15 Gazebo simulation  https://docs.px4.io/v1.15/en/sim_gazebo_gz/
#             PX4 v1.15 ROS 2 / uXRCE-DDS     https://docs.px4.io/v1.15/en/ros2/user_guide.html
CONT=${CONT:-uav_px4}
if [ ! -f /.dockerenv ]; then
    env_args=()
    for v in WORLD_FILE MODELS_DIR HEADLESS; do
        [ -n "${!v:-}" ] && env_args+=(-e "$v=${!v}")
    done
    docker start "$CONT" >/dev/null || exit 3
    exec docker exec -i "${env_args[@]}" "$CONT" bash -s -- "$@" < "${BASH_SOURCE[0]}"
fi

set -u
TARGET=${1:-gz_x500}
PX4_DIR=/root/px4_work/PX4-Autopilot
LOG=/root/px4_work/px4_sitl_${TARGET}.log
case "$TARGET" in
    gz_x500|gz_rc_cessna|gz_standard_vtol|gz_x500_depth) ;;
    sihsim_quadx|sihsim_airplane)  # PX4 SIH: dynamics inside PX4, no Gazebo (same model as SIH on the HILS board)
        if [ -n "${WORLD_FILE:-}${MODELS_DIR:-}" ]; then echo "start_sitl: WORLD_FILE/MODELS_DIR are Gazebo-only" >&2; exit 2; fi ;;
    *) echo "start_sitl: unsupported target '$TARGET'" >&2; exit 2 ;;
esac
if [ ! -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ]; then
    echo "start_sitl: PX4 SITL not built ($PX4_DIR/build/px4_sitl_default); run: cd $PX4_DIR && make px4_sitl" >&2
    exit 2
fi

if [ "${HEADLESS:-1}" = "0" ]; then
    unset HEADLESS
    export DISPLAY=${DISPLAY:-:0}
else
    export HEADLESS=1
fi

rm -f "$LOG"
MicroXRCEAgent udp4 -p 8888 > /root/px4_work/xrce_agent.log 2>&1 &

if [ -n "${WORLD_FILE:-}" ]; then
    [ -f "$WORLD_FILE" ] || { echo "start_sitl: WORLD_FILE $WORLD_FILE not found" >&2; exit 2; }
    export GZ_SIM_RESOURCE_PATH="${MODELS_DIR:+$MODELS_DIR:}$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds"
    gz sim --verbose=1 -r -s "$WORLD_FILE" > /root/px4_work/gz_server.log 2>&1 &
    world=$(sed -n 's/.*<world name="\([^"]*\)".*/\1/p' "$WORLD_FILE" | head -1)
    for _ in $(seq 1 60); do
        gz topic -l 2>/dev/null | grep -q "^/world/${world}/clock" && break
        sleep 1
    done
    gz topic -l 2>/dev/null | grep -q "^/world/${world}/clock" ||
        { echo "start_sitl: Gazebo world '$world' did not come up; see /root/px4_work/gz_server.log" >&2; exit 4; }
    [ -z "${HEADLESS:-}" ] && gz sim -g > /dev/null 2>&1 &
    export PX4_GZ_WORLD=$world
elif [ -n "${MODELS_DIR:-}" ]; then
    echo "start_sitl: MODELS_DIR needs WORLD_FILE (models are resolved by the Gazebo server we start)" >&2
    exit 2
fi

cd "$PX4_DIR"
# PX4's posix shell reads stdin; 'sleep infinity |' keeps it open and empty (stdin here is this script)
sleep infinity | make px4_sitl "$TARGET" > "$LOG" 2>&1
