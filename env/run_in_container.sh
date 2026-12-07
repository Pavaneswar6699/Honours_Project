#!/usr/bin/env bash
# Run a project Python node inside the ROS 2 Humble container (uav_px4) and copy its logs back.
#
# Usage (from the host, any directory):
#   env/run_in_container.sh quadrotor/offboard_waypoints.py --scenario experiments/sils/scenarios/quad_square.json
#   env/run_in_container.sh fixedwing/offboard_waypoints_fw.py --scenario experiments/sils/scenarios/fw_rectangle.json --out-dir logs/sils/test
#
# Why: ROS 2 Humble + px4_msgs + MAVROS live only in the container (host is Ubuntu 24.04, no host ROS).
# The project is NOT mounted in the container, so each call:
#   1. replaces /root/honours in the container with a fresh copy of the project code (logs/results not copied),
#   2. runs the script with ROS 2 + the px4_msgs workspace sourced, PYTHONPATH = navigation/ + project root,
#   3. copies the script's --out-dir (default logs/sils) back to the same path on the host,
#   4. exits with the script's exit code (0 = all waypoints reached).
# /root/honours_worlds and /root/honours_models (custom Gazebo files) are outside /root/honours and kept.
set -uo pipefail

CONT=${CONT:-uav_px4}
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
CROOT=/root/honours
WS_SETUP=/root/px4_work/ros2_ws/install/setup.bash

if [ $# -lt 1 ]; then
    echo "usage: $0 <script.py relative to project root> [args...]" >&2
    exit 2
fi
script=$1
shift
if [ ! -f "$ROOT/$script" ]; then
    echo "run_in_container: $ROOT/$script not found" >&2
    exit 2
fi

out_dir=logs/sils
args=("$@")
for ((i = 0; i < ${#args[@]}; i++)); do
    if [ "${args[$i]}" = "--out-dir" ] && [ $((i + 1)) -lt ${#args[@]} ]; then
        out_dir=${args[$((i + 1))]}
    fi
done
case "$out_dir" in
    /*) echo "run_in_container: --out-dir must be relative to the project root" >&2; exit 2 ;;
esac

docker start "$CONT" >/dev/null || { echo "run_in_container: cannot start container $CONT" >&2; exit 3; }

# fresh code copy (tar pipe: no host files are modified)
docker exec "$CONT" bash -c "rm -rf $CROOT && mkdir -p $CROOT" || exit 3
tar -C "$ROOT" \
    --exclude=./logs --exclude=./results --exclude=./.venv --exclude=./.git \
    --exclude=./_recovered_from_uav_px4 --exclude='__pycache__' --exclude=./report \
    -cf - . | docker exec -i "$CONT" tar -C "$CROOT" -xf - || { echo "run_in_container: copy failed" >&2; exit 3; }

docker exec "$CONT" bash -c "
    source /opt/ros/humble/setup.bash
    if [ -f $WS_SETUP ]; then source $WS_SETUP; else echo 'run_in_container: WARNING px4_msgs workspace missing ($WS_SETUP); --link dds will fail' >&2; fi
    cd $CROOT
    export PYTHONPATH=$CROOT/navigation:$CROOT\${PYTHONPATH:+:\$PYTHONPATH}
    export PYTHONUNBUFFERED=1
    exec python3 \"\$@\"" _ "$script" "${args[@]}"
rc=$?

mkdir -p "$ROOT/$out_dir"
if docker exec "$CONT" test -d "$CROOT/$out_dir"; then
    docker cp "$CONT:$CROOT/$out_dir/." "$ROOT/$out_dir/" >/dev/null || echo "run_in_container: copying logs back failed" >&2
else
    echo "run_in_container: no output directory $out_dir produced" >&2
fi
exit $rc
