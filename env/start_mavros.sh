#!/usr/bin/env bash
# Start MAVROS (ROS 2 Humble) connected to PX4 SITL's MAVLink offboard/API link, inside container uav_px4.
#
# Usage (host):  env/start_mavros.sh            (re-executes itself in the container)
# run_batch.py feeds this file to `docker exec -i uav_px4 bash -s` and waits for "Got HEARTBEAT, connected"
# in /root/px4_work/mavros.log (= ~/px4_work/mavros.log on the host via the bind mount).
#
# PX4 SITL instance 0 MAVLink "onboard/API" link: PX4 sends to UDP 14540, listens on 14580
#   https://docs.px4.io/v1.15/en/simulation/#default-simulator-mavlink-ports
# fcu_url format and px4.launch: https://github.com/mavlink/mavros/blob/ros2/mavros/README.md
CONT=${CONT:-uav_px4}
if [ ! -f /.dockerenv ]; then
    exec docker exec -i ${FCU_URL:+-e FCU_URL="$FCU_URL"} "$CONT" bash -s -- "$@" < "${BASH_SOURCE[0]}"
fi
FCU_URL=${FCU_URL:-udp://:14540@127.0.0.1:14580}
source /opt/ros/humble/setup.bash
# namespace:=mavros is required: px4.launch (MAVROS 2.17) defaults to namespace "", while px4_links.MavrosLink
# uses /mavros/local_position/pose, /mavros/state, /mavros/setpoint_raw/local, /mavros/cmd/command
# (checked 2026-12-07 with ros2 topic list).
exec ros2 launch mavros px4.launch fcu_url:="$FCU_URL" tgt_system:=1 namespace:=mavros > /root/px4_work/mavros.log 2>&1
