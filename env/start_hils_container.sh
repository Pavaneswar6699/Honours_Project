#!/usr/bin/env bash
# Start the HILS container `uav_hils`: a snapshot of uav_px4 (same ROS 2 / MAVROS / PX4 tools) that can see USB serial
# devices, so the flight controller is reachable from inside it WITHOUT adding the host user to group dialout.
#
# Usage (host):  env/start_hils_container.sh          (idempotent; prints the board's serial device if plugged in)
#                env/start_hils_container.sh --remove  (stop and delete uav_hils; the snapshot image is kept)
#
# Why a new container: Docker cannot add devices to an existing container (uav_px4 was created without any).
# The snapshot (`docker commit`, ~3.6 GB extra, once) is also a backup of the working environment.
# /dev is bind-mounted and character devices with major 166 (USB CDC ACM = /dev/ttyACM*) are allowed, so the board
# keeps working after it reboots and re-enumerates (a plain --device would point at the old device node).
set -eu
SRC=uav_px4
IMG=uav_px4_snapshot:2026-12
NAME=uav_hils

if [ "${1:-}" = "--remove" ]; then
    docker rm -f "$NAME" >/dev/null 2>&1 && echo "removed $NAME" || echo "$NAME not present"
    exit 0
fi
if ! docker image inspect "$IMG" >/dev/null 2>&1; then
    echo "creating snapshot image $IMG from $SRC (one-off, a few minutes) ..."
    docker commit -m "HILS snapshot of $SRC" "$SRC" "$IMG" >/dev/null
fi
if ! docker container inspect "$NAME" >/dev/null 2>&1; then
    docker run -d --name "$NAME" --net=host \
        -v "$HOME/px4_work:/root/px4_work" \
        -v /dev:/dev --device-cgroup-rule='c 166:* rmw' \
        -v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY="${DISPLAY:-:0}" \
        "$IMG" sleep infinity >/dev/null
    echo "started $NAME"
else
    docker start "$NAME" >/dev/null
    echo "$NAME running"
fi
dev=$(docker exec "$NAME" bash -c 'ls /dev/serial/by-id/* 2>/dev/null | head -1; ls /dev/ttyACM* 2>/dev/null | head -1' | head -1)
if [ -n "$dev" ]; then echo "board serial device: $dev"; else echo "no board detected (plug it in by USB, then rerun)"; fi
