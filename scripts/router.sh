#!/usr/bin/env bash
# Stock rmw_zenohd router configured with TCP for native ROS 2 Lyrical nodes
# and WebSocket for browser clients speaking CDR via zenoh-ros-web.
set -euo pipefail
TCP_PORT="${ZENOH_ROUTER_PORT:-7491}"
WS_PORT="${ZENOH_ROUTER_WS_PORT:-7492}"
export ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"tcp/127.0.0.1:${TCP_PORT}\",\"ws/127.0.0.1:${WS_PORT}\"]"
exec ros2 run rmw_zenoh_cpp rmw_zenohd
