#!/usr/bin/env bash
set -eo pipefail

# Container entry point. Starts a lightweight desktop on the virtual X display
# and serves it with noVNC on port 6080, so Gazebo can be viewed in a browser.

openbox &
x11vnc -display "$DISPLAY" -localhost -forever -shared -nopw -rfbport 5900 &
websockify --web /usr/share/novnc 6080 127.0.0.1:5900 &

# An explicit command uses the same desktop for an experiment instead of the stock world.
if (( $# )); then
    exec "$@"
fi

exec ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py \
    "world:=${TB4_WORLD:-maze}" "rviz:=false"
