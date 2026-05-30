#!/usr/bin/env bash
set -e

export DISPLAY=${DISPLAY:-:99}
export RESOLUTION=${RESOLUTION:-1920x1080x24}

Xvfb "${DISPLAY}" -screen 0 "${RESOLUTION}" +extension GLX +render -noreset &
XVFB_PID=$!

fluxbox >/tmp/fluxbox.log 2>&1 &
x11vnc -display "${DISPLAY}" -forever -shared -nopw -rfbport 5900 >/tmp/x11vnc.log 2>&1 &
websockify --web=/usr/share/novnc/ 6080 localhost:5900 >/tmp/novnc.log 2>&1 &

trap 'kill ${XVFB_PID} 2>/dev/null || true' EXIT

echo "noVNC is available on http://SERVER_IP:6080/vnc.html"
exec "$@"
