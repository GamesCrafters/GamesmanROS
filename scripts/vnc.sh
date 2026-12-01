#!/usr/bin/env bash
# Virtual desktop for RViz, viewed over VNC. Use on macOS, where OpenGL through
# XQuartz tops out at 1.4 and RViz2 cannot create a window.
#
#   On the Mac:   docker compose -f docker/docker-compose.yml run --rm --service-ports --name gm dev
#   In container: source /scripts/vnc.sh
#   On the Mac:   open vnc://localhost:5901    (password: gamesman)
#
# Must be SOURCED, so DISPLAY and the software-GL settings stay in your shell.
# Renders in the container with Mesa llvmpipe (OpenGL 4.5): slow but correct.

export DISPLAY=:1
export LIBGL_ALWAYS_SOFTWARE=1

if ! pgrep -x Xvfb >/dev/null; then
  Xvfb :1 -screen 0 1600x1000x24 >/tmp/xvfb.log 2>&1 &
  sleep 1
  fluxbox >/tmp/fluxbox.log 2>&1 &
  # Port 5900 is published on the Mac as localhost:5901 only. macOS Screen
  # Sharing refuses password-less servers, hence the fixed local password.
  x11vnc -display :1 -forever -shared -rfbport 5900 -passwd gamesman \
         >/tmp/x11vnc.log 2>&1 &
  sleep 1
fi
echo "VNC desktop on :1 — on the Mac run: open vnc://localhost:5901  (password: gamesman)"
