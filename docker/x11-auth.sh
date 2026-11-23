#!/usr/bin/env bash
# Prepare X11 access for the container. Runs on the host, before the
# container starts (from run.sh, and from VS Code via initializeCommand).
#
# If the X server uses cookies (Xorg, GNOME's XWayland), copy them into a file
# that compose.yaml mounts into the container. If it doesn't (Hyprland's
# XWayland), the file stays empty and the container connects without auth.
set -euo pipefail

: "${DISPLAY:?DISPLAY is not set; run this from your desktop session}"

XAUTH_DIR="$HOME/.cache/px4-sim-x11"
XAUTH="$XAUTH_DIR/xauth"
mkdir -p "$XAUTH_DIR"
chmod 700 "$XAUTH_DIR"
: > "$XAUTH"
chmod 600 "$XAUTH"
if cookies="$(xauth nlist "$DISPLAY" 2>/dev/null)" && [ -n "$cookies" ]; then
    # ffff = "any host": the cookie is tied to the display, not the hostname.
    printf '%s\n' "$cookies" | sed 's/^..../ffff/' | xauth -f "$XAUTH" nmerge -
fi
