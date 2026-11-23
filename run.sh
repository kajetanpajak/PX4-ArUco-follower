#!/usr/bin/env bash
# Start the sim container (building the image on first run) and open a shell
# in it. Run again from another terminal to get another shell in the same
# container. Shares the container with VS Code Dev Containers.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

./docker/x11-auth.sh

# Only start the container if it isn't running, so a container opened by
# VS Code (which may differ slightly from plain compose) is reused, not
# recreated. After changing compose.yaml or the Dockerfile, run
# `docker compose down` first so the change gets picked up.
if [ -z "$(docker compose ps --status running --quiet sim)" ]; then
    docker compose up -d
fi
exec docker compose exec sim bash
