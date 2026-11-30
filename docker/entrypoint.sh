#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/xlerobot_ws/install/setup.bash
# A development volume can contain a copied native build with host-only paths.
# Only source a usable container overlay, without replaying its parent chain.
if [[ -f /workspace/xlerobot/install/local_setup.bash ]]; then
    source /workspace/xlerobot/install/local_setup.bash
fi
# Use the bind-mounted source so edits apply without rebuilding the image.
if [[ -d /workspace/xlerobot/src/xlerobot_sim ]]; then
    export PYTHONPATH="/workspace/xlerobot/src/xlerobot_sim:$PYTHONPATH"
fi
mkdir -p /var/lib/xlerobot/maps
if [[ "${XLEROBOT_CONTAINER_VIEWER:-false}" == true &&
      "${1:-}" == ros2 && "${2:-}" == launch && "${3:-}" == xlerobot_sim ]]; then
    # The host window belongs to this container. Remove the previous model
    # before the viewer waits for the new session's atomic MJB publication.
    rm -f /run/xlerobot/scene.mjb /run/xlerobot/model.json
    python -m xlerobot_viewer --runtime /run/xlerobot --host 127.0.0.1 \
        --port 8765 --timeout 60 &
fi
exec "$@"
