#!/usr/bin/env bash
# sync_unity.sh — Push unity/ scripts to Mac Unity project via rsync/SSH
#
# Usage:
#   ./sync_unity.sh              # one-shot sync
#   ./sync_unity.sh --watch      # continuous sync on file changes

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
LOCAL_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/unity/"
MAC_USER="esvaranarun"
MAC_IP="192.168.64.1"
MAC_DEST="/Users/esvaranarun/Desktop/Unity/Kaboo/My project/Assets/Scripts/SLAM/"

do_sync() {
    rsync -avz --delete \
        "$LOCAL_DIR" \
        "${MAC_USER}@${MAC_IP}:${MAC_DEST}"
    echo "[$(date +%H:%M:%S)] Synced to Mac"
}

if [[ "${1:-}" == "--watch" ]]; then
    echo "Watching unity/ for changes... (Ctrl+C to stop)"
    do_sync
    if command -v inotifywait &>/dev/null; then
        while inotifywait -r -e modify,create,delete "$LOCAL_DIR" 2>/dev/null; do
            do_sync
        done
    else
        echo "inotifywait not found — falling back to 2s polling"
        LAST_HASH=""
        while true; do
            HASH=$(find "$LOCAL_DIR" -type f -exec md5sum {} + 2>/dev/null | sort | md5sum)
            if [[ "$HASH" != "$LAST_HASH" ]]; then
                do_sync
                LAST_HASH="$HASH"
            fi
            sleep 2
        done
    fi
else
    do_sync
fi
