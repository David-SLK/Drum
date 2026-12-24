#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
(sleep 1.2 && open "http://127.0.0.1:8765" >/dev/null 2>&1 || true) &
exec python3 mac_hub/server.py "$@"
