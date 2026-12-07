#!/bin/bash
cd "$(dirname "$0")" || exit 1
PORT=8798
(sleep 1 && open "http://127.0.0.1:${PORT}/") &
python3 -m http.server "${PORT}" --bind 127.0.0.1
