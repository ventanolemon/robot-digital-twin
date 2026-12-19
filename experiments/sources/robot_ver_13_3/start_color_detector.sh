#!/bin/sh
# Просмотр результатов уже запущенного robot_main --stream.
set -eu
url="${ROBOT_STREAM_URL:-http://127.0.0.1:8000}/vision.json"
while curl --fail --silent --show-error --max-time 3 "$url"; do
    echo
    sleep 0.5
done
exit 1
