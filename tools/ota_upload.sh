#!/usr/bin/env bash
# Upload a firmware build to ExploreLora over Wi-Fi.
#   tools/ota_upload.sh <device-ip> [path/to/explore_lora.bin]
# The key comes from $OTA_KEY (default: the firmware's default key).
set -euo pipefail
IP=${1:?usage: $0 <device-ip> [bin]}
BIN=${2:-build/explore_lora.bin}
KEY=${OTA_KEY:-explorelora-ota}
[ -f "$BIN" ] || { echo "no such file: $BIN (run idf.py build first)" >&2; exit 1; }
echo "Uploading $BIN ($(stat -c %s "$BIN") bytes) to $IP ..."
curl --fail-with-body -sS --max-time 300 \
     -H "X-OTA-Key: $KEY" -H "Content-Type: application/octet-stream" \
     --data-binary @"$BIN" "http://$IP/api/ota"
echo
