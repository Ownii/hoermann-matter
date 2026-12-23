#!/bin/bash
# Installs a firmware image over Wi-Fi: tools/ota_push.sh <board ip> [image]
set -euo pipefail
image="${2:-$(dirname "$0")/../build/hoermann-matter.bin}"

if [ $# -lt 1 ]; then
    echo "usage: $0 <board ip> [image, default: build/hoermann-matter.bin]" >&2
    exit 2
fi
if [ ! -f "$image" ]; then
    echo "$image not found: run make fw first" >&2
    exit 1
fi
# Expect: the board can refuse before the image is sent. The board itself gives up after 600 s.
curl --fail-with-body --connect-timeout 10 --max-time 630 -H "Expect: 100-continue" \
    --data-binary @"$image" "http://$1/ota"
