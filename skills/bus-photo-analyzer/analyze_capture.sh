#!/bin/bash
# Run the bus-photo-analyzer skill on one captured image and write the result
# next to it as <image name>.json, e.g. 20261118_120000_photo_3.png -> 20261118_120000_photo_3.json
#
# Called in the background by receive_photos.m after each photo is saved.
# Usage: analyze_capture.sh /full/path/to/image.png
set -u

img="$1"
dir="$(cd "$(dirname "$img")" && pwd)"
file="$(basename "$img")"
out="$dir/${file%.*}.json"
tmp="$out.tmp"
log="$dir/analyzer.log"
CLAUDE="${CLAUDE_BIN:-$HOME/.local/bin/claude}"

echo "$(date '+%F %T') analyzing $file" >> "$log"

resp="$(cd "$dir" && "$CLAUDE" -p \
    "/bus-photo-analyzer folder_path: $dir image_filename: $file" \
    --allowedTools Read < /dev/null 2>>"$log")"

# Keep only the result object, whatever else was printed
json="$(printf '%s' "$resp" | tr -d '\n' | grep -oE '\{ *"codes" *:[^}]*\}' | tail -1)"
if [ -z "$json" ]; then
    echo "$(date '+%F %T') no JSON in response: $resp" >> "$log"
    json='{"codes": null, "error": "analyzer_failed"}'
fi

echo "$(date '+%F %T') $file -> $json" >> "$log"
# Write then rename so MATLAB never reads a half-written file
printf '%s\n' "$json" > "$tmp" && mv "$tmp" "$out"
