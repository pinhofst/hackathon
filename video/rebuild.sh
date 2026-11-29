#!/bin/bash
# Rebuild draft_video.mp4 from the files listed in segments/segments.txt.
# Every segment is normalised (1280x720 letterboxed, 25 fps, yuv420p, no audio) so a
# real-footage clip can be dropped in. Usage: bash rebuild.sh
set -euo pipefail
V="$(cd "$(dirname "$0")" && pwd)"
S="$V/segments"; T="$V/.norm"
rm -rf "$T"; mkdir -p "$T"; : > "$T/list.txt"
i=0
grep -v '^#' "$S/segments.txt" | grep -v '^[[:space:]]*$' | while IFS='|' read -r file _rest; do
  file="$(echo "$file" | xargs)"; i=$((i+1)); out="$T/$(printf '%02d' $i).mp4"
  ffmpeg -nostdin -v error -y -i "$S/$file" -an \
    -vf "scale=1280:720:force_original_aspect_ratio=decrease,pad=1280:720:(ow-iw)/2:(oh-ih)/2,setsar=1,fps=25,format=yuv420p" \
    -c:v libx264 -preset medium -crf 20 "$out"
  echo "file '$out'" >> "$T/list.txt"
done
ffmpeg -v error -y -f concat -safe 0 -i "$T/list.txt" -c copy -movflags +faststart "$V/draft_video.mp4"
rm -rf "$T"
ffprobe -v error -show_entries format=duration:stream=width,height,codec_name,pix_fmt -of default=nw=1 "$V/draft_video.mp4"
