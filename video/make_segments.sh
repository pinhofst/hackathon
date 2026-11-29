#!/bin/bash
# Builds segments/*.mp4 from the simulation clips and the PNG cards/overlays.
# Run make_cards.py first. Then run rebuild.sh to concatenate.
set -euo pipefail
V="$(cd "$(dirname "$0")" && pwd)"
R=/Users/joao/Documents/GitHub/hackathon/wheels_sim/results
S="$V/segments"; P="$V/png"
mkdir -p "$S"
ENC=(-an -c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p -r 25)

# 01 title card, 4 s
ffmpeg -v error -y -loop 1 -t 4 -i "$P/title.png" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/01_title.mp4"

# 02 problem: first frame of the box fetch held 4.5 s with a callout
ffmpeg -v error -y -i "$R/box_fetch_sim_clip.mp4" -loop 1 -i "$P/ov_problem.png" -filter_complex \
  "[0:v]trim=end_frame=1,loop=loop=-1:size=1,trim=duration=4.5,setpts=PTS-STARTPTS[b];[b][1:v]overlay=0:0:shortest=1,fps=25,format=yuv420p" \
  -t 4.5 "${ENC[@]}" "$S/02_problem.mp4"

# 03 the trick: grip a table leg, pull, push back (clip is 2x; 1.25x more = 2.5x)
ffmpeg -v error -y -i "$R/leg_grasp_sim_clip.mp4" -loop 1 -i "$P/ov_grasp.png" -filter_complex \
  "[0:v]setpts=PTS/1.25[b];[b][1:v]overlay=0:0:shortest=1,fps=25,format=yuv420p" "${ENC[@]}" "$S/03_leg_grasp.mp4"

# 04 how it works card, 4 s
ffmpeg -v error -y -loop 1 -t 4 -i "$P/how.png" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/04_how.mp4"

# 05 Gemini fetch on the box (clip is 2x; 1.4x more = 2.8x)
ffmpeg -v error -y -i "$R/box_fetch_sim_clip.mp4" -loop 1 -i "$P/ov_fetch.png" -filter_complex \
  "[0:v]setpts=PTS/1.4[b];[b][1:v]overlay=0:0:shortest=1,fps=25,format=yuv420p" "${ENC[@]}" "$S/05_box_fetch.mp4"

# 06 sideways carry (clip is 5x; 2.4x more = 12x)
ffmpeg -v error -y -i "$R/carry_sim_clip.mp4" -loop 1 -i "$P/ov_carry.png" -filter_complex \
  "[0:v]setpts=PTS/2.4[b];[b][1:v]overlay=0:0:shortest=1,fps=25,format=yuv420p" "${ENC[@]}" "$S/06_carry.mp4"

# 07 closing card, 8 s
ffmpeg -v error -y -loop 1 -t 8 -i "$P/closing.png" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/07_closing.mp4"

for f in "$S"/*.mp4; do printf '%s %s\n' "$(basename "$f")" "$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f")"; done
