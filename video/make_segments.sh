#!/bin/bash
# Builds segments/*.mp4 from the simulation clips and the PNG cards/overlays.
# Run make_cards.py first, then this, then rebuild.sh to concatenate.
set -euo pipefail
V="$(cd "$(dirname "$0")" && pwd)"
R="$V/../wheels_sim/results"
S="$V/segments"; P="$V/png"
mkdir -p "$S"
ENC=(-an -c:v libx264 -preset medium -crf 20 -pix_fmt yuv420p -r 25)
OV="overlay=0:0:shortest=1,fps=25,format=yuv420p"

# 01 title card, 4 s
ffmpeg -nostdin -v error -y -loop 1 -t 4 -i "$P/title.png" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/01_title.mp4"

# 02 problem: first frame of the bench run held 4.5 s with a callout
ffmpeg -nostdin -v error -y -i "$R/bench_gemini_sim_clip.mp4" -loop 1 -i "$P/ov_problem.png" -filter_complex \
  "[0:v]trim=end_frame=1,loop=loop=-1:size=1,trim=duration=4.5,setpts=PTS-STARTPTS[b];[b][1:v]$OV" \
  -t 4.5 "${ENC[@]}" "$S/02_problem.mp4"

# 03 Gemini paddles along the bench, no anchors (clip is 4x; 1.55x more = 6.2x)
ffmpeg -nostdin -v error -y -i "$R/bench_gemini_sim_clip.mp4" -loop 1 -i "$P/ov_bench.png" -filter_complex \
  "[0:v]setpts=PTS/1.55[b];[b][1:v]$OV" "${ENC[@]}" "$S/03_bench_gemini.mp4"

# 04 finds its own grasp: nudging 0-18 s at 5x, grip and pull 18 s-end at 1.8x
ffmpeg -nostdin -v error -y -i "$R/servo_grip_sim_clip.mp4" -loop 1 -i "$P/ov_servo_fast.png" -loop 1 -i "$P/ov_servo.png" -filter_complex \
  "[0:v]split[x][y];[x]trim=0:18,setpts=(PTS-STARTPTS)/5[a0];[y]trim=start=18,setpts=(PTS-STARTPTS)/1.8[b0];\
[a0][1:v]overlay=0:0:shortest=1[a];[b0][2:v]overlay=0:0:shortest=1[b];[a][b]concat=n=2:v=1,fps=25,format=yuv420p" \
  "${ENC[@]}" "$S/04_servo_grip.mp4"

# 05 or it grips a table leg: pull 92 mm, push back 99 mm (clip is 2x; 2.35x more = 4.7x)
ffmpeg -nostdin -v error -y -i "$R/leg_grasp_sim_clip.mp4" -loop 1 -i "$P/ov_grasp.png" -filter_complex \
  "[0:v]setpts=PTS/2.35[b];[b][1:v]$OV" "${ENC[@]}" "$S/05_leg_grasp.mp4"

# 06 how it works card, 4.5 s
ffmpeg -nostdin -v error -y -loop 1 -t 4.5 -i "$P/how.png" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/06_how.mp4"

# 07 closing card, 9 s
ffmpeg -nostdin -v error -y -loop 1 -t 9 -i "$P/closing.png" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/07_closing.mp4"

for f in "$S"/*.mp4; do printf '%s %s\n' "$(basename "$f")" "$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f")"; done
