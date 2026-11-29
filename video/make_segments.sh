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

card() { # png seconds out
  ffmpeg -nostdin -v error -y -loop 1 -t "$2" -i "$P/$1" -vf "fps=25,format=yuv420p" "${ENC[@]}" "$S/$3"
}
speed() { # clip factor overlay out
  ffmpeg -nostdin -v error -y -i "$R/$1" -loop 1 -i "$P/$3" -filter_complex \
    "[0:v]setpts=PTS/$2[b];[b][1:v]$OV" "${ENC[@]}" "$S/$4"
}

card title.png 3.5 01_title.mp4

# 02 problem: first frame of the bench run held 3.5 s with a callout
ffmpeg -nostdin -v error -y -i "$R/bench_gemini_sim_clip.mp4" -loop 1 -i "$P/ov_problem.png" -filter_complex \
  "[0:v]trim=end_frame=1,loop=loop=-1:size=1,trim=duration=3.5,setpts=PTS-STARTPTS[b];[b][1:v]$OV" \
  -t 3.5 "${ENC[@]}" "$S/02_problem.mp4"

speed bench_gemini_sim_clip.mp4 2.3 ov_bench.png 03_bench_gemini.mp4   # 4x clip -> 9.2x
speed desk2d_gemini_sim_clip.mp4 4 ov_desk2d.png 04_desk2d_gemini.mp4  # 5x clip -> 20x
speed desk_over_sim_clip.mp4 4.1 ov_desk_over.png 04b_desk_over.mp4     # 6x clip -> 24.6x
speed two_arms_gemini_sim_clip.mp4 2.29 ov_two_arms_gemini.png 05_two_arms_gemini.mp4  # 4x clip -> 9.2x
speed pair_sim_clip.mp4 2.8 ov_pair.png 06_pair.mp4                    # 3x clip -> 8.4x

# 07 servo grip: grip and pull only (18 s to end of the real-time clip), 1.8x
ffmpeg -nostdin -v error -y -ss 18 -i "$R/servo_grip_sim_clip.mp4" -loop 1 -i "$P/ov_servo.png" -filter_complex \
  "[0:v]setpts=(PTS-STARTPTS)/1.8[b];[b][1:v]$OV" "${ENC[@]}" "$S/07_servo_grip.mp4"

card how.png 4 08_how.mp4
card closing.png 7.5 09_closing.mp4

for f in "$S"/0[1-9]_*.mp4; do printf '%s %s\n' "$(basename "$f")" "$(ffprobe -v error -show_entries format=duration -of csv=p=0 "$f")"; done

# 05 locking pair (current cut): whole 18.28 s clip into a 12 s slot
speed pair_sim_clip.mp4 1.528 ov_gD.png 05_pair_lock.mp4
# 05 Gemini locking pair (replaces 05_pair_lock in the current cut): whole 20.16 s clip into 12 s
speed pair_gemini_sim_clip.mp4 1.686 ov_gE.png 05_pair_gemini.mp4
# 03 raised stand over the desk (replaces 03_gemini_desk2d in the current cut): whole 23.4 s clip into 13 s
speed desk_over_sim_clip.mp4 1.8 ov_gF.png 03_desk_over.mp4
