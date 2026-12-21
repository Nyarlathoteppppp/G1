#!/bin/bash
# 在新的工作目录执行。输入为 16:9 横屏原片。
set -euo pipefail
video=$1
mkdir frames
ffmpeg -loglevel error -i "$video" -vf 'select=not(mod(n\,6))' -fps_mode vfr -q:v 2 'frames/%04d.jpg'
ffprobe -v error -select_streams v:0 -show_entries frame=best_effort_timestamp_time -of csv=p=0 "$video" |
  awk -F, 'BEGIN{print "file,source_frame_0based,pts_s"}$1~/^[0-9]/{if(i%6==0)printf "%04d.jpg,%d,%s\n",i/6+1,i,$1;i++}' >frames.csv
