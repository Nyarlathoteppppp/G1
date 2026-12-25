cd /home/user/work/calibration; while pgrep -f "bash q1.sh" >/dev/null; do sleep 5; done
./exp.sh scratch hdr_front; 
