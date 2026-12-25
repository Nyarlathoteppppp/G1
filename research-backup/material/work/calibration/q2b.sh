cd /home/user/work/calibration; while pgrep -f "bash q2.sh" >/dev/null; do sleep 5; done
./exp.sh scratch alphasense_front_center; 
