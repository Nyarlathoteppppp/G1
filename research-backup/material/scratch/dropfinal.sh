for w in both imu scan; do for v in new old; do
  x=""; [ $v = old ] && x="--set max_imu_hold=99 --set search_after=99"
  /tmp/claude-0/s/952302915169/scratchpad/drop.sh z_${v}_$w /home/user/data/hr2kilo/run.bag /home/user/data/hr2kilo/spin.bag --offset 0.0087 --jobs 3 --every 3 --what $w --holes 0.1 0.2 0.4 0.6 1 2 3 --save /tmp/claude-0/s/952302915169/scratchpad/drop_z_${v}_$w.json $x
  /tmp/claude-0/s/952302915169/scratchpad/drop.sh y_${v}_$w /home/user/data/hr2kilo/short_corridor.bag --offset 0.0087 --jobs 3 --every 12 --what $w --holes 0.2 0.6 1 2 --save /tmp/claude-0/s/952302915169/scratchpad/drop_y_${v}_$w.json $x
done; done
echo done > /tmp/claude-0/s/952302915169/scratchpad/dropfinal.done
