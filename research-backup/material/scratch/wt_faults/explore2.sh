S=/tmp/claude-0/s/952302915169/scratchpad/wt_faults
R="bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh $S/snap2 realtime.benchmarks.fault_matrix --runs 1 --log $S/explore2.jsonl"
$R --kind none --kind control_restart --kind adapter_restart --kind map_restart --kind map_restart_empty --kind slow_perception --kind plan_loss --kind command_loss --kind camera_clock
$R --kind model_loss --kind takeover --kind lost_map --kind imu_loss --kind lidar_loss --kind state_loss --kind estop --kind detector_loss
