# Review of odometry, clocks, relocalisation, simulated faults (f74d335)

## Confirmed findings

### F1 (safety, rare) The clock learns a lasting transport delay as an offset: the gate releases a robot whose data are 0.25-0.36 s old
realtime/synchronization/clock.py:44 (swap of `_hull`/`_young`), together with realtime/g1_adapter/dds_source.py:65 (`_restart` when the target moves by > step)
All MID-360 messages arrive 250 ms later from some moment on and stay like that (queue that is always full: socket buffer of the
driver, DDS KeepLast(64) of the IMU = 320 ms, KeepLast(4) of the cloud = 400 ms, link). Before the merge the smallest delay was
kept, imu_age stayed > 0.1 s and the gate stayed in HOLD (imu_timeout) - the promise in HostClock "messages that were held up keep
their correct, old time; consumers judge the age". Now, 30-60 s later (hull swap), HostClock sees its target move by > 50 ms, learns
the clock anew, 1 s without any IMU/scan, and the whole delay has become part of the offset: ages of the gate drop to 0.03 s, HOLD
ends BY ITSELF (no operator) and the robot walks with points that are 0.28-0.36 s old in truth (limit 0.30). No problem is reported.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/repro_clock_delay.py 0.25      (and `0.25 old` = same with clock.py of 99f93ec)
  after:  20.10 s hold imu_timeout ... 61.98 s active, newest scan 0.030 s old for the gate, 0.280 s in truth; up to 0.360 s
  before: 20.10 s hold imu_timeout, never active again, released commands 0
Smallest fix: only a clock that really stepped may move the estimate upwards: a step shows as a jump between consecutive stamps
(stamp difference vs arrival difference of ONE pair, the stream keeps its 5 ms raster otherwise). Without such a jump keep the old
hull, or keep the learned minimum and add `new offset - old offset` to the ages / report "transport_delay" in SensorHub.problems().

### F2 (wrong_result) fault_matrix expects no operator after a restart of the adapter, the software and ARCHITECTURE.md do
realtime/benchmarks/fault_matrix.py:82 Case("adapter_restart", 0.8, ..., operator=False). ARCHITECTURE.md line 266: "restart -> latched".
A new MotionGate starts with latched={"start"}; "hold" does not clear it. With the real classes: supervisor goes hold -> active by itself
at +2.3 s, the adapter refuses ("start_latched"), robot stands, +4.1 s not_following_commands latched -> operator. The simulation has no
adapter gate at all, so the matrix certifies a behaviour that cannot happen. Also the HostClock warm-up (1.0 s without IMU and scans) is
missing in the simulated restart.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/repro_adapter_restart.py
Fix: operator=True for the 0.8 s case; better a fault "adapter_restart" of its own in closed_loop.py: MotionGate object, new one at the end, warm-up.

### F3 (task_fails, likely on the real robot; NOT from this merge, same in 99f93ec) A normal step latches the safety gate as "tilt"
realtime/safety/supervisor.py:138 with realtime/runtime/front.py:264: body_rate is ONE raw gyro sample of the head (roll/pitch part), limit 2.5 rad/s, and it LATCHES.
Recordings of a real G1 that walks normally, nothing disturbed, real FrontEnd and gate at 50 Hz, armed again 1 s after each latch:
  long_corridor.bag 0-400 s:  43 latches in 353 s, every 8 s, at a tilt of 0.01-0.11 rad, 2.5-2.9 rad/s, speeds 0.06-0.87 m/s
  short_corridor.bag 0-315 s:  4 latches in 309 s;  run.bag 1;  spin.bag 0
Every one of them needs an operator. The longest time above the limit is 20 ms (4 samples). The simulated gait is smoother, so no test shows it.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/repro_tilt_latch.py short_corridor 0 315
Fix: mean of the rate vector over 0.05-0.1 s in FrontEnd.guard; largest value in all four recordings (1548 s) then 1.96 / 1.45 rad/s with the same
limit of 2.5 (exp13_rate_filter.py). The tilt limit stays as it is.

### F4 (wrong_result) The fault "commands do not reach the robot" lets zero commands through: a dead adapter brakes the robot in the simulation
realtime/simulation/closed_loop.py:365 `elif not active:` sends zeros even while `command_loss` acts. In all adapter_restart cases (command_loss + imu_loss + ...)
the gate goes to HOLD after 0.1 s and its zeros reach the robot through the adapter that is dead: stopped after 0.14 s instead of 0.43 s. So the matrix does not
test what it says ("It stops by itself 0.40 s after the last command"): a robot WITHOUT any watchdog passes adapter_restart as well.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/repro_dead_adapter_brakes.py crossing   (about 2 min)
  as merged                          stopped after 0.14 s | matrix: as expected
  robot WITHOUT its watchdog (60 s)  stopped after 0.14 s | matrix: as expected
  nothing passes a dead adapter      stopped after 0.43 s | matrix: as expected
  nothing passes, no watchdog        stopped after 1.55 s | matrix: ['stopped after 1.55 s instead of 0.50 s']
Fix: `if not self.fault("command_loss"): self.at(..., self._execute, s.command.copy() if active else np.zeros(3), t)`.

### F5 (wrong_result, unlikely; tested fix available) lio.cpp: several holes in a row add up like a random walk, so the search after them looks too near
realtime/cpp/src/lio.cpp:206 (`bridge`), with the new rule at 671/704 (`adrift_`: until the IMU is back every scan is refused once one scan of the outage is lost)
IMU stream away for up to 2 s while the scans go on, one of them lost: every 0.1 s bridge adds its own small variance, sigma of the heading after 1.9 s is
about 0.35 rad instead of the 0.62 rad of one bridge over the same time, `search` looks only 2.5 sigma far -> pose wrong for good, r.ok = true, map twisted.
- recording of a real G1 (run.bag), 1.9 s, 79 positions x 3 patterns: as merged 2 of 237 stay wrong (1.55 m at 8.3 s; 5.1 deg at 66.3 s); before the merge 4 of 237.
  Holes of 1.0 and 1.5 s: 0 of 474. spin.bag: 0. So the merge did not make it worse on recorded data.
- synthetic turn of 1.0 rad/s that stops 0.2 s after the IMU (exp7_adrift_stop.py): 0.66 m / 33 deg, 0.72 m / 38 deg, 0.32 m / 15 deg wrong for good; before the merge 0.
  Turns up to 0.7 rad/s (limit of the gate): 0.
Unlikely because IMU and points come from the same device over the same link; it needs an outage of the IMU topic alone.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/exp7_adrift_stop.py       (last line; 30 s)
           bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/exp2_imu_hole_scan_lost.py run 1.9 1.0       (90 s)
Fix (built and tested in a scratch copy, patch: /tmp/claude-0/s/952302915169/scratchpad/review2/odo/f5_fix.patch): as long as no scan is registered, consecutive bridges
get together the variance of one bridge over the whole time. Then 0 of 237 on the recording, 0 in the synthetic case, test_lio.py 18 passed.

### F6 (task_fails, from this merge; tested fix available) The fewer recognised places (398 -> 378, 259 -> 230) are a mistake in the rule, not its price
realtime/mapping/consistency.py:79 (`points`), used by `ok_beside` (line 50) and backend.py:357. The winner "explains" a point only if the CELL of the point is known
(state >= FREE). Points of a wall scatter a few cm behind its surface, into cells that nobody has seen, so the winner does not explain its own walls: of the structure
that contradicts the rival only 25 % counts as explained (median of the lost places), although 89 % of it lies within 0.175 m of mapped structure there. The rival stays,
second > best - margin, answer "unknown". A robot that STANDS at such a place is never recognised: places 88 in maps 0 and 3 (1.6-1.8 m from a keyframe in sight,
map 3 covers the whole building, no contradiction at the right place): 0 of 8 searches with new scans, before the merge right with search 2-4. Until then the
operator's coordinates in the stored map are refused.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/exp18_fix_rivals.py /tmp/claude-0/s/952302915169/scratchpad/relo2     (40 s; cause: exp17_why_rival.py, standing robot: exp16_standing.py <relo2> 8 2.0)
  unchanged: right/wrong/unknown  before the merge 398/0/82  after 378/0/102  with the fix 398/0/82
  people, closed door:            before the merge 258/6/216 after 230/1/249  with the fix 251/1/228
Fix (patch: /tmp/claude-0/s/952302915169/scratchpad/review2/odo/f6_fix.patch): in `points` (not in `fits`/`common`) count every seen cell within clear + half a cell of
mapped structure, whatever its state:  close = self.esdf < c.clear + 0.5 * self.cell;  points[inside] = (seen & close)[...] - odd[...].
With it the 5 wrong answers that the merge has removed stay removed, and test_people_next_to_the_robot... and 6 other tests of the rule pass.

### F7 (minor) `depth_loss`: accepted in runs without a depth camera, and in no case of the fault matrix
realtime/simulation/closed_loop.py:148 (`without` has no entry for depth_loss) and realtime/benchmarks/fault_matrix.py (`CASES`). Commit 5d628d9 says "a fault that cannot do anything
in a run is refused", ec3d31f says "every kind of fault". RunConfig().depth is False by default, so `--fault depth_loss:...` without `--depth` passes as survived; the loss of the only
sensor that sees the floor in front of the feet (ARCHITECTURE.md line 160) has never been part of the matrix.
Reproduce: bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_odo /tmp/claude-0/s/952302915169/scratchpad/review2/odo/repro_depth_loss.py      (5 s)
  kinds of faults that no case of the matrix contains: ['depth_loss']
  depth_loss       accepted   <- this run has no depth camera, the fault cannot do anything
Fix: `"depth_loss": self.depth` in `without`; Case("depth_loss", 2.0, needs="depth"), Case("depth_loss", 10.0, needs="depth") with RunConfig(depth=True).

## Checked and found correct
- The rule adrift_ in normal delivery (run.bag 0-40 s, 383 scans, arrival disturbed): bursts of 20-100 ms, IMU 20-60 ms late, 1/5/20 % lost, 5 % swapped, 5 % duplicated
  stamps, blocks of 5-20 samples lost: not one scan refused, end error <= 6 mm / 0.21 deg. Bursts of 150-300 ms or IMU >= 80 ms late: many scans distorted, none refused;
  only bursts >= 150 ms AND 10-30 % of the scans lost: 17-36 of about 340 refused, always recovered (exp1_delivery.py). Scan period / span in the recordings 0.995-1.010.
- Clock: drift 0, +-50, 150, 300 ppm: no stamp goes back, error = shortest transport; 10 h at 30 Hz and 2 h at 200 Hz with a wandering crystal: hull <= 25 points, error <= 0.19 ms,
  4-8 us per update (exp3, exp5). Steps back of 0.1/0.13 s of a 30 Hz camera are followed after 40 s (never before the merge), larger ones after 5 samples. Pauses of 5-100 s: like before.
  No stamp of HostClock went back in any of these runs; the bare estimator does it (camera, delays that grow by 100 ms for a whole window: 2 times), which only drops waiting images.

- Relocalisation (relo2, simulation): my replay of both rules gives the numbers of the commit (398/0/82 -> 378/0/102; 258/6/216 -> 230/1/249, one place differs).
  The new rule keeps more rivals and the same winner, so it can never accept what the old one refused. 17 of the 20 lost places are 2 m or more from every
  keyframe in sight (edge of the mapped part, about 5 m of common structure); within 2 m of a keyframe 3 of 209 are lost.
- Cost of a search (exp14, loaded machine): 0.5 s for one building (34x24 m), 1.3 s p50 / 2.0 s max for nine of them (144 keyframes, 125x112 m); a check 42 ms.
  It runs in a thread of its own at a third of the time at most.
- backend.add_scan without moving points: the index refers to the LiDAR points only (local_map.cpp:336), depth points are never mixed in.
- state_at on normal data: pose at now and 80 ms ahead bit-identical with 99f93ec (exp15, run + spin). After holes of 60-800 ms (exp9): tilt, position and speed much
  better than before (200 ms: tilt error max 0.22 vs 0.44 rad, position p95 0.09 vs 0.34 m); only the heading of a turning robot lags by (hole - 50 ms) x rate until the
  next scan (200 ms at 0.7 rad/s: 0.11 vs 0.03 rad p50), and the gate is in HOLD by then.
- IMU messages that are later than the scans, through the real FrontEnd (exp20_front_delivery.py, run.bag 0-25 s): up to 70 ms later and bursts up to 100 ms: all scans used.
  From 80 ms later on (30 ms of waiting + 50 ms of holding) every scan is "distorted" and the odometry restarts every 2 s; bursts of 120-200 ms: a third to a half of the scans used,
  no restart. Exactly the same numbers with 99f93ec, so not from this merge, and not to be expected from a MID-360, whose points and IMU share one device and link.
- `takeover`: in the simulation the robot stands meanwhile. With a person who really drives it (0.5 m/s; 2.4 m in 5 s, 7.9 m in 20 s) it also goes on after `arm` and arrives,
  map error 0.2 / 1.3 cm (exp19_takeover_drives.py, simulation).
- Logged runs of the matrix (explore2.jsonl, read only): the robot walks when every fault begins, and it goes on walking in the cases in which it must not be stopped.
- slow_perception only delays the scans, none is lost and later ones overtake the last delayed ones; a computer that really takes 0.3 s longer would use every fourth scan (read only; whether the result of the case would differ was not tried).
