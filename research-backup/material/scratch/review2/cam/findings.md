# Review "cam": camera monitor + hand-made merge (working copy /home/user/wt/r_cam, commit f74d335)

Status log (append only). Everything below is simulation / synthetic data on a 4-core x86 VM that is shared with an evaluation.

## Read so far
camera_monitor.py, online.py, pairs.py, state.py, map_server.py, processes.py, app.py, closed_loop.py, live_robot.py, sensors.py,
messages.py, channels.py, links.py, latency.py, clock.py, camera.py, camera_file.py, camera_utils.py, stored.py, map_files.py.

## Checked and found correct (so far)
- Real program (wall clock, simulation): plain run; adopt+autosave+save+depth+detector `color` with kill mapping twice and control once; continue with --map + autosave + kill mapping;
  mapping stopped for 4 s and 1.5 s. All processes end cleanly, map resumed/joined, nothing left in /dev/shm, robot arrives (runs.sh, run1..run4.txt).
- Interpreter lock (gil.py, 20000-point packets 10 Hz): 1280x720@15: scan_to_map p99 85.6 ms (off) / 89.8 ms (watch), longest wait of the mapping loop 16 / 39 ms;
  1920x1080@30: p99 82.7 / 90.3 ms, max 84 / 126 ms. Cost of the monitor 0.12-0.13 of one x86 core. No scan lost.

- Public recording (GrandTour 2024-11-11-16-14-23, ANYmal, MID-360 upside down, real camera hdr_front, 335 s, real FrontEnd + CameraMonitor; real_monitor.py):
  with the dataset calibration no alarm and nothing adopted; 0.7 deg and 12 ms wrong: both reported after 40 s, adopted at the first halt (268 s), what is adopted
  differs from the dataset calibration by 0.13-0.14 deg, < 0.5 cm, 2.1-2.4 ms. No wrong adoption, no "lost".

# CONFIRMED FINDINGS
## F1 (wrong_result) An adopted calibration is forgotten when the supervisor restarts the mapping process (and at the next start, without a word about it)
- realtime/runtime/app.py:231-238 (Revival.__call__ returns the original `--camera cam.toml`), realtime/runtime/camera_monitor.py:275-292 (_adopt: the message ends with "written to FILE").
- What happens: with `--camera-monitor adopt` the monitor corrects the camera (0.73 deg, +12 ms), writes cam_<date>.toml. When the mapping process dies, the
  supervisor starts it with the old cam.toml: map, task and frame are taken over, the calibration is not. New images are painted with the refuted
  calibration into the resumed map (which had correct colours); found again after 50 s, adopted again only after 30 s more + a halt. In the run: not again within 90 s.
  The same at the next start of the program: the operator is told where the file is, not that it is not used unless he passes it with --camera.
- Reproduce: DURATION=170 bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh /home/user/wt/r_cam /tmp/claude-0/s/952302915169/scratchpad/review2/cam/adopt_live.py /tmp/claude-0/s/952302915169/scratchpad/review2/cam/live adopt   (real processes, wall clock, simulated robot; 3 min) -> live.txt
- Smallest fix: Revival replaces every `--camera X.toml` by the newest X_<date>.toml that was written since the start of this run (or the mapping process puts the calibration in use
  into the autosave/`guidance`), and the message says "used until the program ends; pass it with --camera to keep it".
(checked, correct) The hand-made merge: every line that wt/faults, wt/find and wt/monitor added is in f74d335 except the ones that were rewritten on purpose for the stored maps with home frame (lost_hunks.py: clock -> submit/at_once, save -> storage(everything=True), load(own=True)). No removed line came back.
- Same public recording, camera alphasense_front_center, 335 s: correct calibration -> no alarm, nothing adopted; 0.7 deg and even 2 deg/5 cm/50 ms wrong -> reported after 42 / 33 s,
  adopted at the first halt (163 s) with 0.12 deg and 1.1-1.5 ms difference to the dataset calibration (height kept, as designed).
(in progress) F2 candidate: scene `corridor` (LiDAR does not see the motion along it, odometry drifts 18 cm rms): with the CORRECT calibration the monitor raises
  a false alarm "differ ... by 0.5 deg, 1.4 cm, +2 ms" (sim_adopt.py corridor --seed 2 --seconds 110 --tour 15,0 --tour 0,0 --tour 15,0); settled estimates are wrong by 0.38 deg (median), 0.69 (max)
  while sigma says 0.14-0.24. Still to do: is it adopted when the robot halts more often? (seeds 0-5, legs of 8 m)
(checked, correct; simulation, sim_adopt.py, 110 s each) hall with walking people (crossing seed 1): estimate within 0.02 deg / 0.4 ms, no alarm; 0.8 deg wrong -> adopted 0.81 deg at the first halt.
  Office with the factory camera that looks at the floor (seed 3): same, 0.03 deg. Office, rolling shutter of 30 ms that the camera file does not know (seed 4): no alarm (0.04 deg, -1.1 ms).
(checked, correct) real program with the camera file: monitor adopts, file is written and readable, robot walks on (live.txt).

## F2 (wrong_result) CONFIRMED: in a blank corridor the monitor raises a false alarm for a correct calibration, and with "adopt" it replaces it by a wrong one
- realtime/runtime/camera_monitor.py:106-123 (on_scan only looks at p.trusted, which stays true up to 0.8 m of position uncertainty; p.sigma is ignored)
- corridor_adopt.py 0 --seconds 110 --legs 0.91 (simulation, scene `corridor`, leg speed ratio 0.91 = median measured on the real G1, BENCHMARKS.md line 50):
  EXACT calibration -> 36.8 s "mounting or clock differ from the calibration in use by 0.7 deg, 0.1 cm, -2 ms"; 79.2 s "calibration changed by 0.76 deg, 0.4 cm, -1.5 ms". Output in corr2.txt.
  Also without the leg error: sim_adopt.py corridor --seed 2: false alarm of 0.5 deg (not adopted there).
- Fix tried in the same script (class Fixed): treat a packet as untrusted for the monitor when p.sigma**2 has grown by more than (2 cm)^2 within the 2.3 s of scans that are kept.
  Summary line of that run: "odometry 51.09 cm rms; sigma of the odometry grows from 0.190 to 1.657 m, untrusted scans 62 of 1044"; "as it is, calibration right: estimate off by 0.7 deg (median), 0.84 (max)
  after settling; adopted ['0.76 deg, 0.4 cm, -1.5 ms']; in use at the end: off by 0.76 deg ... state converged". Reported sigma at that time 0.1 deg: the error is 7 sigma.
  More seeds (corr2.txt), always with the case "calibration right": seed 1 (leg ratio 1.0): false alarm at 89.6 s "0.7 deg, 1.9 cm, +3 ms", estimate off by 0.51 deg median, 0.75 max; seed 2 (0.91): robot stopped, too few keyframes, silent;
  seed 3 (1.0): off by 0.35 median, 0.53 max, no alarm. With the fix: silent in all of them (state "collecting", nothing adopted).
  seed 4 (0.91): alarm at 52.4 s "0.9 deg, 1.1 cm, -4 ms", at 78.3 s "calibration changed by 0.76 deg, 0.1 cm, -1.0 ms", 0.76 deg wrong in use at the end. Sum: correct calibration -> false alarm in 4 of 6 runs, wrong adoption in 2 of 3 runs
  with the leg ratio of the real G1. A calibration that is 0.8 deg wrong is replaced by another one that is 0.76 deg wrong. The proposed fix is silent in all runs. Still to verify: fix does no harm in office (queued) and on the real recording.
(checked, correct) closed loop, office seed 7, camera 1 deg / 2 cm / 15 ms wrong, monitor adopt, depth camera, stored maps, with lidar_loss, map_restart (30 s), lost_map (42 s), control_restart (55 s) and map_restart at the same time (57 s),
  camera_loss, camera_clock +0.3 s, map_restart (120 s): 38 m walked, 4 goals reached, no collision, old maps recognised 3x, map error 0.4 cm; the 170 s ended 2.7 m before the last goal because of the pauses. faults.sh/faults.txt
(checked, simulation, arm.py 3, exact calibration, adopt on, 110 s office) robot's own arms in 15 % / 30 % / 25 % swinging of the picture, covered lens, dark, black: nothing wrong is ever adopted.
  Alarm "images do not fit the LiDAR points at all (... or dirty lens)" for black (26 s), dark (56-67 s), and also for arms with strong texture (40-78 s, false alarm). Lens covered at 40 s (grey, no texture): never reported, state stays "tracking".
(checked) fix of F2 in the office: a calibration that is 0.8 deg wrong is still reported at the same time (39.2 s) as without the fix.
  Fix verified in the office (corridor_adopt.py 3 --scene office --legs 0.91 --tour ...; next.txt): identical results with and without it: correct calibration kept, 0.8 deg wrong -> adopted "0.76 deg, 0.6 cm, -0.3 ms", 0.06 deg left, 167 keyframes in all cases.
  How often on a real G1 (g1_sigma.py on the public HR2-KILO bags, real recordings, output in next2.txt): growth of the position sigma within 2.3 s is at most 0.17 cm (run.bag, 89 s), 0.24 cm (short_corridor, 313 s), 0.84 cm (long_corridor,
  200-420 s): these corridors have doors and frames, so F2 did not occur in them and the threshold of 2 cm would never switch the monitor off there. In the blank corridor of the simulation it grows by 3 cm and more all the time.
  Unchanged command line (closed_loop corridor --seed 1 --camera forward --camera-monitor adopt --tour 2 0 --tour 10 0 ...): no alarm in that one run (estimate off by 0.37 deg, below the limit), so it depends on seed and way; robot latched at 84 s because of the odometry (known).
(checked, correct) two cameras in one mapping process (two_cameras.py 5 1 / 6 0): only the knocked one is reported ("0.8 deg, 0.3 cm, +10 ms" for 0.8 deg and 10 ms), the other one is left alone (0.00 deg); estimates of both converge, 150 keyframes each.
(checked, correct) detector process ends and removes its shared memory when the mapping process is killed; a search continues after kill:mapping (run5.txt); recording and playback with --camera-monitor adopt run through (machine overloaded, robot hardly moved, so nothing to calibrate, and nothing was reported).
F3 candidate (minor): own grey arms (15 % of the picture, little texture) -> after 39 s "the images do not fit the LiDAR points at all (large knock, clock step or dirty lens)" with the EXACT calibration, and the monitor stays blind (state suspect) for the rest of the run;
  arm.py 3 --only "grey arms 15 %" ...; seeds 3 and 5 (next3.txt). A carried box of low contrast (25 %) is harmless. Being checked with hands in the lower corners.
  Two cameras, 170 s (two_cameras.py 6 0 170, next4.txt): the knocked one is corrected at the next halt ("0.80 deg, 0.3 cm, +9.6 ms", 0.04 deg and 0.4 ms left), the other one stays untouched. In the 100 s runs there was no halt after the 30 s of waiting.

## F3 (minor) CONFIRMED: the robot's own hands or arms in the picture raise a false alarm "the images do not fit the LiDAR points at all (large knock, clock step or dirty lens)" although the calibration is exact
- realtime/calibration/online.py:261-268 (CameraTracker.lost), reported by realtime/runtime/camera_monitor.py:240-260; default mode "watch"
- arm.py (unchanged FrontEnd + CameraMonitor in the lock-step simulation, only the picture is painted over with dark, almost untextured hands):
  factory camera, hands in the two lower corners, 8 % of the picture: alarm at 22 s; forward camera, hands 4 % and 8 % swinging with the step: alarm at 68 s (recovers later without a word);
  forward camera, two fore-arms 15 % of the picture: alarm at 39 s and "lost" until the end of the run (seeds 3 and 5). Never adopted anything wrong. Outputs: next3.txt, next5.txt.
  The same with REAL pictures and scans (public GrandTour recording, hdr_front, dataset calibration, only the hands are painted in; real_hands.py /home/user/data/grandtour/2024-11-11-16-14-23 hdr_front 150 100, output real_hands.txt):
  clean and hands 4 %: no alarm; hands 8 % in the lower corners: alarm at 74 s, "lost" in 13 % of the keyframes; fore-arms 15 %: alarms at 30, 118 and 145 s, "lost" in 77 % of the keyframes. The estimate stays right all the time (0.09-0.18 deg), so the alarm is wrong.
  Cause (why_lost.py): PairSums.mismatch is one robust spread over the whole picture; hands raise its median from 0.59 to 0.64-0.77, the limit is 0.85.
  Fix tried in the copy (own_body_mask.patch, 4 lines in pairs.py; real_hands_mask.py/.txt, same real recording): points that fall on pixels which show the robot itself are left out of the pairs (mask given per camera).
  Result: 0 % lost for hands 8 % and arms 15 %, estimate off by 0.07 deg, and a camera that is 0.8 deg off is reported at 30 s as "0.8 deg, 0.7 cm, +2 ms". A median over 12 tiles of the picture was tried too and is NOT enough for arms of 15 %.
  Smallest honest step without a mask: name the possibility in the message ("or the robot's own arms are in the picture").

Worktree r_cam is back at f74d335 without changes. Not checked: Orin NX timing, a real G1, real pictures of a G1's own hands, recording and playback of a moving robot with an adoption, scenes without any texture.
