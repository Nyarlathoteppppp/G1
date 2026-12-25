export const meta = {
  name: 'g1-review-merged-branches',
  description: 'Three independent reviewers try to break the merged navigation, odometry/fault and camera-monitor changes; every finding needs a reproduction',
  phases: [{ title: 'Break', detail: 'one reviewer per area, each in its own copy of the code' }],
}

const COMMON = (area, copy) => `
You review code that has just been merged into a real-time mapping and navigation system for the Unitree G1 humanoid robot (Python 3.12 + a C++ core "_core" via pybind11). There is no robot here: everything runs in simulation, on synthetic data or on public recordings. Your job is to find REAL defects in the merged changes, not to praise or restyle them. The authors' tests all pass (483), so look for what they did not think of.

Your own copy of the code: ${copy} (a git worktree at commit f74d335, compiled core included). Change it as you like for experiments; do NOT touch /home/user/G1, /home/user/wt/eval, /home/user/wt/merge or any other working copy, do not commit, do not push, do not use the network.
See the merged changes with: git -C ${copy} diff 99f93ec..HEAD -- realtime  (commit messages: git -C ${copy} log 99f93ec..HEAD). Background: ${copy}/ARCHITECTURE.md (Chinese, sections on navigation, safety, faults), ${copy}/docs/realtime/calibration.md, and the last entries of ${copy}/research-log.md. Do not read more documentation than you need.

Running things:
- a module or a script against your copy:  bash /tmp/claude-0/s/952302915169/scratchpad/wt_run.sh ${copy} realtime.simulation.closed_loop office --seed 3 --quiet      (or an absolute path to a .py file instead of the module)
- tests of your copy:  bash /tmp/claude-0/s/952302915169/scratchpad/wt_test.sh ${copy} realtime/tests/test_xxx.py -k name
- after a change of the C++ code:  cmake -S ${copy}/realtime/cpp -B /home/user/build/${area} -G Ninja -DPython_EXECUTABLE=/home/user/venvs/rt/bin/python -DCMAKE_BUILD_TYPE=Release && ninja -C /home/user/build/${area} -j2   (about 90 s, installs into your copy)
- the machine has 4 cores and an evaluation uses 3 of them: run at most ONE heavy process at a time, keep single commands under about two minutes, run longer ones with nohup in the background and look at them later. Never stop processes that you have not started yourself.
- put your scratch files into /tmp/claude-0/s/952302915169/scratchpad/review2/${area}/ .

A finding counts only if you have REPRODUCED it: a short script or a failing test, saved as a file, whose output shows the wrong behaviour on the unchanged code. Say how likely the situation is on a real G1 with a MID-360 LiDAR (10 Hz scans, 200 Hz IMU), an Orin NX and a RealSense/USB camera. Reject your own finding if it needs input that the interfaces cannot produce. No style remarks, no missing comments, no speculation. Up to about 8 findings, the most harmful first; zero is a valid answer.

Your usage may be cut off at any time: append every confirmed finding at once to /tmp/claude-0/s/952302915169/scratchpad/review2/${area}/findings.md (title, file:line, what happens, how to reproduce, proposed smallest fix), and note there also what you checked and found to be correct. Your final answer is read by a program, not by a person.`

const SCHEMA = {
  type: 'object', required: ['findings', 'checked_and_fine', 'not_checked'],
  properties: {
    findings: { type: 'array', items: { type: 'object', required: ['title', 'file', 'line', 'severity', 'what_happens', 'reproduction', 'output', 'likelihood', 'smallest_fix'], properties: {
      title: { type: 'string' }, file: { type: 'string' }, line: { type: 'integer' }, severity: { type: 'string', enum: ['safety', 'task_fails', 'wrong_result', 'performance', 'minor'] },
      what_happens: { type: 'string' }, reproduction: { type: 'string', description: 'absolute path of the script or test and the command to run it' }, output: { type: 'string', description: 'the decisive lines of its output' },
      likelihood: { type: 'string' }, smallest_fix: { type: 'string' } } } },
    checked_and_fine: { type: 'array', items: { type: 'string' } },
    not_checked: { type: 'array', items: { type: 'string' } },
  },
}

const AREAS = [
  { key: 'nav', copy: '/home/user/wt/r_nav', focus: `
Your area: navigation and the search for objects. Files: realtime/navigation/navigator.py, realtime/cpp/src/planner.cpp, realtime/semantic_memory/coverage.py, realtime/runtime/front.py (field "free"), realtime/safety/supervisor.py as the counterpart, realtime/runtime/search.py as the user.
Merged rules to attack:
1. "_only_along" / route_width: cells unknown to the local map are closed for the local field unless they lie within 0.5 m of the global route. When does this leave the robot without a way although there is a safe one (route through unknown ground that is a few cells off, route changes, goal inside unknown ground, exploring frontiers, a person standing on the route, drops, start in unknown ground right after switching on, route that leaves the local window)? Compare with the rule switched off.
2. plan_local: a rollout that touches at once now pays the clearance cost for the whole rest of the horizon. Does it refuse doors of 0.75-0.85 m, starts close to a wall, starts in contact, approach to a table, or make the robot back off into something it does not see? Does it change what happens next to pedestrians?
3. The last turn is watched for progress (_best_turn, _gets_on): false alarms with slow or sluggish turns, with a yaw goal that moves because the map is corrected, with people nearby ("somebody" resets the clock: can the robot then wait for ever?), and what happens after the recovery.
4. "free" (time counts only while the safety gate is ACTIVE and commands are executed) and the drift observer that ignores commands nobody carries out: states in which "free" is False although the robot walks, or True although it cannot (HOLD of a few ticks again and again, DEGRADED speed, remote control, one-tick delays), a robot that is blocked only by the protective field of the gate while the state stays ACTIVE, counters that are reset again and again so that the robot never gives up.
5. next_view: the robot's own position needs room to turn now. Rooms or corridors so narrow that no viewing place is left?
Use realtime/simulation/closed_loop.py (scenes office, crossing, ledge, corridor, or a World of your own as in realtime/tests/test_faults.py) and direct calls of LocalNavigator / _core.plan_local as in realtime/tests/test_safety_and_planner.py.` },
  { key: 'odo', copy: '/home/user/wt/r_odo', focus: `
Your area: odometry across data holes, clocks, relocalisation, and the simulated faults. Files: realtime/cpp/src/lio.cpp (adrift_, state_at with max_imu_hold), realtime/synchronization/clock.py, realtime/mapping/consistency.py (ok_beside), realtime/mapping/backend.py (add_scan without moving points), realtime/runtime/map_server.py, realtime/simulation/closed_loop.py (faults), realtime/benchmarks/fault_matrix.py.
Merged rules to attack:
1. A scan that began while no IMU data came in is only registered as the continuation of the one right before it ("adrift_"). Real drivers deliver the IMU in bursts, late, with single lost packets or with duplicated and swapped stamps, and the scan message may arrive before the IMU samples of its last milliseconds. Can good scans be refused in normal operation, for how long, and does the system come back? Public recordings of a real G1 are in /home/user/data/hr2kilo (see realtime/benchmarks/dropout.py and lio_bag.py for how they are read); use them with artificial jitter, bursts and losses.
2. state_at holds an IMU sample for at most max_imu_hold (0.05 s). Effect on the prediction between scans with normal IMU data, with batched data, and with IMU loss of 60-200 ms while the robot turns or walks; the safety gate uses it (tilt, points moved to the present).
3. Clock estimate with two hulls: a sensor clock that drifts (50 ppm and more), a step forward, a step back, a pause of the sensor, long runs (hours: memory, numerical range), delays that grow under load for longer than one window. Does the estimate ever jump or go backwards so that stamps become non-monotonic?
4. Relocalisation: ok_beside, places that stay rivals. The benchmark showed fewer correct answers (398 -> 378 of 480 unchanged, 259 -> 230 of 480 with people). Is there a case that is now refused for ever, or accepted wrongly? What does it cost in time with a large map? What if the robot itself or furniture that was moved contradicts the map?
5. The simulated faults: does a fault do what its name promises, and does any of them also change something else, so that fault_matrix proves less than it says? Are the expectations in CASES the ones of ARCHITECTURE.md?` },
  { key: 'cam', copy: '/home/user/wt/r_cam', focus: `
Your area: the online camera monitor and the integration done by hand when the branches were merged. Files: realtime/runtime/camera_monitor.py, realtime/calibration/online.py, pairs.py, state.py, realtime/runtime/map_server.py, processes.py, app.py, realtime/simulation/closed_loop.py, live_robot.py, sensors.py, realtime/benchmarks/camera_monitor.py.
Things to attack:
1. Threads: the monitor shares PoseHistory, images and scan packets with the mapping loop. Races, dictionary or deque changed during iteration (status(), restart(), offer_image with a new camera), images that are reused or overwritten by the shared-memory reader after they were handed over, deadlocks at shutdown, a thread that outlives its map (new map through resume / _new_map / join), work that goes on after close(). How long can the mapping loop be blocked by the interpreter lock while the tracker works (measure it with realistic images of 1280x720 and 1920x1080 at 15 and 30 Hz and scans of 20000 points), and what does the monitor cost in CPU per second of operation? It is switched on by default ("watch").
2. Adoption ("adopt"): can a wrong estimate be adopted (robot in a corridor, bare walls, few textures, people everywhere, standing for a long time, only driving straight ahead)? What do later consumers do when the calibration changes in the middle of a run (colour map, object map, object search with ViewConfig, recorder and playback, stored maps)? Is the file that is written readable by the program at the next start, and does the program tell the operator that it is not used automatically?
3. Several cameras, camera restart (new CameraModel object), camera whose stamps jump, rolling shutter cameras, a camera that sees nothing (dark, covered), grey images, image size that differs from the calibration.
4. The hand-made merge: read map_server.py, processes.py, app.py and closed_loop.py as a whole. Is there anything that one branch relied on and the other removed (stored maps with home frame and join, map restart with load(..., own=True), per-camera image queues, --resume, --camera-monitor, status answers below 64 kB, Mapping.close order, faults lost_map / map_restart / control_restart together with stored maps, depth camera and detector)? Run the program for real for 40-60 s of wall time:  cd ${'/home/user/wt/r_cam'} && PYTHONPATH=. PYTHONSAFEPATH=1 OMP_NUM_THREADS=1 /home/user/venvs/rt/bin/python -m realtime.runtime.app run --sim office --camera forward --prefix rcam_ --duration 60 --log /tmp/claude-0/s/952302915169/scratchpad/review2/cam/run1   (see --help; also with --camera-monitor adopt, with --save and then --resume, with --inject), and ask it with "app status --prefix rcam_". Use your own prefix only.` },
]

phase('Break')
const out = await parallel(AREAS.map(a => () => agent(COMMON(a.key, a.copy) + a.focus, { label: `break:${a.key}`, phase: 'Break', schema: SCHEMA })))
return AREAS.map((a, i) => ({ key: a.key, result: out[i] }))