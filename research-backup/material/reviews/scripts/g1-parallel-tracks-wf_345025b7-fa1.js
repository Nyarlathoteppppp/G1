export const meta = {
  name: 'g1-parallel-tracks',
  description: 'Three independent tasks in separate working copies: search stalls, online camera monitoring, fault matrix; each checked by a second agent',
  phases: [
    { title: 'Implement', detail: 'one agent per task, own git worktree' },
    { title: 'Attack', detail: 'a fresh agent tries to break each change and repairs what it can prove' },
  ],
}

const O = '/tmp/claude-0/s/952302915169/scratchpad'
const common = (name) => {
  const dir = `/home/user/wt/${name}`
  return `You do ONE task of a larger robotics project (Unitree G1, LiDAR + camera mapping and navigation). CLAUDE.md is background: only its sections 2 (hard rules) and 3 (conventions) bind you. Do not restart the project, do not do other tasks. realtime/README.md and ARCHITECTURE.md explain the code.

WORKING COPY: ${dir} (git worktree, local branch wt/${name}, based on commit 3536d81). Edit and commit ONLY there. Another person is editing /home/user/G1 right now: never write there. Never push, never open pull requests, never install packages, never delete files you did not create, stop only processes that you started yourself (by their pid).
The compiled core realtime/_core*.so is already in place. Prefer Python. If C++ really has to change, use your own build directory: cmake -G Ninja -S ${dir}/realtime/cpp -B /home/user/build/wt_${name} -DPython_EXECUTABLE=/home/user/venvs/rt/bin/python -DCMAKE_BUILD_TYPE=Release && ninja -C /home/user/build/wt_${name} -j2

RUNNING
  tests:    bash ${O}/wt_test.sh ${dir} realtime/tests/test_search.py -k something
  modules:  bash ${O}/wt_run.sh ${dir} realtime.simulation.closed_loop office --seed 3
  scripts:  bash ${O}/wt_run.sh ${dir} /path/to/script.py args       (imports the code of the working copy; do not touch sys.path)
  Throw-away scripts and logs belong in ${O}/wt_${name}/ (create it), not in the repository.
  The machine has 4 cores that you share with several others: at most ONE simulation process at a time, never --jobs above 1. Put everything that takes longer than a minute in the background with a log file and wait for it with bounded loops (a single command must return within 10 minutes).
  The closed loop is lock-step: the same seed gives the same result under any load, only wall time changes. wall time per run is about 0.7-1 x simulated time.

STYLE: match the surrounding code: compact, few but useful comments that say why, English code and comments, SI units, frames named T_a_b. No new dependencies. Tests are short, deterministic, and each one must have been seen to fail without the change. Simulation results are always called simulation results.
Do not edit any .md file: return the text for the documents instead (in Chinese, short), it is integrated by the main session.
Save your progress often: commit in the working copy after every finished step (git -C ${dir} commit), so that nothing is lost if you are cut off. End every commit message with these two lines:
Co-Authored-By: Claude <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_015KNrywxMy9Gs3c8vASxzhA
Never write a model name anywhere else in the repository.

`
}

const RESULT = {
  type: 'object',
  required: ['summary', 'findings', 'changes', 'commits', 'evidence', 'doc_text_zh', 'open_points'],
  properties: {
    summary: { type: 'string', description: 'What was done and what came out, 5-15 sentences, plain words, exact numbers' },
    findings: { type: 'array', items: { type: 'string' }, description: 'Root causes or facts established, each with its evidence' },
    changes: { type: 'array', items: { type: 'string' }, description: 'One entry per changed file: path, what and why' },
    commits: { type: 'array', items: { type: 'string' }, description: 'Commit hashes in the working copy, oldest first' },
    evidence: { type: 'array', items: { type: 'string' }, description: 'Commands that were run and their decisive output, including failures' },
    doc_text_zh: { type: 'string', description: 'Chinese text for research-log / BENCHMARKS, with tables if useful, stating that numbers are from simulation' },
    open_points: { type: 'array', items: { type: 'string' }, description: 'What is not done, not proven, or risky' },
  },
}

const TASKS = [
  {
    key: 'find',
    prompt: common('find') + `TASK: find out why the task "go to a thing given by name" sometimes loses minutes, and fix the cause.

Code: realtime/runtime/search.py (ObjectSearch), realtime/semantic_memory/coverage.py (viewing places), realtime/semantic_memory/objects.py, realtime/navigation/navigator.py (GlobalPlanner, LocalNavigator), realtime/runtime/map_server.py. Benchmark: realtime/benchmarks/find_object.py (read its docstring; tasks new, again, moved, fresh; again and moved need the stored map that "new" of the same seed has written).
With 10 start poses x 4 tasks, 35 of 38 runs found the thing; three used up the 240 s. The records (one JSON object per line, with the log of the search) are in ${O}/fo/multi2.jsonl; "python3 ${O}/fosum.py ${O}/fo/multi2.jsonl all" prints them readably.
  new, seed 9:   at 51.8 s "looking at 2.2 m of surface from (1.73, 1.16)", the next entry comes at 177.8 s. 126 s went into one viewing place.
  moved, seed 7: explored for the whole 240 s, 48 m of path.
  moved, seed 8: 104.6 -> 163.0 s "approaching thing 22", then "postponed ... unreachable"; 163 -> 197 s "approaching thing 23", then no time left.
Look at all 38 logs for other long gaps between entries too: a stall that ends in success is the same defect.
Reproduce, for example: bash ${O}/wt_run.sh /home/user/wt/find realtime.benchmarks.find_object --runs 1 --first 9 --task new --jobs 1 --tmp DIR --log FILE. ${O}/find4.py SEED T0 T1 prints the state of search, navigator, command and clearance over time for the task "new" (copy it to your directory and remove its sys.path line); extend it as needed, also for moved.

Method: establish the root cause with evidence BEFORE changing anything (state, goal, path, planner note, command, clearance, safety reasons over time). For every cause write a test that fails before the fix (realtime/tests/test_search.py or test_safety_and_planner.py), then make the smallest change that removes the cause.
Not acceptable: only shortening a timeout, reducing safety distances, special cases for this scene, changing the time limit or the success criterion of the benchmark, looking at simulation truth from the software under test.
Earlier fixes that must keep working (their tests are in test_search.py and test_safety_and_planner.py): the variant of the cost for the last turn, the goal heading counting only within the goal radius, the viewing place being recomputed on the way, postponing instead of ruling out unreachable things.
Finally rerun: new 9; new+again+moved for seeds 7 and 8; as regression new 0, new 2, fresh 5, and realtime.simulation.closed_loop office for seeds 0-2; and the test files test_search, test_safety_and_planner, test_people, test_runtime. Report a before/after table (success, duration, path, collisions, smallest clearance).`,
  },
  {
    key: 'monitor',
    prompt: common('monitor') + `TASK: connect the online monitoring of the camera mounting to the runtime.

realtime/calibration/online.py contains CameraTracker (streaming estimate and "has it moved" test: keyframes in, status out, 66-130 ms per keyframe), fed through PairCalibrator(camera_model, trajectory). Its behaviour and limits are described in docs/realtime/calibration.md, sections 4 and 5.4. At the moment nothing in realtime/runtime uses it. Read online.py, its tests (realtime/tests/test_calibration.py), realtime/runtime/map_server.py (offer_image and the packet history), realtime/runtime/processes.py (Mapping) and realtime/runtime/app.py first.

Wanted:
1. realtime/runtime/camera_monitor.py with a class that owns one CameraTracker per camera. The mapping process hands it images with their stamps, the LiDAR points around that time and the poses; the work happens in a background thread of low priority, newest input only, with bounded memory, and must not delay the mapping loop or image fusion (measure: time added to the mapping loop P50/P95/max, share of a core). Poses and points must be in the ODOMETRY frame, because loop closures make the map frame jump; a new odometry session starts the tracker anew. Points of moving objects are not used.
2. Default: it only watches. State, deviation from the calibration in use (deg, cm, ms), its sigma, reasons and the times of suspected changes appear in the status answer of the mapping process and so in "app status"; one short warning is printed when the camera seems to have moved.
3. Optional and OFF by default: adopt the estimate. Only when the tracker says CONVERGED, the robot stands still, and the deviation has exceeded 0.3 deg or 5 ms for a while; the vertical translation is not taken over (on flat ground it is not observable). The adopted calibration is used for later images only, and is written with save_camera next to the original file under a new name; an existing file is never overwritten.
4. Proof in simulation: the lock-step simulation (realtime/simulation/closed_loop.py, option --camera) must be able to give the simulated camera a mounting and clock that differ from what the software believes, for example 1 deg, 2 cm, 15 ms. Show that the deviation is reported within a stated time, that a correct calibration raises no alarm, and what adopting it changes in the quality of the coloured map (there are helpers in realtime/benchmarks/fusion_ablation.py and camera_mount.py). Use walking runs that turn (a robot that only walks straight gives no information). Be honest about cases that do not converge.
5. Tests in realtime/tests/test_camera_monitor.py, together under 40 s: no alarm and nothing adopted with a correct calibration; a wrong one is reported; the thread never blocks the caller, also when the tracker is slow or raises an exception (the exception is reported in the status and the mapping goes on); a new session resets it.
Keep it small. If CameraTracker turns out to have a defect, show it with a test and repair it.`,
  },
  {
    key: 'faults',
    prompt: common('faults') + `TASK: complete the fault injection of the lock-step simulation and turn it into a matrix with stated expectations.

realtime/simulation/closed_loop.py has class Fault with the kinds lidar_loss, imu_loss, camera_loss, model_loss, command_loss, slow_perception, takeover, estop, lost_map. "model_loss" and "lost_map" are listed but never read anywhere, and "detector_loss" exists only in realtime/simulation/detector.py and is covered by nothing. The predictors live in realtime/benchmarks/model_delay.py, the search task in realtime/runtime/search.py, the limits in realtime/safety/supervisor.py, realtime/runtime/front.py and realtime/runtime/config.py. ARCHITECTURE.md has a table of failure behaviour ("失效").

Wanted:
1. model_loss: the answers of the learned local planner do not arrive (this is also what a broken network to a GPU machine looks like). lost_map: the mapping half is silent for a while (it processes no packets and sends no guidance), as if its process hung or had been killed and restarted; afterwards it continues. detector_loss together with the search task. Add further kinds only if they correspond to something in the failure table that is not covered (for example a mapping process that starts anew from an autosave, a clock step of the camera, a LiDAR that delivers only half of its points).
2. realtime/benchmarks/fault_matrix.py: every kind with a short and a long duration, in office and crossing, several start poses (closed_loop_batch.start_poses), resumable through a JSON-lines log, --runs, --kind, --scene. Per kind it states the EXPECTED behaviour in the code (for example: how soon the command must be zero, whether the robot may go on moving, whether an operator has to arm again, whether the goal is reached afterwards) and checks it from the trace: arrived or not, contacts, time until the command was zero, distance walked while the fault was active, reasons given by the safety gate, needs re-arming. A violated expectation is a finding, not something to be hidden by a softer expectation.
3. For every violated expectation find the root cause. If the cause is a clear defect in the software, write a failing test and repair it with the smallest change; if the expectation was wrong, say why. Never loosen a safety limit to make a case pass.
4. Tests in realtime/tests/test_faults.py for the kinds that were not covered so far, together under 60 s.
5. Run the matrix with at least 3 start poses per case in the background (one process) and return the complete table in Chinese for BENCHMARKS.md, plus corrections for the failure table in ARCHITECTURE.md where the measured behaviour differs from what is written there.`,
  },
]

const results = await pipeline(
  TASKS,
  (t) => agent(t.prompt, { label: `do:${t.key}`, phase: 'Implement', schema: RESULT }),
  (r, t) => r && agent(common(t.key) + `You are the second pair of eyes. Another engineer has finished the task below in this working copy; the commits are on top of 3536d81 (git -C /home/user/wt/${t.key} log --oneline 3536d81..HEAD, and git diff 3536d81). Assume that something is wrong and try to prove it.

THE TASK WAS:
${t.prompt.slice(common(t.key).length)}

WHAT WAS REPORTED:
${JSON.stringify(r, null, 1)}

Check in particular: does the change do what is claimed (rerun the decisive commands, do not trust the report); behaviour in cases the author did not consider (other seeds, empty inputs, restarts, a new odometry session, a merged map, threads that end late); anything that makes the robot less safe or lets it move when it must not; tests that would also pass without the change (check by reverting the change in a scratch copy); claims that go beyond the evidence; needless code. Read the changed files completely.
Repair what you can prove, with a failing test first, and commit it. Revert parts that do not earn their place. Finally run the whole test suite once: bash ${O}/wt_test.sh /home/user/wt/${t.key} realtime/tests (about 3-6 minutes, in the background with a log).
Return the FINAL state of the work in the same form as the report, corrected where it was wrong: summary, findings, changes, all commits, evidence, the text for the documents and the open points. Say explicitly in the summary what you found wrong and what you changed.`, { label: `attack:${t.key}`, phase: 'Attack', schema: RESULT }).then((v) => ({ key: t.key, final: v, first: v ? undefined : r })),
)
return results