export const meta = {
  name: 'g1-review-new-code',
  description: 'Review of the 3200 lines added since 2cc65d7: maps and frames, search and semantics, motion and processes, benchmark honesty; findings verified by a second agent',
  phases: [
    { title: 'Find', detail: 'one reviewer per area' },
    { title: 'Verify', detail: 'a fresh agent tries to refute the findings of one area' },
  ],
}

const O = '/tmp/claude-0/s/952302915169/scratchpad'
const DIR = '/home/user/wt/review'
const COMMON = `Read-only review of code for a humanoid robot (Unitree G1: LiDAR-inertial odometry, coloured map, navigation, search for named things). CLAUDE.md is background: only its sections 2 (hard rules) and 3 (conventions) matter to you. Do not work on the project itself.

Frozen copy to read: ${DIR} (commit 3536d81). The change under review: git -C ${DIR} diff 2cc65d7..HEAD -- realtime (about 3200 added lines). Read ARCHITECTURE.md sections 3 to 6 for the intended behaviour. Do not edit anything in ${DIR}, /home/user/G1 or the other directories in /home/user/wt.
You may run small experiments: scripts in ${O}/review/<your area>/ (create it), started with
  bash ${O}/wt_run.sh ${DIR} /path/to/script.py args      (imports the code of the frozen copy)
  bash ${O}/wt_test.sh ${DIR} realtime/tests/test_runtime.py -k name
The machine has 4 cores that several others use: one process at a time, single commands below 5 minutes, no full closed-loop simulations unless a finding depends on it (then at most two short ones). No pushes, no installs, no deletions of files that are not yours.
`

const FINDINGS = {
  type: 'object',
  required: ['findings', 'covered', 'not_covered'],
  properties: {
    findings: {
      type: 'array',
      items: {
        type: 'object',
        required: ['file', 'line', 'severity', 'summary', 'failure_scenario', 'evidence'],
        properties: {
          file: { type: 'string' }, line: { type: 'integer' },
          severity: { type: 'string', enum: ['unsafe', 'wrong_result', 'crash_or_hang', 'misleading_claim', 'minor'] },
          summary: { type: 'string', description: 'The defect in one or two sentences' },
          failure_scenario: { type: 'string', description: 'Concrete inputs or sequence of events and what goes wrong' },
          evidence: { type: 'string', description: 'Quoted code or output of an experiment' },
        },
      },
    },
    covered: { type: 'array', items: { type: 'string' }, description: 'Files and functions read completely' },
    not_covered: { type: 'array', items: { type: 'string' } },
  },
}
const VERDICTS = {
  type: 'object',
  required: ['verdicts', 'new_findings'],
  properties: {
    verdicts: {
      type: 'array',
      items: {
        type: 'object',
        required: ['index', 'verdict', 'why', 'fix'],
        properties: {
          index: { type: 'integer' },
          verdict: { type: 'string', enum: ['confirmed', 'refuted', 'uncertain'] },
          why: { type: 'string', description: 'Decisive evidence: the experiment and its output, or the lines that prove or exclude it' },
          fix: { type: 'string', description: 'Smallest change that would remove it, and the test that would catch it; empty if refuted' },
          severity: { type: 'string', enum: ['unsafe', 'wrong_result', 'crash_or_hang', 'misleading_claim', 'minor'] },
        },
      },
    },
    new_findings: { type: 'array', items: { type: 'string' }, description: 'Defects noticed on the way that are not in the list, with evidence' },
  },
}

const AREAS = [
  { key: 'maps', text: `AREA: maps and frames. realtime/runtime/map_server.py, runtime/stored.py, runtime/messages.py, mapping/consistency.py, mapping/backend.py, mapping/global_grid.py, cpp/src/color_map.cpp (new parts) and bind_color_map.cpp, benchmarks/relocalisation.py, and the tests in tests/test_runtime.py.
Look for: transforms applied in the wrong direction or twice, or forgotten for one of the layers when two maps are joined (coloured voxels, grid, things, pose graph, goals, search state, viewer); the order of events around join, resume, new_session, restart of the control or the mapping process; saving while something changes, partly written files, loading of maps with other settings; the evidence that decides whether an old map is recognised (what happens with few points, glass, an empty map, a map of one keyframe, a robot that stands still for long); memory that grows without bound; races between the worker thread that writes maps and the loop.` },
  { key: 'search', text: `AREA: search and semantics. realtime/runtime/search.py, semantic_memory/coverage.py, semantic_memory/objects.py, semantic_memory/resolve.py, vision/open_vocabulary.py, simulation/detector.py, and tests/test_search.py.
Look for: states that can never be left or oscillate; time-outs that restart themselves; goals that are requested although the robot is not allowed to move or while a person has taken over; what happens when the detector dies, answers late, answers for an old session or with other weights; things merged that are different or split that are the same; removal evidence that condemns a thing that is only hidden; positions computed from depth at the border of a thing; numerical trouble (empty arrays, NaN, zero norm); memory that grows without bound; protocol errors of RemoteDetector (process death, partial messages, blocking the mapping loop); assumptions that hold only in the simulated detector.` },
  { key: 'motion', text: `AREA: motion, safety and processes. realtime/navigation/navigator.py, navigation/reanchor.py, runtime/front.py, runtime/core.py, runtime/processes.py, runtime/app.py, runtime/config.py, simulation/closed_loop.py, simulation/live_robot.py, visualization/live.py, visualization/viewer.html, tests/test_safety_and_planner.py.
Look for: any way in which the robot moves although it should not (stale route, goal of an earlier session, a goal that was cancelled, a restarted process, arming by accident, a request from the browser); the rules for learned trajectories (validity by age, clearance rule for the first half metre, weight) with odd inputs; the new last-turn behaviour near obstacles and people; blocking calls or locks in the control threads; dead threads that nobody notices; requests that are answered twice or never; differences between the lock-step simulation and the real processes that would hide a defect; security of the HTTP viewer (who may send goals?).` },
  { key: 'claims', text: `AREA: honesty of the measurements. realtime/benchmarks/model_delay.py, find_object.py, relocalisation.py, semantic_objects.py, simulation/detector.py against what BENCHMARKS.md (sections 4 and 8), STATUS.md, RESEARCH_IDEAS.md (section 6 and 7) and research-log.md (entries 42 to 50) claim.
Raw records: ${O}/md/eval.jsonl (office), ${O}/md/eval_crossing.jsonl, ${O}/md/eval_crossing3.jsonl, ${O}/fo/multi2.jsonl, ${O}/relo2/score.json, ${O}/near/*.npy with ${O}/near_real.py and near_split.py.
Look for: numbers in the documents that do not follow from the records; truth of the simulation that leaks into the software under test or into the predictor; start poses that were also used for tuning; success criteria that hide failures (time-outs, contacts, falls); comparisons that are unfair between the variants (different lookahead, weights, time budgets); statistics that do not carry the wording ("no difference", "insensitive"); the pure-pursuit delay bound tau_c = 0.52 L/v (rederive it: characteristic equation of pure pursuit with dead time on a straight line, and compare with the simulated results); claims without the label simulation; statements about real hardware that were never measured.` },
]

const out = await pipeline(
  AREAS,
  (a) => agent(`${COMMON}
${a.text}

Report only defects that you can support with code or an experiment; at most 12, the most serious first. For each one, give the concrete sequence of events that leads to the wrong behaviour. No remarks about style, naming or missing features. If you find nothing serious, say so; do not fill the list.`, { label: `find:${a.key}`, phase: 'Find', schema: FINDINGS }),
  (r, a) => r && r.findings.length && agent(`${COMMON}
${a.text}

Another reviewer reported the findings below for this area. Try to REFUTE each of them: read the code around it completely, look for the guard that the reviewer overlooked, and where possible reproduce the failure with a small script. "confirmed" needs a reproduction or an argument without gaps; otherwise say "uncertain". Correct the severity where it is exaggerated.

${r.findings.map((f, i) => `[${i}] ${f.severity} ${f.file}:${f.line}\n${f.summary}\nScenario: ${f.failure_scenario}\nEvidence: ${f.evidence}`).join('\n\n')}`, { label: `verify:${a.key}`, phase: 'Verify', schema: VERDICTS })
    .then((v) => ({ area: a.key, findings: r.findings, covered: r.covered, not_covered: r.not_covered, verdicts: v })),
)
return out