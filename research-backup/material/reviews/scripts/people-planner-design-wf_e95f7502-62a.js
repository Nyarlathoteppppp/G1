export const meta = {
  name: 'people-planner-design',
  description: 'Independent diagnosis, attack on the proposed design, bench fidelity audit and prior art for avoiding people who do not give way',
  phases: [
    { title: 'Analyse', detail: 'four independent readers: diagnosis, attack, bench audit, literature' },
  ],
}

const O = '/tmp/claude-0/s/952302915169/scratchpad'
const COMMON = `
You work on the local planner of a walking humanoid (Unitree G1, SIMULATION ONLY, no real robot) in the repository /home/user/G1 (branch claude/g1-realtime-navigation). READ-ONLY for you: never edit, build, commit or push anything in /home/user/G1 or in any directory under /home/user/wt or ${O}/final. Do not delete anything you did not create. Write your own scripts and copies only below ${O}/design/<your-topic>/ (create it).
The machine has 4 cores and three of them are busy with an evaluation: run at most ONE process of your own at a time, keep each run under about 2 minutes, and never touch processes you did not start. No GPU.
How to run Python against a code copy: \`bash ${O}/wt_run.sh ROOT script.py args\` or \`bash ${O}/wt_run.sh ROOT realtime.some.module args\` (module name without -m). ROOT is /home/user/G1 or the frozen snapshot ${O}/snap/blind (a copy with realtime/ inside; you may copy it to your directory and change the Python there; third_party is a symlink, never delete its target). Interpreter for plain analysis: /home/user/venvs/rt/bin/python.

THE PROBLEM. In the full simulation, scene "crossing" (realtime/simulation/world.py), two people walk to and fro across the way and never give way (walker_0 along x=4.0, y from -4.2 to 4.2 at 1.0 m/s; walker_2 along x=7.6 at 1.2 m/s; radius 0.22 m), a third walks in a circle and stops when the robot is within 0.9 m ahead of it. From 40 fresh random start poses the robot had 7 runs with contact and 3 falls. One run with contact (seed 1029) and one of two contacts in another (1031) happened before the safety gate let the robot move at about 6.2 s, which is a fault of the test. So 6 runs with contact and 2 falls remain. In every case the robot stood still or was already getting away; it never walked into anybody. Earlier tests from the start poses used during tuning showed no contact at all, so expect overfitting everywhere.
Relevant code: realtime/cpp/src/planner.cpp (plan_local; config in cpp/include/g1rt/planner.hpp), realtime/navigation/navigator.py (LocalNavigator.step, _blind_limit), realtime/cpp/src/local_map.cpp (track, find_blind_edges), realtime/safety/supervisor.py (last gate, slew limits), realtime/simulation/closed_loop.py (delays), realtime/tests/test_people.py.
EVIDENCE. ${O}/ped/c_{1009,1014,1031,1033,1036,1038}.pkl are recordings of the full simulation, one entry per planning call with the true poses, the tracks, and the table of all candidate commands (columns vx vy wz score goal heading clear miss min_clear risk dyn). \`/home/user/venvs/rt/bin/python ${O}/ped/brief.py ${O}/ped/c_1033.pkl 21.2 24.1\` prints one line per call (see the script). Contacts: 1009 at 8.14 s, 1014 at 23.02 s (falls), 1031 at 20.8 s, 1033 at 24.02 s, 1036 at 24.66 s (falls), 1038 at 20.45 s. ${O}/ped/full_1033.pkl with ${O}/ped/walkthrough.py shows a whole run second by second.
KNOWN FACTS, already measured, do not repeat them: the tracker follows people to within 0.06 m; after somebody turns round the velocity estimate has the right sign after about 0.3 s. The response of the simulated robot matches the planner's model except that it walks sideways at 0.77 of the command and backwards at 0.90. The planner predicted a contact 0.7-1.6 s before it happened and still chose to stand, and the command flipped between options. One real defect has just been fixed: the shadow of a walking person counted as a "blind corner" and limited the robot to 0.25 m/s whenever somebody was near (test_the_shadow_of_somebody_who_walks_by_is_no_blind_corner).
PLANAR BENCH. realtime/benchmarks/encounters.py runs the real navigator, planner and safety gate with a response model instead of the walking robot, about 2 s per run; ${O}/ped/variants.py compares settings (see its docstring), ${O}/ped/why.py prints how a contact came about. Baseline there: scene crossing 200 runs, 5 with contact (2.5 %); scene crowd 200 runs, 7 with contact (3.5 %), against 15 % in the full simulation.
Geometry: from the pelvis the robot reaches 0.395 m to the front, 0.31 m to the rear and 0.25 m to the side; it walks at most 0.5 m/s forward, 0.3 back and sideways (commands), acceleration limits 0.8 / 0.5 m/s^2; time constants 0.35 s; the command takes effect about 0.1-0.2 s after the scan.
Report facts you have checked yourself, with file:line or numbers; say clearly what is a guess. Your final answer is read by the engineer who will change the code, not by the end user.`

const DESIGN = `
PROPOSED DESIGN (yours to attack).
1. Today every candidate is one constant command, rolled out for 4.2 s against 13 velocity cases per person (weights sum to 1); risk = sum over cases of weight * (first contact) * clamp(1-(t-1.5)/3.6, .25, 1) * (0.6 if the robot stands at that moment), weight 8 in the score where one metre of progress counts 1. So a 12 % chance of contact is worth one metre.
2. New: "keep contact avoidable". A candidate is only committed for T1 (about 1.0-1.2 s: time to notice a change, delay, inertia). At T1 each velocity case is assumed to be known, and the robot may switch to one of about ten reactions (go on, stop, forward, forward-left/right, left, right, back, back-left/right) at full speed. A case counts as unavoidable if contact happens before T1 or under every reaction. Score += W * share of unavoidable cases, W about 30-50, and the old risk stays with a small weight (about 2) as a preference for commands without conflict.
3. The speed limit from blind corners becomes a soft cost as soon as somebody moves nearby, so that the robot may use its full speed to get out of the way.
4. Reactions are rolled out with the same dynamics, footprint and static obstacles; branch and bound: the reactions of a candidate are only evaluated if its other costs are below the best total so far.
5. Possibly two extra cases with small weight per person: turns round, stops.`

const DIAG = {
  type: 'object', additionalProperties: false,
  required: ['causes', 'proposal', 'quick_tests', 'surprises'],
  properties: {
    causes: { type: 'array', items: { type: 'object', additionalProperties: false, required: ['cause', 'evidence', 'contacts', 'confidence'], properties: { cause: { type: 'string' }, evidence: { type: 'string' }, contacts: { type: 'string', description: 'which of the six contacts it explains' }, confidence: { type: 'string', enum: ['measured', 'likely', 'guess'] } } } },
    proposal: { type: 'object', additionalProperties: false, required: ['summary', 'algorithm', 'why_it_would_have_helped', 'cost', 'risks'], properties: { summary: { type: 'string' }, algorithm: { type: 'string' }, why_it_would_have_helped: { type: 'string' }, cost: { type: 'string' }, risks: { type: 'string' } } },
    quick_tests: { type: 'array', items: { type: 'string' } },
    surprises: { type: 'string', description: 'anything in code or data that looks wrong, with file:line' },
  },
}
const ATTACK = {
  type: 'object', additionalProperties: false,
  required: ['failure_modes', 'verdict', 'simpler_alternative'],
  properties: {
    failure_modes: { type: 'array', items: { type: 'object', additionalProperties: false, required: ['situation', 'why', 'severity', 'test', 'remedy'], properties: { situation: { type: 'string' }, why: { type: 'string' }, severity: { type: 'string', enum: ['contact', 'freezing', 'slower', 'compute', 'minor'] }, test: { type: 'string', description: 'concrete numbers: positions, velocities, walls, and the wanted behaviour' }, remedy: { type: 'string' } } } },
    verdict: { type: 'string' }, simpler_alternative: { type: 'string' },
  },
}
const AUDIT = {
  type: 'object', additionalProperties: false,
  required: ['differences', 'main_reason', 'fixes'],
  properties: {
    differences: { type: 'array', items: { type: 'object', additionalProperties: false, required: ['item', 'evidence', 'effect'], properties: { item: { type: 'string' }, evidence: { type: 'string' }, effect: { type: 'string', enum: ['more contacts in the full simulation', 'fewer', 'none', 'unknown'] } } } },
    main_reason: { type: 'string' }, fixes: { type: 'array', items: { type: 'string' } },
  },
}
const LIT = {
  type: 'object', additionalProperties: false,
  required: ['works', 'novelty', 'numbers', 'advice'],
  properties: {
    works: { type: 'array', items: { type: 'object', additionalProperties: false, required: ['title', 'authors_year_venue', 'url', 'idea', 'relation'], properties: { title: { type: 'string' }, authors_year_venue: { type: 'string' }, url: { type: 'string' }, idea: { type: 'string' }, relation: { type: 'string' } } } },
    novelty: { type: 'string' }, numbers: { type: 'array', items: { type: 'string' } }, advice: { type: 'string' },
  },
}

phase('Analyse')
const [diagnosis, attack, audit, literature] = await parallel([
  () => agent(`${COMMON}
YOUR TASK (topic: diagnosis). Find out independently why the robot gets hit and what planner would have prevented it. Go through all six recorded contacts call by call: when was the contact still avoidable, by which command sequence (compute it with the response model of encounters.Body or the planner's own model, forward simulation of a few two- or three-phase manoeuvres), what did the planner choose instead, and which term of the score decided so. Then propose the best remedy you can think of; do not assume that small changes of weights are enough, and do not assume that they are not. Consider walls and narrow places, several people, people who really give way, and a budget of about 10 ms per plan on one core of a Jetson Orin NX.`, { label: 'diagnosis', phase: 'Analyse', schema: DIAG }),
  () => agent(`${COMMON}
${DESIGN}
YOUR TASK (topic: attack). Try to break this design before it is built. Look for situations in which it causes contact, freezes the robot, makes it dither, or takes too long to compute: corridors 1.2-2.0 m wide with somebody coming the other way, doorways, a person overtaking from behind, a person who walks beside the robot, groups of three, somebody who stands and then starts, a robot that is already within the safety distance, tracks that appear at 1.5 m, wrong tracks caused by clutter, a goal that lies on somebody's line, final turns and recovery manoeuvres (which call the same planner with a speed limit of zero), a dynamic obstacle that is slower than the robot. Work the numbers out; small Python prototypes of the avoidability test are welcome. Give concrete test cases with numbers.`, { label: 'attack', phase: 'Analyse', schema: ATTACK }),
  () => agent(`${COMMON}
YOUR TASK (topic: audit). The planar bench shows contact in 2.5 % of the crossing runs, the full simulation in 15 % (6 of 40, so the interval is wide). Find out what the bench leaves out that matters. Compare the same start poses: seeds 1000-1039 of the full simulation are in ${O}/final/r2/loop_crossing_*.txt (one JSON line per run) and ${O}/final/r2/loop/crossing_*.npz (trace columns: see simulation/closed_loop.py where trace is filled), the bench results for the same seeds in ${O}/ped/e_base_1000.jsonl. Note that the bench did not contain the "shadow of a person is a blind corner" defect, which the full simulation had; a run of the full simulation without the defect is in progress, output ${O}/ped/full/blind_crossing_1000.txt (appears line by line). Look at walking times, detours, how close to the lines of the walkers the robot waits, speed limits, lost tracks, hesitation, recoveries, final approach, the size and shape of the bodies that touch in MuJoCo versus the discs of the bench. Is the bench fair and correct in itself (read encounters.py critically, including the class Passer and the timing of Eyes, views and commands)?`, { label: 'bench audit', phase: 'Analyse', schema: AUDIT }),
  () => agent(`${COMMON}
${DESIGN}
YOUR TASK (topic: literature). Use web search (load WebSearch with ToolSearch; mode "standard" first, "extended" if thin; read pages with a web-fetch agent if needed) to find prior work on this idea and its closest relatives: inevitable collision states and probabilistic collision states, contingency planning and branch MPC, scenario trees, QMDP approximations for navigation among people, the freezing robot problem, velocity obstacles with response delay, safe interval path planning, humanoid or legged navigation among people. Which paper already does exactly "commit for T1, then assume the intention is known, and count the cases that no reaction can avoid"? Also collect numbers with sources that help to judge realism: walking speeds of people indoors, minimum distances and approach speeds in ISO 13482, ISO 13855 and ISO/TS 15066, how early pedestrians react to robots, how often they do not. Never include names, e-mail addresses or the repository name in queries. Report only what you have seen in the sources, with URLs; mark what comes only from a search snippet.`, { label: 'literature', phase: 'Analyse', schema: LIT }),
])
return { diagnosis, attack, audit, literature }