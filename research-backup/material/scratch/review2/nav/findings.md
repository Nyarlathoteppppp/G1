# Review of navigation/search changes (99f93ec..f74d335)
Thu Dec 24 08:01:46 UTC 2026

## F1 (confirmed, regression of c620fd0): in a hallway of up to 1.2 m the search says "not_found" after 8 s without looking behind itself
- realtime/semantic_memory/coverage.py:145 (and :140, clearance 0.55 m in CoverageConfig:26)
- What happens: every viewing place, now also the robot's own position, needs 0.55 m to the next obstacle. In a hallway up to about 1.2 m wide no
  cell has that, next_view returns None, the frontiers are used up, and ObjectSearch ends with NOT_FOUND. The robot has not turned once, 8 m of mapped
  surface (62 %) have never been in a picture; the result does not mention it. A turn on the spot needs only 0.395 + 0.03 m.
- Reproduce: bash wt_run.sh /home/user/wt/r_nav review2/nav/hall_search2.py 1.1      (also 1.0, 1.15, 1.2 with seed 1)
  new code: 1.0/1.1/1.15/1.2 m -> not_found after 8 s, largest turn 6..23 deg. Old rule (exp copy, NO_ROOM_RULE=1): found in 22..27 s, 4 of 4. At 1.3 m both find it.
- Likelihood: every home hallway (0.8-1.2 m) in which the robot stands when it gets the order, or through which it is walking when it has nothing else to look at.
- Smallest fix: for the robot's own place ask for the room of a turn, not of comfort: esdf >= 0.43 (hull 0.395 + margin 0.03), and use the same limit for all places when
  none has 0.55; do not report NOT_FOUND while _look_around knows unseen surface (report UNCONFIRMED instead).

## F2 (confirmed, regression of 400cde0): a door that was closed since the last visit, 4.5-6.2 m away: the task fails after 15 s without a step, although another door is open
- realtime/navigation/navigator.py:361 with _only_along (:435-444); counterpart global_grid.py:140-143 (override_radius 4.5 m, snapshot/_stamp)
- What happens: newer observations replace old free cells of the global grid only within 4.5 m of the robot, but the local map reaches 6.4 m. The route therefore leads through the closed door.
  In the local field the closed door cuts the strip of 0.5 m along the route, everything else behind the wall is unknown = closed -> cost_to_go is inf at the robot. to_go never falls below
  _best = inf, so _best_t stays -inf: "no progress" at once, 6 recoveries back to back (turns on the spot), FAILED after 15 s. The robot never gets within 4.5 m, where the route would change.
- Reproduce: bash wt_run.sh /home/user/wt/r_nav review2/nav/closed_door.py 5.5
  new: mode failed 15.3 s after the order, end (2.38,-0.17). Rule off (exp copy, NO_ROUTE_RULE=1): arrived after 24.3 s through the second door.
- Likelihood: map reuse / longer runs with doors, carts, barriers that change - a main use of the system; needs the robot to stand 4.5-6.2 m from the change when the order comes (or to stop there).
- Smallest fix: when the closed field is inf around the robot, use the field of the open state for this step (fall back to the old rule); better in addition: override_radius >= reach of the local window for
  cells that the live patch sees as obstacle.

## Checked and found correct (each compared with the same code and the single rule switched off, exp copy)
- Rule 2 (tight places): kinematic robot through doors of 0.65/0.70/0.75/0.80 m, wall 0.1-0.4 m thick, 170 random starts: all arrive, no recovery, times identical (door_sweep.py).
  240 starts in contact or < 0.03 m from a wall, corner, table edge, all arrive, same times; standing crosswise in a 0.8 m door or 0.9 m hallway (400 starts): all arrive, 11 of 320 need one recovery
  instead of 2 of 320 (+6 s each), but the contact gets at most 2 cm deeper instead of 4 cm (tight_sweep.py). Harmless.
  Next to a walking person, robot 0-0.03 m from a wall: same contacts (all while the robot stands), same gaps (tight_person.py, 60 runs).
- Rule 3 (last turn watched): 31 goals with random headings in an empty room, full simulation: no recovery, no failure (turns_open.py 0 400).

## F1, addition: corridors of 1.2-1.5 m are hit by chance
- hall_places.py (next_view called directly, 300 random positions of the map grid and of the robot per width): no viewing place in 100 % of the cases up to 1.1 m, 56 % at 1.2 m, 34 % at 1.3 m,
  17 % at 1.4 m, 8 % at 1.5 m, 0 % from 1.6 m. Old rule: 0 % everywhere. Reason: the other places lie on a raster of 0.5 m, but the strip with 0.55 m on both sides is only (width - 1.1 m) wide.
  So a lower limit for the robot's own place alone is not enough for places further along the corridor; use the finer raster or a lower clearance there too.

## F3 (confirmed, low likelihood): a HOLD resets the clock of "no progress" instead of stopping it; with a HOLD every few seconds the robot pushes for ever
- realtime/navigation/navigator.py:291-292 (`_best_t = now`, `_recovery = None` for every tick with free False)
- Reproduce: HICCUP=5 bash wt_run.sh /home/user/wt/r_nav review2/nav/glass.py 1 120 2.0 2.98   (goal 0.4 m behind a pane that the LiDAR does not see, scans stop for 0.5 s every 5 s -> lidar_timeout -> HOLD)
  new: 107 s at the pane, commanded forward all the time, mode "goto", no recovery, no failure, no message. Rule off (NO_FREE_RULE=1): "no progress" 6 s after the contact.
  Without hiccups the rule works: "no progress" after 6 s (glass.py 0 90 2.0 2.98); above 0.25 m/s the gate latches with not_following_commands (glass.py 0 60).
- Likelihood: low, needs both a contact that nobody sees at less than 0.25 m/s and a HOLD at least every 6 s (overloaded Orin, scans later than 0.3 s in more than 2 % of the cases).
- Smallest fix: move the clocks by the time that passed since the last step (`_best_t += dt`, `_blocked_since += dt`, start of the recovery += dt) instead of setting them to now.

## F2, addition (confirmed): it needs no door. A thing 1.2 m wide on a known route in an open hall of 6.4 m is enough
- new_box.py 1.2 5.3: hall completely known; while the robot is away a cart 1.2 m wide is put on the route, 5.3 m from where the robot stands when it gets the goal; > 2 m of KNOWN free floor on both sides.
  new: "failed" 15.3 s after the order, no step made, end (2.55,-0.10). Rule off (NO_ROUTE_RULE=1): arrived after 24.2 s.
- Reason: the shadow behind the thing is wider than the strip of 0.5 m to each side of the route. The exit point of the route lies in the shadow, so the open strip there is an island: closed unknown cells between it and
  the known free floor beside the shadow. A repair that only looks at doors/walls does not cover this one; the fallback "field is inf at the robot -> compute it with the open state" does.
- Likelihood: high for a robot that comes back into rooms it knows (carts, chairs, two people who stand and talk, parked things) and gets its goal 4.5-6.2 m away from them.
- Limits of F2: 0.8 m and 1.0 m wide things at 5.3 m are passed (new_box.py 0.8 5.3 / 1.0 5.3). A robot that is already WALKING when the thing comes into the 4.5-6.2 m band is not affected: it keeps its
  velocity until it is within 4.5 m (corner_box.py 1.6 5.0 and 5.6, closed_door.py 6.6 and 9.0: all arrive). Only a goal that is given while the robot stands in this band fails.
- Rule 3 with the limits for first steps (0.2 m/s, 0.3 rad/s): 19 goals with headings, full simulation: no recovery, no failure (turns_open.py 1 400 0.3 0.2). Kinematic robot with creep, sway and a goal that is
  moved by map corrections (turn_sweep.py): the new watch causes fewer needless recoveries than the code without it (e.g. 3 instead of 7 of 80, 25 instead of 43 of 60 with a slow robot), because the clock is now set on in the turn.

## F4 (confirmed, minor): somebody who moves within 2.5 m switches the watch over the last turn off, also when the person is not in the way
- realtime/navigation/navigator.py:349-350 (`or somebody` sets `_best_t` in every step; `somebody` line 336: any track faster than 0.25 m/s within 2.5 m)
- What happens: the goal needs a heading for which a 0.8 m doorway has hardly room. Without people "no progress" starts after 6 s, one recovery (a step away) and the robot arrives after 15-20 s. With a person who walks to
  and fro in the next room, 1.9 m away and never in the way, the robot stays in the doorway in mode "goto", note "final turn", 0 recoveries, for 96 s and 95 s (end of the run) and 43 s in three seeds.
- Reproduce: bash wt_run.sh /home/user/wt/r_nav review2/nav/turn_people.py 0.80 1 0 120     and for comparison ... 0.80 0 0 120
- Not a regression (before dd03143 the last turn had no watch at all), but the new watch does not work where people are. More frequent once viewing places in narrow hallways are allowed again (F1).
- Likelihood: low to medium; needs a goal with a heading in a narrow place (door, hallway < 1 m) and people who keep moving nearby.
- Smallest fix: let `somebody` hold the clock for a limited time only (e.g. at most 20 s per goal or since the last real progress), or for the last turn only when the person is nearer than about 1.2 m.
- Rule 2, backing off into something unseen: switched on 0.42 m in front of a table with a low box (0.25 m, not visible from there) 0.55 / 0.75 m behind the robot, three goals, full simulation: no contact, at most 0.13 m backwards,
  identical with and without the rule (low_behind.py).
- Cost of _only_along: 1.1 ms (median) beside 14 ms for the field (time_only_along.py).

## F2, second addition (confirmed): two people who stand side by side and talk are enough
- two_people.py 1.3 5.3: the hall of new_box.py (6.4 m wide, all known), two people come and stand on the route while the robot is away, 1.3 m wide together, 5.3 m from the robot when it gets the goal.
  new: "failed" 15.0 s after the order, no step made. Rule off: arrived after 24.1 s.
- F3 also reproduced without a simulation: hold_resets.py (held for 0.5 s every 4, 5 or 6 s: no recovery, no failure in 120 s; never held or every 7 s: first recovery after 6-7 s, failed after 48-58 s).
