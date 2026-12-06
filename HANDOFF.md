# Handoff: CSE 276A HW5 (roomba-like coverage system)

Last updated 4 Dec 2026 (Pacific). HW4 and HW3 are below, kept for reference; HW5 is the
active work.

## HW5: coverage system in an 8x8 ft arena (due Sun 6 Dec 2026, before midnight)
`hw5-2026.pdf`: build a "roomba"-like system that navigates a 10 ft x 10 ft arena (the assignment's
figure) with edge landmarks and demonstrates area coverage; **the user is working with an 8 ft x
8 ft space instead** (reusing HW3/HW4's arena footprint), so everything below is sized for 8 ft
(2.4384 m), not 10 ft. Reuses known-map localization from HW2-4 (not SLAM) for situation
awareness; the robot cannot sense walls/obstacles, so **virtual boundaries** through localization
stand in for that. Subsumption suggested as an architecture.

**Code written this session:**
| Item | State |
|---|---|
| `landmarks_hw5.txt` | **New.** Reuses the same 12 physical AprilTags already printed for HW4 (ids 0-11, 36h11, 0.1435 m — no new printing), repositioned 3 per wall, quartering each 8 ft (2.4384 m) wall into 4 equal 2 ft (0.6096 m) segments (tags at the 2/4/6 ft marks — every gap, corner-to-tag or tag-to-tag, is the same 2 ft), facing inward. **The user has placed these and run the robot against them** (see "Robot run 1" below) — treat as physically placed, though not yet tape-measured/confirmed against the file. |
| `apriltag_ros/cfg/tags_36h11.yaml` | **Unchanged** — already defines ids 0-11 at the right size, no rebuild of that package needed. |
| `tools/coverage_planner.py` | **New, working.** Standalone boustrophedon (lawnmower) sweep planner, modeled on HW4's `tools/planners.py`. `tools/.venv/bin/python tools/coverage_planner.py --start 0.35 0.35 0` writes `waypoints_hw5_coverage.txt` (8 waypoints, 8.69 m, 4 lanes at default 0.5 m spacing inside a 0.35 m margin, in the 2.4384 m arena) and `report_hw5/figures/coverage_plan.png`. Re-run with different `--margin`/`--lane-spacing`/`--start` as needed — this is a pure Mac-side/data-file change, no `colcon build` needed on the robot, just `git pull` (waypoints are read from a plain file at runtime, not compiled in). |
| `robot_control/robot_control/closed_loop_follower.py` | **Extended, built and run on the robot — works as designed.** Two new optional ROS params, `arena_size` (default 0 = disabled, so HW2-4 runs are unaffected) and `boundary_margin` (default 0.35 m). New `outside_boundary()`/`avoid_boundary()` methods, checked at the top of `go_to()`'s per-step loop: if the fused pose estimate is within `boundary_margin` of a wall, it turns toward the arena centre and drives back inward instead of advancing the coverage plan, logging a new CSV event `boundary_avoid`. This plus the existing `search()` behavior gives a 3-layer subsumption stack (boundary-avoid > search/reacquire > coverage advance) for the report. **Confirmed working in run 1**: triggered 4 times, each a correct detection near a wall with a clean recovery. |
| `hw5_tmux.sh` / `hw5_bundle.sh` | **New, both used successfully.** `./hw5_tmux.sh` launches the 4-pane layout (camera, apriltag, motor, follower) with the virtual-boundary params on, logs to `~/hw5_runs/logs/`; `./hw5_bundle.sh` packed run 1's logs + CSV fine. |
| `report_hw5/REPORT_PREP.md` | **New.** Architecture/subsumption-stack description, module table, the coverage-guarantee derivation for the optional 20% extra credit, a placeholder results table, and a "what's still needed" list — **update its results table and `coverage_run_trajectory.png` once a complete run exists** (run 1 was partial, see below). |

### Robot run 1 (5 Dec 2026): partial, not filmed, NOT re-recorded/kept for the report
`./hw5_tmux.sh` run from start (0.35, 0.35, 0°) with the 8-waypoint plan above. Bundle
`runs/bundle_20261205_212223.tgz` (log folder `logs/20261205_211314/`, CSV
`run_20261205_211355.csv`), both still only on the Mac under `runs/` (gitignored) —
**the user did not keep/intend this run as the final take, so nothing from it is in the report
yet; treat it as a diagnostic-only run.**

**Camera was healthy the whole time (steady 10 fps)** — the HW4 camera-lockup bug did not recur.

**Result: reached waypoints 1-4 (lanes 1-2 of 4), then lost localization heading to waypoint 5
and stopped itself cleanly via the existing `NoTagError` safety stop** (no crash, no runaway):
| Waypoint | Estimated error | Result |
|---|---|---|
| 1 (2.09, 0.35) | 0.0 cm, +0.0° | reached |
| 2 (2.09, 0.93) | 3.0 cm, −1.4° | reached |
| 3 (0.35, 0.93) | 0.0 cm, −0.1° | reached |
| 4 (0.35, 1.51) | 0.0 cm, +0.0° | reached |
| 5 (2.09, 1.51) | — | **never reached — lost** |

Driven 6.93 m of the planned 8.69 m, 294 s, 3403° of turning (almost all search sweeps, not
planned turns). **Root cause (diagnosed from `follower.log` + a `tools/plot_trajectory.py` replay,
not a new bug):** mid-room, roughly equidistant from every wall's tags, is the weakest point for
this tag-only stop-and-go localization — several search sweeps there (320°+ of turning each)
accumulated enough heading drift that even glimpsed tags were rejected by the filter's heading
gate (`rejected (heading off by ...)`, several ±100-170° mismatches), and the final full-circle
sweep found nothing at all. This is the same turn-calibration-drift failure mode already
documented in HW3/HW4's history below, not something the new HW5 code introduced.

**Both new HW5 behaviors (boundary-avoid, search/reacquire) worked exactly as designed** — this
was a good diagnostic run even though it didn't finish; it is just not being kept for the report.

**Mitigation decided and applied (5 Dec 2026):** re-ran `tools/coverage_planner.py --start 0.35
0.35 0 --margin 0.3 --lane-spacing 0.35` (was default margin 0.35 / lane-spacing 0.5), rewriting
`waypoints_hw5_coverage.txt` to 6 lanes / 13 waypoints / 12.94 m (was 4 lanes / 8 waypoints / 8.69
m) and `report_hw5/figures/coverage_plan.png`. Tighter lanes and a slightly smaller margin mean no
lane row sits as far into mid-arena no-tag territory as the old waypoint 4→5 lane did. **Pure
data-file change** — `git pull` on the robot is enough, no `colcon build` needed (waypoints are
read from a plain file at runtime).

### Robot run 2 (5 Dec 2026): failed on a boundary_margin/planner --margin mismatch — fixed, re-run gave run 3
`./hw5_tmux.sh` run right after the mitigation above, from the same start (0.35, 0.35, 0°), now
with the 13-waypoint plan. Bundle `runs/bundle_20261205_221415.tgz` (log folder
`logs/20261205_221240/`, CSV `run_20261205_221251.csv`), on the Mac under `runs/` (gitignored).
**User's report: it rotated in place at the start, then drove straight into the wall at tag 11.**

**Root cause, confirmed from the CSV and `follower.log`:** `hw5_tmux.sh` still hardcoded
`boundary_margin:=0.35`, unchanged from before the mitigation, while `coverage_planner.py` had
just been tightened to `--margin 0.3`. That makes the follower's own "too close to a wall" radius
(0.35 m) *wider* than the planner's safety margin (0.3 m) — so the planner's own start pose
(0.35, 0.35) and waypoint 1 (0.3, 0.3) sit inside the follower's boundary-avoid zone. The CSV
shows the robot landing on each of those points and immediately re-triggering `boundary_avoid`
(turn ~45° toward centre, back off), over and over, with long stretches of 40° search sweeps and
zero tag fixes (pure dead-reckoning) while it fights its own plan. Heading drifted freely during
that, and the log cuts off mid-drive on a 45° dead-reckoned heading with no further tag fix —
consistent with it drifting into the left wall near tag 11 rather than following the plan.

**Fix applied:** lowered `boundary_margin` in `hw5_tmux.sh` to **0.25 m** (must stay strictly
below the planner's `--margin`, not above it) and added a comment there calling that out so it
isn't missed again if the planner's margin changes. **Pure Mac-side script edit — `git pull` on
the robot is enough, no rebuild.** Not yet re-run.

### Robot run 3 (5 Dec 2026): failed on a different, pre-existing problem — margin reverted, not yet re-run
`./hw5_tmux.sh` run right after the `boundary_margin` fix above, same start (0.35, 0.35, 0°), still
the margin-0.3/lane-spacing-0.35 13-waypoint plan. Bundle `runs/bundle_20261205_223340.tgz` (log
folder `logs/20261205_223148/`, CSV `run_20261205_223205.csv`), on the Mac under `runs/`
(gitignored). **User's report: it rotated at the start, moved fine toward tag 3, then stopped near
tag 3, rotated a few times, and ended the run.** No more boundary-avoid thrashing — that part of
the fix worked.

**Root cause, confirmed from the log + a bearing calculation:** the robot drove straight (heading
≈0°, no turn needed since it was pointed right at the waypoint) along tag 3's wall toward waypoint
1 (2.1384, 0.3) using tag 3 fixes the whole way (r shrinking 2.25 m → 0.84 m). The last successful
fix was at (1.681, 0.298): tag 3's bearing *relative to the robot's heading* there is ~22°. One
more planned 25 cm drive took it to (1.931, 0.291) — relative bearing to tag 3 now ~34°, past the
camera's usable field of view (the code's own model caps a tag's obliqueness at `VIEW_MAX_ANGLE`
60° but the tag also has to land within roughly the ±25-32° half-FOV the camera actually sees;
nothing currently re-aims toward a tag just to keep it centred while driving straight at a goal
heading). Tag 3 dropped out, `search()` tried turning onto tag 3 again and then tag 6, found
nothing either time (likely the same close-range/oblique problem, since tag 3 was now only ~0.5 m
away — `VIEW_MIN_RANGE` is 0.30 m, so this is already close to where the view model itself breaks
down), then fell into a full blind sweep. During that sweep real tags (10, 11, 7, 8, 11 again) were
seen but **rejected by the localization heading gate** (`rejected (heading off by 69/72/-170/-168/
-136 deg)`) because 9 consecutive 40° blind turns let the dead-reckoned heading drift far more than
the filter's own turn-noise model expected — this is the **same turn-calibration-drift failure
mode already documented in HW3/HW4's history below** (actual turns run anywhere from 0.56× to
1.48× commanded between sessions), not a new bug. The full sweep found nothing usable and the
follower stopped itself cleanly via the existing `NoTagError` safety stop (no crash, no runaway).

**This is a corner/geometry problem specific to margin 0.3, not the lane-spacing change.** Replaying
the numbers for the *old, already-working* waypoint position (2.0884, 0.35) — i.e. the proven
margin-0.35 corner — gives a visibly smaller final approach bearing, and run 1 (which used that
margin) got through this same corner via a search recovery, while run 3 (margin 0.3) could not
recover at all.

**Mitigation applied:** reverted the planner `--margin` back to **0.35** (restores the
proven-working corner clearance) while **keeping `--lane-spacing 0.35`** (the original mid-arena
fix this session's work started from is still in effect). Re-ran `tools/coverage_planner.py --start
0.35 0.35 0 --margin 0.35 --lane-spacing 0.35`, rewriting `waypoints_hw5_coverage.txt` to **5 lanes
/ 10 waypoints / 10.43 m** (waypoint 1 is now (2.0884, 0.35), exactly the corner run 1 already
proved out) and `report_hw5/figures/coverage_plan.png`. `boundary_margin` in `hw5_tmux.sh` stays at
0.25 m (already strictly below 0.35, no change needed). **Pure data-file change — `git pull` on the
robot is enough, no rebuild.** Not yet re-run.

**Known residual risk, not fixed today (same class of bug as the HW3/HW4 turn-drift issue, already
documented, out of scope to fix under tonight's deadline):** the follower only turns to aim at the
*waypoint*, never to keep a corner tag centred while driving straight at it, so any near-corner
approach can still graze the edge of a tag's usable view. Run 1 already showed this *can* still
happen even at margin 0.35 (it had one dropout there too) but recovers via search when a second
tag is nearby; margin 0.3 removed that margin of safety. If run 4 fails at the same corner again,
the next lever is either enlarging `VIEW_MIN_RANGE`'s neighborhood of candidate tags in `search()`,
or making `next_motion()` bias heading toward the tag last used (not just the waypoint) during the
final approach — a real code change, not a parameter tweak.

**Next steps for the new session (in order):**
1. **Re-run `./hw5_tmux.sh` from the same start pose, this time filming it** (none of runs 1-3 was
   filmed, and the user wants a kept take). Camera is confirmed healthy, no lockup runbook needed
   going in. Watch the first waypoint (near tag 3's wall) closely — if it stalls/searches there
   again, that's the known residual risk above, not a new bug; stop and reassess rather than
   letting it run indefinitely.
2. **Bundle + diagnose the new run** the same way as runs 1-3 (`./hw5_bundle.sh` on the robot, scp to
   `runs/`, extract, `grep` the follower log for `=== reached`/`search:`/`boundary`/`Done`, and
   `tools/.venv/bin/python tools/plot_trajectory.py <csv> --waypoints waypoints_hw5_coverage.txt
   --landmarks landmarks_hw5.txt` for the trajectory plot) before deciding it's good enough to
   keep.
3. Once a complete (or acceptably good) run exists: tape-measure the true stop positions, copy the
   trajectory plot into `report_hw5/figures/coverage_run_trajectory.png`, fill in
   `report_hw5/REPORT_PREP.md`'s results table, write the report document and control-flow diagram,
   and build the code zip (same recipe as HW2-4).
4. **Deadline is Sun 6 Dec 2026, before midnight** — this handoff's timestamp is the same day.

## HW4 (reference; path planning: max-safety vs. min-time)

**HW4's own deadline (25 Nov 2026) has already passed; work continues anyway in this new
session as a direct continuation** (confirm with the user why/under what arrangement, if it
matters for scope — nothing in this repo explains a late-work allowance). **Both planned robot
runs now drive successfully end to end and reached their goals; report data is gathered and
committed. What's left: tape-measuring the true stop positions, filming video of a run, writing
the actual report document, and the code zip** — see "Status" and "What's still needed" below.
HW3's deadline (13 Nov) already passed too; HW3's own report fixes (video link, code zip) are
still open separately, see its section below.

## HW4: path planning in the 8x8 ft arena (reusing HW3's arena and HW2's known-map localization)
HW4 is **localization with a known map**, not SLAM — it reuses `closed_loop_follower.py` /
`localization.py` from HW2 unchanged, fed two different planned paths. No new ROS logic was
needed, only a new offline planner. See the approved plan for full reasoning:
`/Users/sohamlokhande/.claude/plans/continue-planning-the-above-ticklish-goblet-of-9dd93bcb-9e6d-482b-bfe4-6d8ac38c928f.md`.

**Status**
| Item | State |
|---|---|
| Arena | Reusing HW3's 8x8 ft (2.438 m) square, but the 8 edge tags (ids 0-7) are **repositioned** per the HW4 figure: clustered in pairs near each of the 4 corners (12 in in from the corner along each wall), not at the HW3 quarter-points. |
| Central "obstacle" | **Placed.** No physical box — 4 tags (8-11) mark the midpoint of each side of an 18 in (0.4572 m) virtual-obstacle square (within the assignment's 1x1-2x2 ft range), centered at arena-center (4 ft, 4 ft) = (1.2192, 1.2192) m, spanning 39-57 in on each axis, each facing straight outward along a cardinal direction (not diagonal). The planner treats this square as blocked regardless of there being a real box there. |
| New tags 8-11 | **Printed and placed.** The user printed `apriltags_8_11.pdf` (repo root); its 100 mm scale bar measured 94-96 mm, same scale factor as the original tags 0-7 print run, so **no change needed** to the 0.1435 m size already in the config. Mounted at each side-midpoint, facing straight outward (E/N/W/S). |
| `apriltag_ros/cfg/tags_36h11.yaml` | Updated to include ids 8-11, size 0.1435 (confirmed correct per the print-scale check above). Robot must `colcon build --packages-select apriltag_ros` (not just `robot_control`) to pick this up. |
| `landmarks_hw4.txt` | Tags 0-7 at their new corner-clustered positions, tags 8-11 at the virtual-obstacle square's 4 side-midpoints, cardinal facing. User placed everything at exactly these planned numbers with a tape, so this file should already be accurate — **not re-confirmed against a post-placement tape measurement**, worth double-checking if the debugging below doesn't turn up a software cause. |
| `tools/planners.py` | **New, working.** Two planners sharing one obstacle/robot-radius model: max-safety (occupancy grid + BFS distance transform + Dijkstra weighted by `1/clearance`) and min-time/distance (visibility graph over the inflated obstacle's corners + Dijkstra). Verified end to end on the Mac (no ROS): `tools/.venv/bin/python tools/planners.py --start 0.4064 0.4064 45 --goal 2.032 2.032 45` writes `waypoints_hw4_safety.txt`, `waypoints_hw4_time.txt` and `report_hw4/figures/{safety,time}_plan.png`. |
| Waypoints files | Generated at the repo root with start (16 in, 16 in, 45°) = (0.4064, 0.4064, 45°) and goal (80 in, 80 in, 45°) = (2.032, 2.032, 45°) — adjust and rerun `planners.py` if the real obstacle/start/goal differ from the plan once placed. **Important:** these files must stay pure `x, y, theta` lines with no `#` comments — `waypoint_follower.load_waypoints` (used by `closed_loop_follower`) does not strip comments, unlike `ekf_slam.load_path`. |
| `hw4_tmux.sh` | **New**, modeled on `hw2_tmux.sh`: `./hw4_tmux.sh safety` or `./hw4_tmux.sh time`, same 4-pane camera/apriltag/motor/follower layout, logs to `~/hw4_runs/logs/`. |
| `hw4_bundle.sh` | **New**, modeled on `hw2_bundle.sh`/`hw3_bundle.sh`, not yet pushed/pulled onto the robot. Packs the newest `~/hw4_runs/logs/*/` folder plus the newest `~/hw2_runs/run_*.csv` (closed_loop_follower's CSV output path is unchanged from HW2) into `~/hw4_runs/bundle_<time>.tgz` and prints the `scp` command, same pattern as before. |
| Robot runs | **Both done and successful.** `./hw4_tmux.sh safety` and `./hw4_tmux.sh time` were each run once from the start X on 25 Nov 2026, after the camera fix below. Both reached their goal waypoint, 0 rejections, steady 10 fps camera/apriltag throughout. See "Robot runs: results" below for the numbers. |
| Report (`report_hw4/`) | `report_hw4/REPORT_PREP.md` (committed `417d7fe`) holds everything gathered so far — arena/landmark tables, both planner algorithms in near report-ready prose, a results table comparing the two runs, and an explicit "what's still needed" list (copied into this handoff below). All 4 figures exist in `report_hw4/figures/`: `safety_plan.png`, `time_plan.png` (planned paths) and the new `safety_run_trajectory.png`, `time_run_trajectory.png` (actual driven trajectories). **The report document itself is not started.** |
| Video / code zip | Not done. |
| Uncommitted deletions | The working tree has 10 files deleted but not yet committed: `ground_truth_hw3.txt`, `hw2_bundle.sh`, `hw2_tmux.sh`, `hw3_bundle.sh`, `hw3_tmux.sh`, `landmarks.txt`, `path_hw3_octagon.txt`, `path_hw3_square.txt`, `waypoints.txt`, `waypoints_hw2.txt`. **The user confirmed these deletions are intentional** (cleanup of old HW2/HW3-specific files now superseded by HW4's own `hw4_*`/`landmarks_hw4.txt` equivalents), but did not ask to commit them — they're still sitting in `git status` as pending deletions. Ask the user before committing them, since the new session won't have this conversation's confirmation. |

## Camera lockup bug (found and fixed, 25 Nov 2026) — keep this runbook, it can recur
The first robot run (`./hw4_tmux.sh safety`) rotated in place for a full 360° sweep and stopped
with `NoTagError`. Diagnosis from the bundled `follower.log`/`camera.log` (see conversation
history for the full trace) found the real cause was **not** a tag/config/placement issue, but
the camera never producing frames at all (0.0 fps the whole run): `robot_vision_camera_node`'s
GStreamer pipeline failed with `Unable to set the pipeline to the playing state`, because a
leftover `robot_vision_camera_node` process from a prior run was still holding `/dev/video0` open
(`v4l2-ctl --list-devices` showed `Failed to open /dev/video0: Operation already in progress`).

**Root cause:** the hardware camera service (`cam-server`, a Qualcomm system daemon on the
RubikPi, separate from any ROS node) needs a clean session close. Killing the stuck ROS node
with `kill -9` or launching a new camera node too soon after a kill can leave `cam-server` in a
state where a new session either gets throttled to ~2 fps (observed once) or fails outright with
`cam-server: StartCamera: Can't start Camera!!` (observed on a second attempt, even after a full
reboot). A plain reboot alone did **not** reliably fix it on its own — the fix that actually
worked was waiting ~10 s between killing the old camera process and starting a new one.

**Runbook — run on the robot whenever the camera fails to produce frames:**
1. `ps aux | grep robot_vision_camera` — find any leftover `robot_vision_camera_node` PID.
2. `kill <pid>` (plain SIGTERM, not `-9`, so `cam-server` releases the session cleanly).
3. `ps aux | grep robot_vision_camera` again — confirm it's actually gone.
4. `sleep 10` — let `cam-server` release the hardware session.
5. `v4l2-ctl --list-devices` — confirm no `Operation already in progress` error.
6. Sanity-check before the real run: `ros2 launch robot_vision_camera robot_vision_camera.launch.py image_rectify:=true &` then `sleep 5 && ros2 topic hz /camera/image_raw` for ~15 s — expect ~10 fps, not ~2.
7. Stop the test cleanly (Ctrl-C the `hz` check, then `kill %1`), `sleep 10` again, then launch the real `./hw4_tmux.sh <mode>`.

If this recurs and the wait doesn't fix it, the next thing to check is whether `cam-server`
itself (not just the ROS node) can be restarted as a system service.

## Robot runs: results (both from the same start pose (0.4064, 0.4064, 45°), goal (2.032, 2.032, 45°))

| | Safety run | Time run |
|---|---|---|
| Log bundle (Mac, gitignored) | `runs/bundle_safety_20261125_033650.tgz` | `runs/bundle_20261125_034145.tgz` |
| Run CSV | `run_20261125_033706.csv` | `run_20261125_034007.csv` |
| Goal estimate vs. planned (2.032, 2.032, 45°) | (2.014, 2.070, 45°) — 4.3 cm estimated error | (2.015, 2.024, 45°) — 1.9 cm estimated error |
| Distance driven | 2.88 m | **2.63 m** (shorter, as expected of the min-distance planner) |
| Total turning | 233° | 255° |
| Wall-clock time | 53 s | 53 s (not faster despite being shorter — see below) |
| Search sweeps needed | 1 | 3 |

**Reportable finding:** the time run drove a genuinely shorter path but took the same wall-clock
time as the safety run, because its tighter route past the obstacle corner produced worse
tag-view geometry at a couple of stops, forcing 3 search sweeps (vs. 1). Under this stop-and-go
controller, per-stop sensing/search overhead dominates total time, not raw path length — this is
a real result worth a sentence in the report's discussion, not a run failure. Full detail,
per-tag usage counts, and the planner algorithm write-ups are in `report_hw4/REPORT_PREP.md`.

## What's still needed before the HW4 report is complete
1. **Measure the true stop positions with a tape** for both runs (goal waypoint especially) —
   everything above is the filter's own *estimated* error, not measured ground truth.
2. **Video**: film the robot driving both paths. Check with the user whether the 25 Nov runs
   above were filmed; if not, re-run once more while filming (the setup now works reliably).
3. **Write the report document itself** — not started. `report_hw4/REPORT_PREP.md` has the
   architecture description, both planner algorithms (near report-ready prose), the results
   table, and the distance-vs-time discussion point, ready to turn into the actual report.
4. **Code zip**: same recipe as HW2/HW3 (`git archive` the implementation folders + `tools/`,
   strip comments/docstrings from own Python files, add the final PDF, exclude `__pycache__`).

## HW3 (reference; its own deadline already passed 13 Nov 2026)

**Deadline was Friday 13 Nov 2026, before midnight.** The assignment is `hw3-2026.pdf` and the lecture decks are `lec8a-2026.pdf` (Kalman filter / EKF) and `lec8b-2026.pdf` (SLAM). Kumaran's report draft is `CSE_276A_HW3.pdf`. All of these are in the repo root and untracked.

**HW3's own remaining focus (lower priority than HW4 right now): finish its report and submission (report fixes, video link, code zip). v3 comes later.**

HW2 is finished; see "HW2 (done)" at the end.

### Status at a glance
| Item | State |
|---|---|
| Arena and ground truth | Done. The tags are at the planned positions, which the user confirmed are the measured ground truth (`ground_truth_hw3.txt`). |
| SLAM code | **v2 on `main` is final for the report:** 25° turn pieces, TURN_GAIN 0.9, TURN_STD_FRACTION 0.35. v3 is on the **local** branch `hw3-v3` (commit `e68b974`), not pushed and never run on the robot. See "v3 (later)". |
| Square run | **Done: square run 3**, in `report_hw3/square_run3/`. The figures are a v2 replay. Error after loops 1/2/3: 16.2 / 6.9 / **9.4 cm** against the mark, 7.1 / 5.3 / **5.5 cm** best-fit; 0 rejections. **The robot drove it with older code** (46° turn pieces, `TURN_SCALE=0.8`, turn std 0.08). Only the filter in the figures is v2. |
| Octagon run | **Done: octagon run 4** (`bundle_20261113_221216`, v2 on the robot, `TURN_SCALE=1.0 DRIVE_SCALE=0.92 DRIFT=6`), in `report_hw3/octagon_run4/`. Error after loops 1/2/3: 19.2 / 13.8 / **14.0 cm** against the X, 10.8 / 4.5 / **3.8 cm** best-fit; 0 rejections; 7 of 8 tags. The uniform ~12 cm shift looks like start placement: the fitted start is (0.874, 0.602) against the X at (0.991, 0.667). **The user still hasn't measured where the X really is.** |
| Report data pushed | Commit `3d796dc` on `origin/main`: both run folders plus `report_hw3/diagnosis/failed_octagons_actual_vs_planned.png`. |
| Report | **Kumaran wrote `CSE_276A_HW3.pdf`.** It was reviewed on 24 Nov and needs the fixes listed under "Report review" below. |
| Video | **Missing.** The report has `https://youtu.be/TODO`. The user films the runs and uploads an unlisted video. |
| Code zip | **Not built yet.** Same recipe as HW2 (see "HW2 (done)"), built from `main`. |
| Lens-to-axle distance | Never measured. `CAMERA_OFFSET = 0.10` m is a guess; the replay can correct it with `--camera-offset`. |

## Report review (24 Nov): what's left to fix in `CSE_276A_HW3.pdf`
The algorithm equations (state, z, F, G, H, Σ₀), the noise values, the gate thresholds, the recovery rule, and Tables 3–5 all match the code and the summary JSONs. The report covers every section the assignment asks for. Still to do:

**Must fix**
1. **Video link:** replace `https://youtu.be/TODO` with the real link.
2. **Say how the square run was produced.** Section 2 describes 25° pieces and κ = 0.9, but the square run was *driven* with 46° pieces and turn scale 0.8 (see the log header in `report_hw3/square_run3/slam_20261113_062025.jsonl`). The square map is the final filter re-run offline on the logged motions and sightings. Suggested sentence: "The square run was recorded with an earlier version of the planner (turn pieces up to 46°, turn scale 0.8); the map and trajectory shown are the final filter (Section 2) re-run offline on that run's logged motions and tag sightings. The octagon run used the final code on the robot."
3. **Explain why the square's error rises in loop 3** (6.9 → 9.4 cm against the mark). The whole map rotated from −1.9° to −3.2° relative to the start frame while its shape stayed the same (best-fit 5.3 → 5.5 cm).
4. **Correct the sighting counts.** Square: tags 3/5/7 were seen **7/11/10** times and tags 0/2/4/6 **18–23** times (the report says 7–9 and 18–22). Octagon: 13–17 is correct (0:17, 2:15, 3:17, 4:14, 5:13, 6:17, 7:14).

**Should add**

5. **Estimated map vs ground truth** (assignment item 4). The square map is rotated about −3°, and its worst tags are 0 and 5 (15–17 cm). The octagon map has nearly the right shape (3.8 cm best-fit, 0.3° rotation) but is shifted by about 12 cm. Quote the fitted start pose (0.874, 0.602) against the mark at (0.991, 0.667).
6. **Calibration values:** drive scale 0.92, drift 6°/m, turn scale 1.0 (octagon) or 0.8 (square), and the HW1 command model in `calibration.py`.
7. **Name the detector:** `apriltag_ros` on rectified images from `robot_vision_camera`.
8. **Limitations paragraph.** The same turn command gave 0.56× to 1.48× the planned turn across sessions. That broke octagon runs 1–3, and it is why turns are split into 25° pieces with 35% turn noise. Use `report_hw3/diagnosis/failed_octagons_actual_vs_planned.png`.

**Small fixes**
- **Eq. 6:** write the heading noise as (4°/m)·|d|.
- **Eq. 5:** say that only the first 2 rows of H and R are used when ϕ is dropped beyond 2.2 m.
- **Figures 3a and 5a:** too small to read. Enlarge them or drop them.
- **Path clearance:** replace "0.60 to 2.0 m from the walls" with the real minimum clearances: 0.76 m for the square, about 0.67 m for the octagon (bottom wall).

**Next steps for the new session**
1. Help the user and Kumaran apply the fixes above. If the user gives the measured octagon X, replay with `--start X Y 0` into `report_hw3/octagon_run4/` and update Tables 3 and 5.
2. Build the code zip from `main` using the HW2 recipe (implementation folders only; comments stripped in the zip copy only; add the final PDF; exclude `__pycache__`). Name it like HW2's: `hw3_Soham_Lokhande_and_Kumaran_Karthik.zip`, in `/Users/sohamlokhande/dev/CSE276/`.
3. Only after submission: v3 (see "v3 (later)").

## What HW3 asks for (summary of `hw3-2026.pdf`)
1. An 8 ft × 8 ft arena (the minimum size) with 2 landmarks per side, and a measured ground-truth map with a sketch.
2. An EKF-SLAM system, as in the lectures. Landmarks are detected with off-the-shelf software (`apriltag_ros`).
3. The robot starts at an unknown pose with **no knowledge of the landmark positions or how many there are**. It drives (i) a square of n × n ft, then (ii) an octagon with side m ft.
4. Compare maps: transform the SLAM map into the world frame using the measured start pose, report the average landmark error, and say whether more loops help.
5. Report sections:
   - the algorithm: x and z; F, G, H; x₀ and Σ₀; Q and R; how new, out-of-view and reappearing landmarks are handled;
   - results for the square and the octagon;
   - how n and m were chosen, and the trade-offs;
   - the video link.
6. Plots of the estimated trajectory and the map, with **covariance ellipses** per landmark.
7. A zip of the code.

## Arena (8 ft = 2.438 m)
**Frame:** the origin is the bottom-left corner, +x runs along the bottom edge, +y up the left edge. Each tag sits on the edge line, at camera-lens height, facing inward. All tags are 36h11 and 14.35 cm, printed at the same 94% scale as before.

| Tag | Wall | Position (m) | Faces |
|---|---|---|---|
| 0, 1 | bottom | (0.813, 0), (1.626, 0) | +y |
| 2, 3 | right | (2.438, 0.813), (2.438, 1.626) | −x |
| 4, 5 | top | (1.626, 2.438), (0.813, 2.438) | −y |
| 6, 7 | left | (0, 1.626), (0, 0.813) | +x |

**Start marks.** The robot's **turning centre** (the midpoint between the drive wheels) goes on a taped X. The robot faces **+x**, along a taped line parallel to the bottom edge, pointing at the right wall (tags 2/3).
- **Square:** (0.762, 0.762), i.e. 30 in from the left edge and 30 in from the bottom.
- **Octagon:** (0.991, 0.667), i.e. 39 in from the left edge and 26¼ in from the bottom.

**What the start tag reading should be.** From the start pose, tag 2 should appear at forward f and left l (the camera offset is already included in f):
- **Square:** f = 1.68, l = +0.05. Measured in runs: f = 1.71–1.72, l = +0.08–0.09. Close; the ~4 cm in f is probably the lens offset.
- **Octagon:** f = 1.45, l = +0.15.
  - Octagon run 1 read 1.71 / 0.09: the robot was on the **square** mark by mistake (the user confirmed).
  - Octagon run 2 read **1.62 / 0.19**: about 13–17 cm too far back. Possibly the robot's front or camera, not its axle centre, was on the X. **Ask the user to re-check this.** Use the measured start pose when replaying.

**Paths.** The files are relative to the start pose. Both paths are 3.66 m long, run counter-clockwise, and are centred in the arena.
- `path_hw3_square.txt`: n = 3 ft (0.914 m).
- `path_hw3_octagon.txt`: m = 1.5 ft (0.457 m).

The robot never reads the tag map. `ground_truth_hw3.txt` is used only by the Mac tools.

## Code (v2, on `main`)
| File | What |
|---|---|
| `robot_control/robot_control/ekf_slam.py` | Pure-numpy EKF-SLAM, plus helpers shared by the robot node, the simulator and the replay (`fuse_look`, `next_motion`, `load_path`, `ellipse`). |
| `robot_control/robot_control/slam_follower.py` | ROS node `slam_follower`: stop-and-go along the path for N loops, an EKF update at every stop, writes `~/hw3_runs/slam_<time>.jsonl`. |
| `hw3_tmux.sh` | Robot launcher with 4 panes (camera, apriltag, follower, motor). Usage: `[TURN_SCALE=.. DRIVE_SCALE=.. DRIFT=..] hw3_tmux.sh square\|octagon [loops]`, or `hw3_tmux.sh noise [s]`. The follower is the **bottom-left pane**; press Enter there. |
| `hw3_bundle.sh` | Packs the newest run file and the newest log folder that has a `follower.log` into `~/hw3_runs/bundle_<time>.tgz`, and prints the scp command. |
| `apriltag_ros/cfg/tags_36h11.yaml` | IDs 0–7, size 0.1435. This is detector config only, not a map. |
| `tools/slam_replay.py` | Re-runs the EKF on a log and writes `_map.png` (start frame and arena frame, 95% ellipses), `_landmarks.png` (per-tag zoom for each loop), `_loops.png` and `_summary.json`. It prints the error against ground truth per loop, both with the measured start pose and with a best-fit (Kabsch) alignment. Options: `--start X Y THETA_DEG`, `--camera-offset`, `--kt` (extra factor on the turn gain), `--kd`, `--drift` (deg/m), `--noise` for noise logs. |
| `tools/slam_fit_motion.py` | Grid-fits turn scale, drive scale and drift by minimising the filter's mean NIS (normalized innovation squared). It uses no ground truth. |
| `tools/slam_measure_turns.py` | Measures actual turn angles directly, with no filter, from the change in tag bearing and yaw across a turn. |
| `tools/slam_sim.py` | Simulates a run and writes a log in the robot's format. Options: `--turn-bias`, `--turn-spread` (erratic turns: each turn is multiplied by a uniform factor in [1 − s, 1 + s]), `--seed`. |

**EKF design.** This is the report's "algorithm" section; give it to Kumaran.
- **State:** s = [x, y, θ, L1x, L1y, A1, …]. A_j is the direction tag j's face points. The map frame is the robot's start pose. x₀ = 0 and Σ₀ = 0 (3 × 3).
- **Motion, drive d:** x += d·cos θ', y += d·sin θ', θ += drift·|d|, where θ' = θ + drift·|d|/2. The Jacobian F is the identity on the landmarks, and Q is mapped into the state through W.
- **Motion, turn a:** θ += TURN_GAIN·a.
- **Measurement:** z = (f, l, φ), where f = cos θ·dx + sin θ·dy, l = −sin θ·dx + cos θ·dy and φ = A_j − θ. φ is not used beyond 2.2 m. H is in `predict_measurement`.
- **New landmark:** augment the state with L = p + Rot(θ)·z and A = θ + φ. The covariance comes from the Jacobians Gr and Gz, including the cross terms ("Strategy 2" in lecture 8b).
- **Out of view:** nothing changes; the landmark keeps its estimate and correlations.
- **Reappearing:** a normal update, which is the loop closure.
- **Gate:** Mahalanobis, χ² at 99.9%.
- **Lost-robot recovery:** after 2 looks in a row where every known tag is rejected, the robot pose covariance is inflated by (15 cm, 15 cm, 30°) and the update retried.
- **Other details:** the update uses the Joseph form. Each look takes the per-tag median of about 8 frames, needs at least 2 frames per tag, and ignores tags beyond 3 m.
- **Noise values:**
  - **R:** 1 cm + 2 cm/m for f and l; 3° + 5°/m for φ.
  - **Frame-to-frame jitter** measured in the noise test: 0.3 mm / 0.1 mm at 1.7 m. The real error is bias, ~4 cm at 1.7 m against the tape.
  - **Q:** drive 0.5 cm + 5%; heading drift 4°/m; turn 2° + TURN_STD_FRACTION·|a|.
- **Node parameters:** `turn_scale` and `drive_scale` make the robot command value/scale. `drift_deg_per_m` sets the filter's drift. `turn_gain` sets the filter's expected turn fraction, default `TURN_GAIN`.

## Runs (bundles in `runs/`, which is gitignored)
| Run | Bundle | Settings | Result |
|---|---|---|---|
| Noise test | `bundle_20261113_053954` | still on the square mark | Only tag 2 visible. Frame-to-frame jitter is sub-mm. |
| Square 1 | `bundle_20261113_054853` | v1 code | A turn came out 16° instead of 46°. Lost in loop 3. |
| Square 2 | `bundle_20261113_061255` | old code, scales 1.0 | 3 loops; ~26 cm against the mark, 3.9 cm best-fit. Its log folder in the bundle is from the wrong session. |
| **Square 3** | `bundle_20261113_062548` | old code (46° pieces), `TURN_SCALE=0.8 DRIVE_SCALE=0.92 DRIFT=6` | **Used for the report**, replayed with v2. 7 of 8 tags; tag 1 is never in view. |
| Octagon 1 | `bundle_20261113_064111` | old code, gain 0.75 | Placed on the square mark by mistake. Lost and left the arena. |
| Octagon 2 | `bundle_20261113_065225` | old code, gain 0.75 | Turns were 1.05× planned. At vertex 7 the heading innovation was −95°; lost, then Ctrl-C. |
| Octagon 3 | `bundle_20261113_212324` | v2, `TURN_SCALE=0.8` | Turns were 1.48× planned. Hit tag 2's wall in loop 2. |
| **Octagon 4** | `bundle_20261113_221216` | v2, `TURN_SCALE=1.0 DRIVE_SCALE=0.92 DRIFT=6` | **Used for the report.** 3 loops, 0 rejections. Turns were 1.23× planned against a filter gain of 0.9, so it was close to the limit. |

**Regenerating the report figures** (only if the filter or the start pose changes):
```
tools/.venv/bin/python tools/slam_replay.py report_hw3/square_run3/slam_20261113_062025.jsonl --start 0.762 0.762 0 --out report_hw3/square_run3/figures/square
tools/.venv/bin/python tools/slam_replay.py report_hw3/octagon_run4/slam_20261113_220705.jsonl --start 0.991 0.667 0 --out report_hw3/octagon_run4/figures/octagon
```

## Why the octagons failed (settled)
- **The turn gain changes between sessions.** Actual ÷ planned turn: 0.56× (squares), 1.05× (octagon 2), 1.48× (octagon 3, scale 0.8), 1.23× (octagon 4, scale 1.0). The likely cause is wheel slip or stalling at low turn power. The battery and the motor commands were ruled out.
- **Under-turning is harmless; over-turning isn't.** Each octagon vertex turns toward a new tag. If the robot over-turns, the mapped tag leaves the ±32° field of view before the new tag is added, so the new tag is placed with the wrong heading. The map rotates ~12° per vertex, the loop closure is rejected, and the robot drives off.
- **v2's fix:** 25° turn pieces, so a mapped tag stays in view and corrects the heading, plus a filter gain of 0.9 ± 35%.
- **Plots:** `report_hw3/diagnosis/failed_octagons_actual_vs_planned.png` (square 3 and octagons 2 and 3) and `report_hw3/octagon_run4/figures/octagon_actual_vs_planned.png`.

## v3 (later, branch `hw3-v3`, local only)
- **Learned turn gains:** kL and kR are added to the state (s = [x, y, θ, kL, kR, landmarks…]), with prior 1.0 ± 0.4 and a random walk of 0.03 per turn. In `predict_turn`, ∂θ/∂k = a.
- **Calibration wiggle:** `CAL_TURNS`, ±15° × 3 after the first look. The learned gain needs it: old logs, which have no wiggle, replay worse.
- **Stop when lost:** after `ABORT_FAILED_RECOVERIES = 2`, the follower raises `RobotLost`, stops the motors and logs `{'type': 'lost'}`.
- **Results so far:**
  - Sim: 0 recoveries for turn gains 0.56–1.48, median error 2–5 cm. Run it with `tools/slam_sim.py` (`--no-cal` turns off the wiggle).
  - Octagon run 4 replayed with v3: 10.4 cm against the X, 4.2 cm best-fit.
- **To test on the robot:** push the branch (ask the user first). Then on the robot:
  ```
  cd ~/ros2_ws/src/rubikpi_ros2 && git fetch && git switch hw3-v3
  cd ~/ros2_ws && colcon build --packages-select robot_control && source install/setup.bash
  TURN_SCALE=1.0 DRIVE_SCALE=0.92 DRIFT=6 ~/ros2_ws/src/rubikpi_ros2/hw3_tmux.sh octagon 3
  ```
  `git switch main` on the robot goes back to the report code.

## How the user works
- **Background:** a student, new to robotics. Wants step-by-step instructions, one step at a time, with the why. Give **exact robot commands**. Give positions in **cm and inches**.
- **Workflow:** edit on the Mac at `/Users/sohamlokhande/dev/CSE276/CSE276Robot` (no ROS installed there). Commit and push from the Mac; the robot pulls into `~/ros2_ws/src/rubikpi_ros2`.
- **End every message that changes robot code with the pull/build commands.** `--packages-select robot_control` is enough unless the apriltag config changes.
- **Robot:**
  - `ssh ubuntu@192.168.1.24`. The Mac is 192.168.1.12.
  - Foxglove at `ws://192.168.1.24:8765`, topics `/camera/image_raw/compressed` and `/detections`.
  - Harmless `systemd-journald` camera broadcasts appear in every tmux pane.
- **Calibration tool:** `ros2 run robot_control calibrate left|right|drive SECONDS`, with `motor_control` running.
- **Teammate:** Kumaran Karthik (`kumaran-3527`) writes the HW3 report. **Don't modify his `hw2` branch.**
- **Mac Python:** `tools/.venv/bin/python` (numpy and matplotlib).

## HW2 (done)
- **Status:** submitted. The final run is in `report_hw2/data/` and `runs/good_run_20261102_024506/`.
- **Report:** `report_hw2/report.tex`. The PDF `hw2_Soham_Lokhande_and_Kumaran_Karthik.pdf` is untracked in the repo root.
- **Zip:** `/Users/sohamlokhande/dev/CSE276/hw2_Soham_Lokhande_and_Kumaran_Karthik.zip`. Recipe:
  1. `git archive` the implementation folders.
  2. Strip comments and docstrings from our own Python files (check the AST is otherwise unchanged).
  3. Add the PDF, and exclude `__pycache__`.
- **Fixes carried into HW3:**
  - AprilTag reads compressed images (`image_transport: compressed`), giving 10 fps.
  - The turn calibration is the HW1 values: left 1.353 rad/s + 0.066 s, right 1.730 rad/s + 0.061 s.
- **Camera:** IMX219, run with `image_rectify:=true`; fx = 1012.8 at 1280 × 720.
- **Loose ends:** `CALIBRATION_PLAN.md` is from HW1 and out of date. `.DS_Store` is not in `.gitignore`.
