# HW5 report prep: coverage ("roomba") system — run writeup for the team

This is **not** the final submitted report — it is the complete writeup of the one kept robot
run (6 Dec 2026), with every metric, figure and raw log a teammate needs to write the actual
`hw5-2026.pdf`-format report, or to double-check anything here themselves. See
`REPORT_PREP.md` in this same folder for the architecture/module prose written before the run;
this file is the results side.

**Bottom line: the run succeeded end to end.** All 7 planned waypoints were reached, the robot
never left the arena (0 boundary-avoid triggers), and the driven path is a clean S-shaped
(boustrophedon) sweep matching the plan almost exactly — see `figures/coverage_run_trajectory.png`.

## 1. What this satisfies, against `hw5-2026.pdf`'s checklist

| Assignment item | Where it's covered |
|---|---|
| 1. 10x10 ft arena w/ edge landmarks, measured | We used the group's existing 8x8 ft (2.4384 m) arena (see `HANDOFF.md`), 12 AprilTags, 3 per wall. Positions in `landmarks_hw5.txt` (§5 below). **Not yet re-confirmed with a tape measurement after the run** — see "Still needed" at the end. |
| 2. Known-map localization for situation awareness + virtual boundaries | `robot_control/robot_control/localization.py` (Kalman filter fusing AprilTag sightings against the known map) + `closed_loop_follower.py`'s `boundary_margin`/`outside_boundary()` virtual-wall layer. |
| 3. What behaviors give coverage/avoidance | Three-layer subsumption stack: boundary-avoid > search/reacquire > coverage-advance. See the diagram, `figures/control_flow.png`. |
| 4. Implemented in ROS/Python | Yes — ROS 2 node `closed_loop_follower_node` + offline `tools/coverage_planner.py`. |
| 5. Control-flow diagram | `figures/control_flow.png` (generated fresh for this run). |
| 6. Video / graphical trajectory illustration | **Graphical: done** — `figures/coverage_run_trajectory.png`. **Video: ask the user** whether this run was filmed (the message said "I did run it this time" — confirm the file/link before writing it into the final report). |
| 7. (Extra credit) coverage guarantee | Derivation already written in `REPORT_PREP.md` §4; not repeated here. |
| 8. Report sections i-vi | This file + `REPORT_PREP.md` give i-iv and the data for v; vi (code) still needs the zip (see "Still needed"). |

## 2. Architecture (short version — full version in `REPORT_PREP.md` §1-2)

Known-map localization (not SLAM, like HW2/HW4), extended with a 3-layer subsumption stack,
checked in priority order at every stop:

1. **L1 — Boundary avoid** (new in HW5): if the fused pose estimate is within `boundary_margin`
   (0.35 m) of a wall, turn toward the arena centre and back off, instead of advancing the plan.
2. **L2 — Search/reacquire** (from HW2-4): if no tag was seen at a stop, turn toward the nearest
   map-predicted tag, then sweep in 40° steps up to a full circle if needed.
3. **L3 — Coverage advance** (default): stop-and-go one step along the precomputed boustrophedon
   sweep (`waypoints_hw5_coverage.txt`, from `tools/coverage_planner.py`).

See `figures/control_flow.png` for the full per-stop loop (look → fuse → L1/L2/L3 → act →
execute one motion → repeat).

## 3. The kept run — summary

| | |
|---|---|
| Date | 6 Dec 2026, run started 01:40:04 local (log timestamp), ~01:44 wall clock |
| Launcher | `./hw5_tmux.sh` (arena_size=2.4384, boundary_margin=0.25) |
| Bundle (robot → Mac) | `bundle_20261206_014423.tgz`, now at `report_hw5/data/` (CSV + all 4 logs) and in `runs/` (gitignored, local-only copy) |
| Log folder | `logs/20261206_013958/` |
| Run CSV | `run_20261206_014011.csv` |
| Start pose | (0.35, 0.35, 0°) |
| Plan | `waypoints_hw5_coverage.txt`: 4 lanes, 0.5 m spacing, 0.35 m margin, 8 waypoints incl. start, **8.69 m planned** |
| **Result** | **All 7 waypoints reached. 0 boundary-avoid triggers. 0 `NoTagError`/lost events.** |
| Distance driven | **9.02 m** (3.7% over the 8.69 m plan — normal search-turn/re-approach overhead, not drift) |
| Total turning | 1378° (includes 7 search-recovery turns, not just the ~720° of planned 90° turns) |
| Wall-clock time | **199.3 s** (3 min 19 s) |
| Camera health | Steady 10 fps the whole run; only benign MESA/driver-fd log lines, no lockup |
| Tag sightings used | 61 of 80 "look" stops saw ≥1 tag; the other 19 were search-sweep looks that initially saw nothing before a tag was reacquired |
| Heading-gate rejections | 3 (all tag 7, between waypoints 3→4); all recovered via a different tag or a retried look — did **not** cause a lost-robot event |

This is the run that should go in the final report; runs 1–3 (documented in `HANDOFF.md`) were
diagnostic-only and are superseded by this one, now that the underlying bug behind their
failures (`TURN_STD_FRACTION` far tighter than the robot's real turn repeatability, which made
the EKF reject valid sightings after search sweeps) is fixed — see `HANDOFF.md`'s "HW5" section
and commit `fc44e20` for that fix's detail.

## 4. Per-waypoint result (estimated — not yet tape-measured)

| Waypoint | Planned (x, y, θ) | Estimated (x, y, θ) | Position error | Heading error | Reached at |
|---|---|---|---|---|---|
| wp1 | (2.088, 0.350, 0°) | (2.089, 0.355, 0.0°) | 0.5 cm | +0.0° | t=24.7 s |
| wp2 | (2.088, 0.930, 90°) | (2.162, 0.933, 90.8°) | 7.4 cm | +0.8° | t=36.1 s |
| wp3 | (0.350, 0.930, 180°) | (0.351, 0.945, 177.2°) | 1.6 cm | −2.8° | t=69.5 s |
| wp4 | (0.350, 1.509, 90°) | (0.384, 1.500, 87.2°) | 3.5 cm | −2.8° | t=86.4 s |
| wp5 | (2.088, 1.509, 0°) | (2.088, 1.509, 0.0°) | 0.0 cm | +0.0° | t=134.2 s |
| wp6 | (2.088, 2.088, 90°) | (2.088, 2.088, 90.0°) | 0.0 cm | +0.0° | t=156.0 s |
| wp7 | (0.350, 2.088, 180°) | (0.350, 2.088, −179.1°) | 0.0 cm | +0.9° | t=199.3 s |

All errors are the filter's own estimate against the plan, not a tape-measured ground truth —
**the "Still needed" section below has the one remaining measurement step**.

## 5. Landmark map used (`landmarks_hw5.txt`, planned positions — reused HW4 tags)

12 AprilTags (36h11, 0.1435 m), 3 per wall, quartering each 8 ft (2.4384 m) wall into four
equal 2 ft segments, all facing inward:

| Tag | Wall | Position (m) | Facing |
|---|---|---|---|
| 0, 1, 2 | bottom | (0.610, 0), (1.219, 0), (1.829, 0) | +y (90°) |
| 3, 4, 5 | right | (2.438, 0.610), (2.438, 1.219), (2.438, 1.829) | −x (180°) |
| 6, 7, 8 | top | (1.829, 2.438), (1.219, 2.438), (0.610, 2.438) | −y (270°) |
| 9, 10, 11 | left | (0, 1.829), (0, 1.219), (0, 0.610) | +x (0°) |

## 6. Event timeline (search recoveries and the one rejection cluster)

The full timeline, recomputed from `data/follower.log` (times relative to run start):

```
    0.0s  === waypoint 1: (2.0884, 0.35, 0.0)
   23.9s  === reached waypoint 1: error 0.5 cm, +0.0 deg
   23.9s  === waypoint 2: (2.0884, 0.9295, 1.5708)
   35.3s  === reached waypoint 2: error 7.4 cm, -0.8 deg
   35.3s  === waypoint 3: (0.35, 0.9295, 3.1416)
   57.2s  search: turn +26.3 deg toward tag 11
   68.7s  === reached waypoint 3: error 1.6 cm, +2.8 deg
   68.7s  === waypoint 4: (0.35, 1.5089, 1.5708)
   71.5s  tag 7 (8 frames): rejected (heading off by +45 deg)
   75.8s  tag 7 (8 frames): rejected (heading off by +50 deg)
   82.5s  tag 7 (8 frames): rejected (heading off by +65 deg)
   85.6s  === reached waypoint 4: error 3.6 cm, +2.8 deg
   85.6s  === waypoint 5: (2.0884, 1.5089, 0.0)
  117.3s  search: turn -20.3 deg toward tag 4
  119.4s  search: turn +51.7 deg toward tag 5
  122.0s  search: sweep, turn +40 deg
  133.4s  === reached waypoint 5: error 0.0 cm, +0.0 deg
  133.4s  === waypoint 6: (2.0884, 2.0884, 1.5708)
  146.0s  search: turn +29.1 deg toward tag 6
  155.2s  === reached waypoint 6: error 0.0 cm, +0.0 deg
  155.2s  === waypoint 7: (0.35, 2.0884, 3.1416)
  184.2s  search: turn +21.9 deg toward tag 9
  191.4s  search: turn +27.6 deg toward tag 9
  198.5s  === reached waypoint 7: error 0.0 cm, -0.9 deg
```

**Notable: the wp4→wp5 leg** (crossing the mid-arena region that caused runs 1 and 3 to get
lost permanently, per `HANDOFF.md`) needed 3 search turns and one full 40° sweep this time —
but it fully recovered and reached wp5 with 0.0 cm estimated error. That recovery, where
earlier runs failed outright, is the direct, observable effect of the `TURN_STD_FRACTION`
fix (0.06 → 0.35) committed in `fc44e20`: the filter no longer rejects a correctly-seen tag
just because several blind search turns drifted the dead-reckoned heading estimate.

**The tag 7 rejections** (3 in a row, 71.5–82.5 s) didn't stall the run: the robot kept driving
on dead reckoning plus whatever other tags it could use, and still closed in on waypoint 4 with
only 3.6 cm of estimated error.

## 7. Figures (all in `figures/`)

| File | What it shows |
|---|---|
| `control_flow.png` | The subsumption control-flow diagram (assignment item 5). |
| `coverage_plan.png` | The *planned* boustrophedon sweep, landmarks and virtual-boundary margin, generated offline by `tools/coverage_planner.py` before this run. |
| `coverage_run_trajectory.png` | The *actual* driven trajectory for this run (assignment item 6): estimated pose every 0.5 s (red dots), camera fixes (green circles), the 7 waypoints (black ×), the reference path (dashed), and all 12 landmarks. Generated with `tools/plot_trajectory.py data/run_20261206_014011.csv --waypoints waypoints_hw5_coverage.txt --landmarks landmarks_hw5.txt`. |

## 8. Raw data (all in `data/`, pushed to GitHub so you don't need the robot or the Mac's gitignored `runs/` folder)

| File | What it is |
|---|---|
| `run_20261206_014011.csv` | The full per-step pose log: every `move`/`fix`/`waypoint` event, written by `closed_loop_follower_node`. This is what `tools/plot_trajectory.py` reads, and what all the metrics above were computed from. |
| `follower.log` | The follower node's own ROS log — waypoint-reached messages, search/recovery messages, rejected-sighting messages, the final per-waypoint summary. Quoted selectively in §6 above; read the whole thing for more detail on any specific moment. |
| `motor.log` | Low-level motor command log for the same run. |
| `apriltag.log` | `apriltag_ros` detector log (small — mostly startup messages). |
| `camera.log` | Camera driver log — confirms steady operation, no lockup. |

If you want to regenerate any figure or recompute any metric yourself, these files are all you
need (no robot access required):
```
tools/.venv/bin/python tools/plot_trajectory.py report_hw5/data/run_20261206_014011.csv \
    --waypoints waypoints_hw5_coverage.txt --landmarks landmarks_hw5.txt
```

## 9. Still needed before the HW5 report is fully done
1. **Tape-measure the true landmark positions and the robot's true stop positions** — everything
   in §4 is the filter's own *estimate*, not ground truth. This is the only remaining
   measurement step; the extra-credit guarantee in `REPORT_PREP.md` §4 explicitly depends on
   the filter's variance staying realistic, which a ground-truth check would confirm.
2. **Video**: confirm with the user whether this run was filmed, and get the link if so.
3. **Write the actual report document** (not this file) using `REPORT_PREP.md` (architecture,
   modules, extra-credit derivation) and this file (results, figures, data) as source material.
4. **Code zip**: same recipe as HW2-4 (`git archive` the implementation folders + `tools/`, strip
   comments from our own Python files, add the final PDF, exclude `__pycache__`).
