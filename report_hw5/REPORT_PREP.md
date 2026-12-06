# HW5 report prep (coverage / "roomba" system)

Captured while fresh, before the full report is written. Mirrors `report_hw4/REPORT_PREP.md`'s
style: architecture, modules, results, extra-credit sketch, what's still needed.

## 1. Architecture

Known-map localization, exactly as in HW2/HW4 (not SLAM): the robot is given
`landmarks_hw5.txt` up front and only estimates its own pose. The system is a **subsumption
stack**, three layers, highest priority first:

1. **Boundary avoidance** (new in HW5). The robot cannot sense walls or obstacles, so a virtual
   boundary stands in: if the fused pose estimate ever falls within `boundary_margin` (0.35 m) of
   a wall, this layer pre-empts everything else for that stop -- it turns the robot to face the
   arena centre and drives it back inward by a fixed recovery step, instead of advancing toward
   the current coverage waypoint.
2. **Search / reacquire** (unchanged from HW2-4). If a stop sees no tag, turn toward the
   map-predicted tag positions, then sweep a full circle, looking after each turn, until a tag is
   found (or give up after a full circle).
3. **Coverage advance** (default behaviour). Stop-and-go waypoint following along a precomputed
   boustrophedon (lawnmower) sweep: at each stop, look, fuse the sighting into the pose estimate,
   then turn-or-drive one step toward the next sweep waypoint.

Control flow per stop: **look -> fuse -> [boundary check] -> [search if lost] -> turn/drive one
step -> repeat**, identical in shape to HW2-4's `closed_loop_follower` loop with one added
pre-emptive check at the top.

## 2. Modules

| Module | Status |
|---|---|
| `robot_control/robot_control/localization.py` | **Unchanged.** Decoupled Kalman filter fusing AprilTag sightings against the known landmark map (`PoseEstimate`, `load_landmarks`, `tag_in_robot_frame`, `median_sighting`, `tag_view_turns`). |
| `robot_control/robot_control/calibration.py` | **Unchanged.** Open-loop drive/turn command model (`drive_command`, `turn_command`), the HW1 calibrated constants. |
| `robot_control/robot_control/motor_control.py` | **Unchanged.** |
| `robot_control/robot_control/closed_loop_follower.py` | **Extended.** Two new optional ROS params, `arena_size` (default 0 = disabled, so HW2-4 behaviour is unaffected) and `boundary_margin` (default 0.35 m). Adds `outside_boundary()` / `avoid_boundary()` and a check at the top of `go_to()`'s per-step loop; logs a new CSV event `boundary_avoid`. |
| `tools/coverage_planner.py` | **New.** Offline (no ROS) boustrophedon sweep generator, modeled on `tools/planners.py`'s structure (same `load_landmarks` import, same waypoint-writing/plotting conventions). Builds parallel lanes inset by `margin` from every wall, alternating direction each lane, spaced `lane_spacing` apart; converts the lane polyline to `x, y, theta` waypoints and writes `waypoints_hw5_coverage.txt` in the same bare-line format the follower already expects. |
| `landmarks_hw5.txt` | **New.** 12 landmark positions (same 12 physical AprilTags already printed for HW4, ids 0-11, 36h11, 0.1435 m -- no new printing), 3 per wall quartering each 8 ft (2.4384 m) wall into 4 equal 2 ft segments (tags at the 2/4/6 ft marks -- every gap, corner-to-tag or tag-to-tag, is the same 2 ft), facing inward. |
| `apriltag_ros/cfg/tags_36h11.yaml` | **Unchanged** (already defines ids 0-11). |
| `hw5_tmux.sh` / `hw5_bundle.sh` | **New**, modeled on `hw4_tmux.sh`/`hw4_bundle.sh`: same 4-pane layout (camera, apriltag, motor, follower), logs to `~/hw5_runs/`. |

## 3. Coverage plan (planned, before a robot run)

With default `margin=0.35` m and `lane_spacing=0.5` m in a 2.4384 m (8 ft) arena: 4 lanes across
the interior (0.35 m to 2.088 m on each axis), 8 waypoints total (including the start pose),
**8.69 m** planned path length. See `report_hw5/figures/coverage_plan.png`.

## 4. Extra credit sketch: a coverage guarantee (optional, derivation only -- no new code)

A boustrophedon sweep with lane spacing `d` geometrically covers every point in the interior
region as long as each lane's swept strip (width `2r`, `r` = robot radius/footprint half-width)
overlaps its neighbours, i.e. `d <= 2r`. Separately, the **virtual boundary** guarantees the
robot's *planned* path never leaves the margin box; whether its *actual* path does depends on
the localization error staying bounded. From `localization.py`'s steady-state fused variance
(empirically ~2 cm position std once a few tags have been seen), if

    margin > 3 * sigma_pos + r

(a 3-sigma safety bound on position error, plus the robot's own physical footprint), then with
high probability the robot's true pose never crosses a real wall even though it cannot sense it
directly -- the filter's own uncertainty bound is what makes the "virtual" boundary a real one.
Combine the two: **if `d <= 2r` and `margin > 3*sigma_pos + r`, the swept lanes cover the entire
safe interior and the robot never leaves the arena**, both guarantees inherited directly from
quantities already computed by the existing filter and planner, not anything new to measure.

## 5. Results (from the kept run, 6 Dec 2026 -- full detail in `report_hw5/report.md`)

| | Coverage run |
|---|---|
| Log bundle (Mac, gitignored) | `runs/bundle_20261206_014423.tgz`; CSV + all 4 logs also committed under `report_hw5/data/` |
| Run CSV | `run_20261206_014011.csv` |
| Planned path length | 8.69 m |
| Distance actually driven | **9.02 m** (+3.7%) |
| Total turning | 1378 deg |
| Wall-clock time | **199.3 s** |
| Search sweeps needed | 7 (incl. 1 full 40 deg sweep on the historically-hardest wp4-wp5 leg; fully recovered) |
| Boundary-avoid triggers | **0** |
| Waypoints reached | **7 / 7** |
| Heading-gate rejections | 3 (tag 7, all recovered, no lost event) |

## 6. What's still needed before the HW5 report is complete
1. **Place the 12 tags** at the new 8 ft arena positions in `landmarks_hw5.txt`, tape-measure to
   confirm, and update the file if any position differs from the plan.
2. **Pick / mark the robot's start pose** inside the margin box and rerun
   `tools/coverage_planner.py --start X Y THETA_DEG` if it differs from the (0.35, 0.35, 0 deg)
   default used above.
3. **Run the robot**: `colcon build --packages-select robot_control` (no `apriltag_ros` rebuild
   needed), then `./hw5_tmux.sh`. Watch for the camera-lockup failure mode documented in
   `HANDOFF.md` (HW4 section) if the camera ever shows 0 fps -- same runbook applies.
4. **Video**: film the robot driving the sweep.
5. **Trajectory plot**: replay the run CSV with `tools/plot_trajectory.py` for the report
   (same style as HW4's `*_run_trajectory.png`).
6. **Write the report document itself and the control-flow diagram** (bullet 5 of the
   assignment) -- not started; this file has the content, not the final write-up.
7. **Code zip**: same recipe as HW2-4.
