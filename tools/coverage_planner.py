"""HW5 coverage planner: boustrophedon (lawnmower) sweep of the 8 ft x 8 ft arena.

Usage (on the Mac, from the repo root, no ROS needed):
    tools/.venv/bin/python tools/coverage_planner.py \\
        --landmarks landmarks_hw5.txt \\
        --start 0.35 0.35 0 \\
        --out-dir .

Writes waypoints_hw5_coverage.txt (consumed as-is by robot_control.waypoint_follower.load_waypoints
/ closed_loop_follower, same bare 'x, y, theta' line format as HW4's waypoint files -- no '#'
comments) and report_hw5/figures/coverage_plan.png.

The robot cannot sense walls or obstacles, so "coverage" here means a path that stays within a
margin of every wall (the virtual boundary) and sweeps that interior region in parallel lanes,
alternating direction each lane (a zigzag / boustrophedon pattern), spaced close enough together
that consecutive lanes' swept strips touch. This is the planning half of the coverage system;
closed_loop_follower.py (extended with --ros-args -p arena_size:=... -p boundary_margin:=...)
drives it with a safety-net boundary-avoidance behavior layered underneath in case localization
drift ever pushes the estimated pose outside the planned margin.
"""
import argparse
import math
import pathlib
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


REPO = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / 'robot_control'))
from robot_control.localization import load_landmarks  # noqa: E402


ARENA_SIZE = 2.4384         # m, 8 ft
DEFAULT_MARGIN = 0.35       # m, robot radius + safety buffer: no planned waypoint comes closer
                             # to a wall than this (the "virtual boundary")
DEFAULT_LANE_SPACING = 0.5  # m, distance between adjacent sweep lanes


def boustrophedon(arena_size, margin, lane_spacing):
    """Parallel lanes along x, inset by margin, stacked along y, alternating direction.

    Returns a list of (x, y) points: each lane is a straight segment from one inset wall to the
    other, with a short perpendicular hop connecting consecutive lanes.
    """
    lo, hi = margin, arena_size - margin
    if hi <= lo:
        raise SystemExit(f'margin {margin} m leaves no interior in a {arena_size} m arena')

    n_lanes = max(2, math.floor((hi - lo) / lane_spacing) + 1)
    ys = [lo + i * (hi - lo) / (n_lanes - 1) for i in range(n_lanes)]

    points = []
    for i, y in enumerate(ys):
        if i % 2 == 0:
            points.append((lo, y))
            points.append((hi, y))
        else:
            points.append((hi, y))
            points.append((lo, y))
    return points


def to_waypoints(points, start_theta_rad):
    """Heading follows the travel direction into each point; the very first waypoint keeps the
    given start heading (it has no 'previous point' to derive a direction from)."""
    waypoints = []
    for i, (x, y) in enumerate(points):
        if i == 0:
            theta = start_theta_rad
        else:
            px, py = points[i - 1]
            theta = math.atan2(y - py, x - px)
        waypoints.append((x, y, theta))
    return waypoints


def write_waypoints(path, waypoints, description):
    """Pure 'x, y, theta' lines, no '#' header: waypoint_follower.load_waypoints (used by
    closed_loop_follower) does not strip comments."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'w') as f:
        for x, y, theta in waypoints:
            f.write(f'{x:.4f}, {y:.4f}, {theta:.4f}\n')
    print(f'wrote {path} ({description})')


def draw_landmarks(ax, landmarks):
    for tag_id, (x, y, facing) in sorted(landmarks.items()):
        ax.plot([x - 0.07 * math.sin(facing), x + 0.07 * math.sin(facing)],
                [y + 0.07 * math.cos(facing), y - 0.07 * math.cos(facing)], color='tab:blue', lw=4)
        ax.annotate(f'{tag_id}', (x, y), textcoords='offset points', xytext=(4, 4), fontsize=7)


def plot_coverage(arena_size, margin, landmarks, waypoints, lane_spacing, out_path):
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(-0.1, arena_size + 0.1)
    ax.set_ylim(-0.1, arena_size + 0.1)
    ax.set_aspect('equal')
    ax.add_patch(plt.Rectangle((0, 0), arena_size, arena_size, fill=False, color='black', lw=1.5))
    ax.add_patch(plt.Rectangle((margin, margin), arena_size - 2 * margin, arena_size - 2 * margin,
                                fill=False, color='tab:red', lw=1.0, ls='--',
                                label='virtual boundary (margin)'))
    draw_landmarks(ax, landmarks)
    xs = [w[0] for w in waypoints]
    ys = [w[1] for w in waypoints]
    ax.plot(xs, ys, '-o', color='tab:orange', lw=2, ms=4, zorder=4, label='planned coverage sweep')
    ax.scatter(*waypoints[0][:2], marker='*', s=200, color='tab:green', zorder=5, label='start')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(f'Coverage plan: boustrophedon sweep, {lane_spacing * 100:.0f} cm lane spacing')
    ax.legend(loc='upper left', fontsize=8)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches='tight')
    print(f'wrote {out_path}')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                      formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--landmarks', default=REPO / 'landmarks_hw5.txt')
    parser.add_argument('--arena-size', type=float, default=ARENA_SIZE)
    parser.add_argument('--margin', type=float, default=DEFAULT_MARGIN)
    parser.add_argument('--lane-spacing', type=float, default=DEFAULT_LANE_SPACING)
    parser.add_argument('--start', type=float, nargs=3, required=True, metavar=('X', 'Y', 'THETA_DEG'))
    parser.add_argument('--out-dir', type=pathlib.Path, default=REPO)
    parser.add_argument('--fig-dir', type=pathlib.Path, default=REPO / 'report_hw5' / 'figures')
    args = parser.parse_args()

    landmarks = load_landmarks(args.landmarks)
    start_theta = math.radians(args.start[2])

    points = boustrophedon(args.arena_size, args.margin, args.lane_spacing)
    # start the plan from the given start pose, then sweep from there (dropping the sweep's own
    # first point if it's right on top of the start, which it usually is for a corner start)
    start_xy = (args.start[0], args.start[1])
    if points and math.hypot(points[0][0] - start_xy[0], points[0][1] - start_xy[1]) < 0.02:
        points = points[1:]
    points = [start_xy] + points
    waypoints = to_waypoints(points, start_theta)

    write_waypoints(args.out_dir / 'waypoints_hw5_coverage.txt', waypoints, 'boustrophedon coverage')
    plot_coverage(args.arena_size, args.margin, landmarks, waypoints, args.lane_spacing,
                  args.fig_dir / 'coverage_plan.png')

    def path_length(wp):
        return sum(math.hypot(wp[i + 1][0] - wp[i][0], wp[i + 1][1] - wp[i][1])
                   for i in range(len(wp) - 1))

    print(f'coverage path: {len(waypoints)} waypoints, {path_length(waypoints):.2f} m')


if __name__ == '__main__':
    main()
