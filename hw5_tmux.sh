#!/bin/bash
# Start the HW5 nodes in a tmux session "hw5" (run on the robot):
#   camera | apriltag
#   closed_loop_follower, driving the planned coverage sweep (typed, press Enter) | motor_control
#   ./hw5_tmux.sh
# The follower runs with the HW5 virtual-boundary params on (arena_size/boundary_margin), so it
# turns back toward the centre and drives inward instead of driving a step whenever the fused
# pose estimate comes within boundary_margin of a wall.
# boundary_margin MUST stay strictly below coverage_planner.py's --margin (currently 0.3 m), or
# the planner's own start/waypoints fall inside the "too close to a wall" zone and the follower
# fights its own plan forever (see run bundle_20261205_221415.tgz).
# Every pane is also saved to ~/hw5_runs/logs/<start time>/{camera,apriltag,motor,follower}.log;
# the follower's own CSV goes to ~/hw2_runs/run_<time>.csv (plot with tools/plot_trajectory.py
# --waypoints waypoints_hw5_coverage.txt --landmarks landmarks_hw5.txt).
# Ctrl-b + arrow keys moves between panes, Ctrl-b d detaches, `tmux kill-session -t hw5` stops all.
ROOT=~/ros2_ws/src/rubikpi_ros2
ARGS="-p waypoints_file:=$ROOT/waypoints_hw5_coverage.txt -p landmarks_file:=$ROOT/landmarks_hw5.txt"
ARGS="$ARGS -p arena_size:=2.4384 -p boundary_margin:=0.25"
LOGS=~/hw5_runs/logs/$(date +%Y%m%d_%H%M%S)
mkdir -p "$LOGS"
S="source ~/ros2_ws/install/setup.bash && export PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0"
log() { echo "2>&1 | tee $LOGS/$1.log"; }

tmux kill-session -t hw5 2>/dev/null
tmux new-session -d -s hw5 -n hw5
tmux send-keys -t hw5 "$S && ros2 launch robot_vision_camera robot_vision_camera.launch.py image_rectify:=true $(log camera)" C-m
tmux split-window -h -t hw5
tmux send-keys -t hw5 "$S && sleep 3 && ros2 launch apriltag_ros apriltag_launch.py $(log apriltag)" C-m
tmux split-window -v -t hw5
tmux send-keys -t hw5 "$S && ros2 run robot_control motor_control $(log motor)" C-m
tmux select-pane -L -t hw5
tmux split-window -v -t hw5
tmux send-keys -t hw5 "$S && ros2 run robot_control closed_loop_follower --ros-args $ARGS $(log follower)"
echo "Logging to $LOGS"
if [ -n "$TMUX" ]; then
    tmux switch-client -t hw5
else
    tmux attach -t hw5
fi
