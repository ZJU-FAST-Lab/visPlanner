#!/bin/bash
# Headless visPlanner demo: roscore + tracking.launch (map, target drone, tracker drone),
# then tracking_monitor.py sends the target's goal and scores the tracking.
set -u
LOG_DIR="${DEMO_LOG_DIR:-$(mktemp -d)}"
export ROS_LOG_DIR="$LOG_DIR/ros"
mkdir -p "$ROS_LOG_DIR"
roslaunch ego_planner tracking.launch > "$LOG_DIR/tracking_launch.log" 2>&1 &
LAUNCH_PID=$!
for _ in $(seq 1 30); do rostopic list > /dev/null 2>&1 && break; sleep 1; done
python3 /visplanner/docker/tracking_monitor.py
STATUS=$?
kill -INT "$LAUNCH_PID" 2>/dev/null
wait "$LAUNCH_PID" 2>/dev/null
echo "[demo] planner output kept in $LOG_DIR/tracking_launch.log"
if [ "${DEMO_SHOW_LOG:-0}" = "1" ]; then
    grep -E "FSM|refine_success|ERROR|EMERGENCY" "$LOG_DIR/tracking_launch.log" | tail -n 40
fi
exit $STATUS
