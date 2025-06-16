cleanup() {
    echo "Stop using Ctrl+C : Cleaning up goal et path..."

    pkill -9 -f "goal_provider"
    pkill -9 -f "follow_path"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash

ros2 run map_explo goal_provider &
GOAL_PID=$!

ros2 run map_explo follow_path &
PATH_PID=$!

wait $GOAL_PID $PATH_PID
