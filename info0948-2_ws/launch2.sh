cleanup() {
    echo "Stop using Ctrl+C : Cleaning up aruco, goal and path..."

    pkill -9 -f "pizza_client_locations"
    pkill -9 -f "aruco"
    pkill -9 -f "goal_provider"
    pkill -9 -f "follow_path"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash

ros2 launch ros2_aruco aruco_recognition.launch.py &
ARUC_PID=$!

ros2 run pizza_client_locations pizza_client_locations_publisher &
LOC_PID=$!

ros2 run map_explo goal_provider &
GOAL_PID=$!

ros2 run map_explo follow_path &
PATH_PID=$!

wait $ARUC_PID $LOC_PID $GOAL_PID $PATH_PID
