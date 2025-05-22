cleanup() {
    echo "Stop using Ctrl+C : Cleaning up arucos..."

    pkill -9 -f "pizza_client_locations"
    pkill -9 -f "aruco"
    pkill -9 -f "delivery"
    pkill -9 -f "pizza_client_publisher"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash

ros2 launch ros2_aruco aruco_recognition.launch.py &
ARUC_PID=$!

ros2 run pizza_client_locations pizza_client_locations_publisher &
LOC_PID=$!

ros2 run exam_info0948 pizza_client_publisher &
ID_PID=$!

ros2 run map_explo delivery &
DEL_PID=$!

wait $ARUC_PID $LOC_PID $ID_PID $DEL_PID
