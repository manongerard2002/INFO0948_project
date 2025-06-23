cleanup() {
    echo "Stop using Ctrl+C : Cleaning up arucos id..."

    pkill -9 -f "pizza_client_publisher"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash

ros2 run exam_info0948 pizza_client_publisher &
ID_PID=$!

wait $ID_PID
