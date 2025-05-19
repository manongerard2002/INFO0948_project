cleanup() {
    echo "Stop using Ctrl+C : Cleaning up delivery..."

    pkill -9 -f "delivery"
    pkill -9 -f "pizza_client_publisher"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash

ros2 run exam_info0948 pizza_client_publisher &
ID_PID=$!
sleep 5

ros2 run delivery delivery &
DEL_PID=$!

wait $ID_PID $DEL_PID
