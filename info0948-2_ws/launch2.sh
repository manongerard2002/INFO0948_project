cleanup() {
    echo "Stop using Ctrl+C : Cleaning up map_discover..."

    pkill -9 -f "map_discover"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash

ros2 run map_explo map_discover &
DISC_PID=$!

wait $DISC_PID
