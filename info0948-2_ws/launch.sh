cleanup() {
    echo "Stop using Ctrl+C : Cleaning up ros..."

    pkill -f "ros2 launch turtlebot3_cartographer"
    pkill -f "navigation2"
    pkill -f "nav2"
    exit 1
}

trap cleanup SIGINT

source install/setup.bash
pkill -f "ros2 launch turtlebot3_cartographer"
pkill -f "navigation2"
pkill -f "ros2 run"
[ -d "output" ] && rm -rf output/*

while ros2 node list | grep -q "/nav2_container"; do
    pkill -f "nav2"
    echo "Waiting for /nav2_container to terminate..."
    sleep 5
done

sleep 1

ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True &
CAR_PID=$!

ros2 launch turtlebot3_navigation2 navigation2.launch.py params_file:='my_nav6_params.yaml' use_sim_time:=True &
NAV_PID=$!

wait $CAR_PID $NAV_PID
