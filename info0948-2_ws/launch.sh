source install/setup.bash

ros2 launch turtlebot3_cartographer cartographer.launch.py &
CAR_PID=$!
sleep 20
ros2 launch turtlebot3_navigation2 navigation2.launch.py params_file:='my_nav2_params.yaml' &
NAV_PID=$!

wait $CAR_PID $NAV_PID
