source install/setup.bash

ROS_LOG_LEVEL=error ros2 launch turtlebot3_cartographer cartographer.launch.py &
CAR_PID=$!

ros2 launch turtlebot3_navigation2 navigation2.launch.py params_file:='my_nav2_params.yaml' &
NAV_PID=$!

ros2 run map_explo map_discover &
DISC_PID=$!

wait $CAR_PID $NAV_PID $DISC_PID
