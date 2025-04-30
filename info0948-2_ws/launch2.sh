source install/setup.bash

ros2 run map_explo map_discover &
DISC_PID=$!

wait $DISC_PID
