# Tutorial 2 : Using `tf2` and Gazebo

This tutorial will guide you through key milestones to help you use the ros2 tree of transforms `tf2` and the simulation environment Gazebo. Each milestone includes an estimated time commitment and links to the relevant documentation.

An assignment is provided at the end of the tutorial to assess and apply what you learnt during the tutorial. 

**Note**: In the links provided, you should always skip the `Prerequisites` part as it is not necessary

## 1. Get started with `tf2`

## 2. Get started with gazebo
This second part of the tutorial is dedicated to the simulation environment gazebo. The goal is to show you how to use it for the project of this course.

### Launching Gazebo with the turtlebot3 on a custom map
- **Time Needed:** ~10 minutes

Gazebo is a 3D simulator in which it is possible to create 3D scenes where your robot will evolve, with obstacles and many other objects. It also uses a physical engine for illumination, gravity, inertia,... For the project, we prepared a scene in which you will be able to test your implementation. The scene is described by the file `map.sdf` located at `~/project_ws` or at `~/project_ws/src` on your VM.

1. First, check the topics that are available right now. To do so, open a terminal and run the following command: `ros2 topic list`. If you didn't run a node that is publishing in a new topic, you should see only the topics `/parameter_events` and `rosout`.

2. Now let's launch gazebo with the map we created. To do so, enter the following command in the terminal: `gazebo '~/path/to/map.sdf`. Don't forget to replace the path of the map with the actual path. After a while, the window depicted in the picture below should pop-up. <p align="center"><img src="./tuto_2_files/gazebo_note.png" width="600" /></p>. You can't see the robot itself, it is normal, we are still working on this issue. The map we created for you is a 4mx4m closed square, with no other obstacles than walls. If everything works fine, you should see some arucos displayed on the walls of the map. 

3. At this stage, the sensors of the robot are already working. Run the command `ros2 topic list` in a new terminal to see the new topics on which the robot is publishing the sensors' output. Let's see what is published on the topic `/scan`. To do so, run the command `ros2 topic echo /scan`. You should see an array of values that is refreshed periodically. Those values correspond to the distance measured by the lidar in all directions. 

4. Even though the robot has its sensors working, it does not publish any information about their pose. To see that, let's visualize the transforms that are available in the `tf2` tree. Open a new terminal and run the command `ros2 run tf2_tools view_frames.py`. This command creates a pdf file showing the tree of transforms. It should look like the picture below. <p align="center"><img src="./tuto_2_files/tf2_tree_empty.png" width="600" /></p>

