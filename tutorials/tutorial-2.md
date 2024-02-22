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

1. First, we will launch gazebo with the map. To do so, enter the following command in a terminal: `gazebo '~/path/to/map.sdf`. Don't forget to replace the path of the map with the actual path. After a while, the same window as the picture below should pop-up. <p align="center"><img src="./tuto_2_files/gazebo.png" width="600" /></p> The blue rays cover the area scanned by the lidar sensor of the turtlebot, and the rectangle in front of the robot is a screen that displays what is recorded by the camera. Note that you can't see the robot itself. We are still working on this issue.

