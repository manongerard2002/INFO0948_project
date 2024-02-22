# Tutorial 2 : Using `tf2` and Gazebo

This tutorial will guide you through key milestones to help you use the ros2 tree of transforms `tf2` and the simulation environment Gazebo. Each milestone includes an estimated time commitment and links to the relevant documentation.

An assignment is provided at the end of the tutorial to assess and apply what you learnt during the tutorial. 

## 1. `tf2`: Effortless Coordinate Transforms
### Understanding `tf2`
- **Time Needed:** ~10 minutes
- **Start Here:** [Introducing `tf2`](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Tf2/Introduction-To-Tf2.html)

This part explains the basics of `tf2` and how it is used to manage coordinate transforms in ROS2. It is essential to understand the concepts of `tf2` before moving on to the next section.

### Broadcasting a fixed transform
- **Time Needed:** ~15 minutes
- **Start Here:** [Writing a static broadcaster](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Static-Broadcaster-Py.html)

This part explains how to write a static broadcaster in Python. A static broadcaster is used to broadcast a fixed transform between two frames. This is useful when the transform between two frames is constant and does not change over time.

### Broadcasting a dynamic transform
- **Time Needed:** ~15 minutes
- **Start Here:** [Writing a dynamic broadcaster](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Broadcaster-Py.html)

This part explains how to write a dynamic broadcaster in Python. A dynamic broadcaster is used to broadcast a transform between two frames that changes over time. This is useful when the transform between two frames is not constant and changes over time.

### Listening to a transform
- **Time Needed:** ~10 minutes
- **Start Here:** [Writing a listener](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Tf2/Writing-A-Tf2-Listener-Py.html)

This part explains how to write a listener in Python. A listener is used to listen to a transform between two frames that is being broadcasted by a broadcaster. This is useful when you want to know the transform between two frames at a given point in time.

## 2. Get started with gazebo
This second part of the tutorial is dedicated to the simulation environment gazebo. The goal is to show you how to use it for the project of this course.

### Launching Gazebo with the turtlebot3 on a custom map
- **Time Needed:** ~10 minutes

Gazebo is a 3D simulator in which it is possible to create 3D scenes where your robot will evolve, with obstacles and many other objects. It also uses a physical engine for illumination, gravity, inertia,... For the project, we prepared a scene in which you will be able to test your implementation. The scene is described by the file `map.sdf` located at `~/project_ws` or at `~/project_ws/src` on your VM.

1. First, we will launch gazebo with the map. To do so, enter the following command in a terminal: `gazebo '~/path/to/map.sdf`. Don't forget to replace the path of the map with the actual path. After a while, the same window as the picture below should pop-up. <p align="center"><img src="./tuto_2_files/gazebo.png" width="600" /></p> The blue rays cover the area scanned by the lidar sensor of the turtlebot, and the rectangle in front of the robot is a screen that displays what is recorded by the camera. Note that you can't see the robot itself. We are still working on this issue.

