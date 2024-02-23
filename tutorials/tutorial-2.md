# Tutorial 2 : Using tf2 and Gazebo

This tutorial will guide you through key milestones to help you use the ros2 tree of transforms tf2 and the simulation environment Gazebo. Each milestone includes an estimated time commitment and links to the relevant documentation.

An assignment is provided at the end of the tutorial to assess and apply what you learnt during the tutorial. 

## 1. tf2: Effortless Coordinate Transforms
### Understanding tf2
- **Time Needed:** ~10 minutes
- **Start Here:** [Introducing tf2](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Tf2/Introduction-To-Tf2.html)

This part explains the basics of tf2 and how it is used to manage coordinate transforms in ROS2. It is essential to understand the concepts of tf2 before moving on to the next section.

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
- **Time Needed:** ~30 minutes

Gazebo is a 3D simulator in which it is possible to create 3D scenes where your robot will evolve, with obstacles and many other objects. It also uses a physical engine for illumination, gravity, inertia,... For the project, we prepared a scene in which you will be able to test your implementation. The scene is described by the file <tt>map.sdf</tt> located at <tt>~/project_ws</tt> <tt>~/project_ws</tt> or at <tt>~/project_ws/src</tt> on your VM.

1. First, check the topics that are available right now. To do so, open a terminal and run the following command: `ros2 topic list`. If you didn't run a node that is publishing in a new topic, you should see only the topics <tt>/parameter_events</tt> and <tt>/rosout</tt>.

2. Now let's launch gazebo with the map we created. To do so, enter the following command in the terminal: `gazebo '~/path/to/map.sdf`. Don't forget to replace the path of the map with the actual path. After a while, the window depicted in the picture below should pop-up. <p align="center"><img src="./tuto_2_files/gazebo_note.png" width="600" /></p>. You can't see the robot itself, it is normal, we are still working on this issue. The map we created for you is a 4mx4m closed square, with no other obstacles than walls. If everything works fine, you should see some arucos displayed on the walls of the map. 

3. At this stage, the sensors of the robot are already working. Run the command `ros2 topic list` in a new terminal to see the new topics on which the robot is publishing the sensors' output. Let's see what is published on the topic <tt>/scan</tt>. To do so, run the command `ros2 topic echo /scan`. You should see an array of values that is refreshed periodically. Those values correspond to the distance measured by the lidar in all directions. 

4. At this point, you can already interact with the robot. For example, open a new terminal and run the command `ros2 run turtlebot3_teleop teleop_keyborad`. This command runs a ros2 node that reads your keyboard entry and publishes the corresponding velocity command for the robot. Try to make the robot move. 

5. Even though the robot has its sensors working, it does not publish any information about their pose (orientation and position). To see that, let's visualize the transforms that are available in the tf2 tree. Open a new terminal and run the command `ros2 run tf2_tools view_frames.py`. This command creates a pdf file showing the tree of transforms. It should look like the picture below. <p align="center"><img src="./tuto_2_files/tf2_tree_empty.png" width="300" /></p>

6. In ros2, the pose of a body is represented by the transform that allows to go from the inertial frame to the body frame. Knowing the pose of a sensor is essential. Let's take the camera for example. When it detects an aruco in a recorded image, its relative pose w.r.t. the camera is published on a dedicated topic. If the pose of the camera in the inertial frame is not known, there is no chance to determine the aruco pose in the inertial frame. For the turtlebot to publish all the transforms we need in the tf2 tree, we need to launch the bring-up. To do so, follow the procedure below:
    * In the workspace <tt>tutorials_ws</tt>, create a new package of type ament_python called <tt>tuto_2</tt> in which you will integrate the launch file <tt>turtlebot3_state_publisher.launch.py<tt> available [here](./tuto_2_files/turtlebot3_state_publisher.launch.py). To do so, adapt the instructions given in the tutorial [Integrating launch files into ROS 2 packages](https://docs.ros.org/en/foxy/Tutorials/Intermediate/Launch/Launch-system.html).
    * Build the package with `colcon build`.
    * Source the setup file by running the command `source ~/tutorials_ws/install/setup.bash`.
    * Launch the bring-up with the command `ros2 launch tuto_2 turtlebot3_state_publisher.launch.py`.

7. Check the new tf2 tree. It should now look like the picture below. <p align="center"><img src="./tuto_2_files/tf2_tree_full.png" width="900" /></p>

8. Now, your simulation environment is all set for the project ! 


## 3. Homework: handling tf2 transforms like a pro
The goal of this homework is to challenge your tf2 skills. Based on the message received on a given topic, you will have to compute the transform between two frames and broadcast it into the tf2 tree. Follow the procedure below:
1. Download the file <tt>rel_pose_publisher.py</tt> available in the [tuto_2_files](<tuto_2_files>), and integrate it to the package <tt>tuto_2</tt> of the <tt>tutorials_ws</tt> workspace so that it can be run with the command `ros2 run tuto_2 rel_pose_publisher`. Build the package and source the setup file.
2. Run the command `ros2 run tuto_2 rel_pose_publisher`. The node <tt>rel_pose_publisher</tt> publishes the pose of an obstacle w.r.t. the <tt>base_scan</tt> frame of the turtlebot. The pose is published as a <tt>geometry_msgs/Pose</tt> message on the topic <tt>rel_pose</tt>.  
3. In a new terminal, launch the turtlebot3 bring-up (you don't need to launch gazebo).
4. Create a node that can be called with the command `ros2 run tuto_2 rel_pose_tf` and whose code is written in the file <tt>rel_pose_tf.py</tt>. 
5. Write the content of the file <tt>rel_pose_tf.py</tt>. This node should perform the folloing tasks:
    * Retrieve the relative pose from the <tt>rel_pose</tt> topic.
    * Compute the relative pose of the obstacle w.r.t. the <tt>base_footprint</tt> frame of the turtlebot.
    * Broadcast the computed pose as a tf2 dynamic transform between the frame <tt>base_footprint</tt> and the new frame <tt>obstacle</tt>.

The entire <tt>tutorials_ws</tt> workspace should be submitted on Gradescope as a .zip archive.
