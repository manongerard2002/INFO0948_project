# Tutorial 3 : First steps with  the TurtleBot

This tutorial will guide you through key milestones to help you get your hands on the TurtleBot3. You will get to experiment a few features of already implemented algorithms of the TurtleBot such as teleoperation and SLAM.

We decided to free you from an assignment for this tutorial because you will now be able to work on your project!

## 0. Powering up and shutting down the robot

### Powering up the robot
- Connect the power cable or the battery.
- Turn on the robot with the switch.

### Shutting down the robot
- Run the following command `sudo shutdown -h now`.
- Turn off the robot with the switch.

## 1. Connecting to the TurtleBot
In order to run essential commands on to the TurtleBot, you will need to connect to it with **ssh** on the remote PC.
Here follows the important steps.

### Finding the IP address of your TurtleBot
You will need the TurtleBot's IP address in order to connect to it through ssh. There are two options for that:
- Option 1) Connect a monitor via *mini-hdmi* and a keyboard to the TurtleBot. Turn on the TurtleBot (the monitor must be connected BEFORE tunring the robot on). At some point, you should see a prompt asking you to login. Use 'ubuntu' as login and 'turtlebot' as password. Once you are logged in, run the command `ifconfig` and search the IP of the TurtleBot in the wifi network.
- Option 2) Connect to the `labo-robotique_5GHz` wi-fi, and go to https://tplinkeap.net. Use 'admin' as username and 'robotchief' as password. Under client, you can see which devices are connected to the router. You will also find the IP address you seek. Be aware that only one computer at a time can be connected to https://tplinkeap.net. Therefore, don't connect yourself during this lab and ask the assistants to give you your IP address.

### Connect through **ssh**
You will now reuse the IP you found at the previous step.
On the remote PC, just run the command: `ssh ubuntu@{your-ip-adress}`, the password is 'turtlebot'.
You are now connected to the TurtleBot via ssh![^1]
You may keep an open terminal connected through **ssh** for next steps.

[^1]: If a message asks you for fingerprint with a key just say 'yes'

## 2. TurtleBot bring-up
The bringup of the TurtleBot initiates all the nodes and topics needed to control and communicate properly with the TurtleBot.
- First, connect to the TurtleBot with **ssh** (or use your terminal from previous step).
- Now you will run the bringup by running this command **on the TurtleBot**: `ros2 launch turtlebot3_bringup robot.launch.py`.
- You should see a lot of outputs and on one of the last lines, you should read 'Run!'.

The bringup is now launched on the TurtleBot and we will be able to control it from now on.
You may want to check the *topic list* or the *service list* to see your the robot and the remote PC can communicate properly.

## 3. Teleoperation
Now is time to control the TurtleBot, finally!

One way to do so is by running the TurtleBot *teleoperation* node on the **remote PC**.
- Just run `ros2 run turtlebot3_teleop teleop_keyboard` on the **remote PC**
- If the node launchs successfully, the output of the command should look like:
  ```
    Control Your Turtlebot3
    Moving around
        w
    a   s   d
        x
    w/x : increase/decrease linear velocity (Burger : ~ 0.22, Waffle and Waffle Pi : ~ 0.26)
    a/d : increase/decrease angular velocity (Burger : ~ 2.84, Waffle and Waffle Pi : ~ 1.82)
    space key, s : force stop
    CTRL-C to quit
  ```
- And you can now play a bit with the robot by controlling it. What do you think of this way of controlling the robot ?

You are now able to bringup the TurtleBot and control it.

## 3. SLAM Node: map the lab
In this part, you will run the SLAM node in order to map the laboratory and then save this map for the next steps.

### Running the node
First of all, make sure the *bring up* and the *teleoperation* are running.
- The default SLAM method used is Cartographer which you will run:
`ros2 launch turtlebot3_cartographer cartographer.launch.py`.
- A map should have popped up showing the TurtleBot and the map in progress.
- Move the robot around to complete as much as possible the map. In order to build correctly the map, it is of good practice to avoid abrupt movements such as varying rapidly the angular and linear velocity.

Once you are satisfied with the map, a good idea is to save it!

### Saving your map
Saving the map will allow to reuse in the following section to make the TurtleBot navigate by itself in the lab.
- To do that, just run:
`ros2 run nav2_map_server map_saver_cli -f ~/map`
- The **-f** option specifies a folder location and a file name where files to be saved.
With the above command, **map.pgm** and **map.yaml** will be saved in the home folder ``~/`` (/home/${username}).

The map you just saved uses 2-dimensional *Occupancy Grid Map* (OGM) which is common in ROS. If you open the map, you will see **black**, **gray** and **white** area representing occupied, unknown and collision free area respectively.

## 4. Navigate in the lab
You are now ready to make the TurtleBot go around the lab without the teleoperation!
First, **stop** the *teleoperation* node. *The bringup* **must** be running.

ROS2 uses the package Navigation2 to make the robot move. To launch it, type this command: `ros2 launch turtlebot3_navigation2 navigation2.launch.py map:=$HOME/map.yaml`.
This will open a new window displaying the map but **without** the TurtleBot nor the sensor readings.

### Estimate the initial pose
Before setting the navigation goal, you need to estimate the initial pose of the TurtleBot **before** running the Navigation. This process initializes the navigation parameters.
The TurtleBot has to be located properly on the map, the LiDAR reading should overlaps the map displayed in the window.

1. Click the ``2D Pose Estimate`` button in the RViz2 window.
2. Click on the map where the TurtleBot is located and drag the green arrow to the direction the TurtleBot is facing.
3. You may repeat until the LiDAR readings overlaps the map perfectly.

If you want to refine the estimation of the pose (the tiny green arrow), you can use the *teleoperation* node to move the TurtleBot a bit.

/!\ Don't forget to close the *teleoperation* node before setting the navigation goal. This is to prevent the teleoperation node from interfering with the navigation node by publishing values to the **cmd_vel** topic.
### Set the navigation goal
In order to select a goal for the TurtleBot to reach, you will use the ``Navigation2 Goal`` button in the RViz2 window.
1. Click the ``Navigation2 Goal`` button in the RViz2 window.
2. Click on the map where you want the TurtleBot to go and drag the green arrow to specify the orientation. 
    - The green arrow represents the orientation of the TurtleBot when it reaches the goal.
    - The root of the arrow represents the goal position.
3. The TurtleBot should start moving towards the goal while avoiding obstacles.

And there you have your TurtleBot navigating in the lab!


## 5. Optional but highly recommended steps
Since there isn't any assignment for this tutorial, we suggest you to try the following steps to get a better understanding of the TurtleBot and its environment. This will also be of great help for your project. We recommend you to try first point 5.1. where you need the real robot, while the other points can be done in simulation at your convenience.

### 5.1. Enjoy!
Here follows a few ideas of what you can do to play with those functionnalities . 

- Try to make the TurtleBot move in a straight line and put yourself on the trajectory.
How does the TurtleBot manage your interference with the trajectory ?

- Modify the Navigation parameters as described in section 5.4. [here](https://emanual.robotis.com/docs/en/platform/turtlebot3/navigation/#run-navigation-nodes) and make sure to check for *Foxy* RoS2 version. See how it affects the behavior.

- Similarly you may modify the SLAM parameters as described in section 4.3. [here](https://emanual.robotis.com/docs/en/platform/turtlebot3/slam/#tuning-guide) and make sure to check for *Foxy* RoS2 version. See how it affects the behavior.

- Make a bad pose estimation and see how it reacts

- ... 

### 5.2. Fake Node Simulation
At some point you may want to test your code without the TurtleBot. You can use the *fake node* to simulate the TurtleBot and its sensors. 

- Run the following command on the remote PC: `ros2 launch turtlebot3_fake_node turtlebot3_fake_node.launch.py`.
- You can now run the *teleoperation* and the *navigation* nodes as if you were connected to the real TurtleBot but without any map.
- That's a nice way to test your code before running it on the real robot.

### 5.3. Gazebo Simulation 
If you want to test your code in a more realistic environment, you can use Gazebo to simulate the TurtleBot. 

#### Required steps
You can start a simulation by running the following command on the remote PC: `ros2 launch turtlebot3_gazebo {world-name}.launch.py`.
This will open a Gazebo window with the TurtleBot in a simulated environment. You can now run the *teleoperation* and the *navigation* nodes as if you were connected to the real TurtleBot.

The world-name can be either:
- `empty_world` : an empty world with only the TurtleBot
- `turtlebot3_world` : a world with a few obstacles
- `turtlebot3_house` : a world with a house and a few obstacles

We have created a Gazebo map that closely resembles the one you will use during the exam. To launch it, open a terminal and go into the `turtlebot3_ws` by running the command `cd ~/turtlebot3_ws`. This is where the file map.sdf is. Then, run `gazebo map.sdf`.
#### Running SLAM
You can also run the SLAM node in Gazebo to map the environment. You can find the instructions [here](https://emanual.robotis.com/docs/en/platform/turtlebot3/slam/#run-slam-nodes). (Make sure to check for *humble* ROS2 version)

1. Launch the SLAM node: `ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True`
2. Launch the teleoperation node: `ros2 run turtlebot3_teleop teleop_keyboard`
3. Move the TurtleBot around to complete the map.

Now you can save the map as earlier and navigate in the simulated environment.


---
