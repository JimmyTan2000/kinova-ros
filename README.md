# Kinetic Kitchens

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python](https://img.shields.io/badge/Python-3.12%2B-blue.svg)](https://www.python.org/)
---

# Overview

A kitchen assistant robot built around a ceiling-mounted Kinova Gen3 arm. It was a four-person team project at LMU Munich (January–February 2026).

In the main demo, the robot:

1. detects when a person is in the kitchen
2. fetches them a cup when they seem tired (this signal is simulated)
3. starts the coffee machine through Home Assistant when they give a thumbs-up
4. puts the spice jars and cup away after they leave

The main demo uses recorded arm positions. A separate node, `spice_return_moveit`, finds the jars with the arm's camera instead.

## My part (Jimmy Tan)

- **First full pipeline** (`smart_kitchen`): person detection with YOLO, locating jars in 3D with ArUco tags, and motion planning with MoveIt.
- **Camera-guided spice return** (`spice_return_moveit`): finds each jar by its tag, converts its position to the robot's coordinate frame, then plans a straight approach and lift.
- **Pick-and-place sequences** (`kinova_hardcoder`): the original scripted sequences, and work with Anqi on the state machine behind the main demo.
- **Integration and documentation.**

My teammates built the gesture detection and Home Assistant integration (Jiacheng), the human-triggered state machine (Anqi), and the API bridge (Gabriel).

## Status

Finished and archived. Known limitations:

- If an arm or gripper movement fails partway, the sequence still continues to the next step.
- The offset between camera and gripper was tuned by hand, not calibrated.

# Prerequisites

- ROS2 Jazzy
- Python 3.12.3

# Hardware Required
- Kinova Gen 3 (6DoF)
- Kinova Vision
- Azure Kinect 
- Robotiq 2F-85 
- Elmo carriage and lift

# Installation
> [!NOTE]
> If you haven't already installed ROS2 Jazzy, follow the [official installation guide](https://docs.ros.org/en/jazzy/Installation.html).

Install dependencies:

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep
```

Initialise rosdep (if not already done):

```bash
sudo rosdep init
rosdep update
```

# Workspace Setup

1. **Clone this repository:**

```bash
git clone https://github.com/JimmyTan2000/kinova-ros.git
cd kinova-ros
```

2. **Install package dependencies:**

```bash
rosdep install --from-paths src --ignore-src -r -y
```

3. **Build the workspace:**

```bash
colcon build
```

4. **Source the workspace:**

```bash
source install/setup.bash
```

> [!TIP]
> Add `source ~/kinova-ros/install/setup.bash` to your `~/.bashrc` to automatically source the workspace in new terminals.

# Usage
0. If you have already got the Kinova, carriage and life driver running, skip to step 1. If not, run them by: 

&emsp; `Kinova Driver (without MoveIt)`:
```bash
ros2 launch kortex_bringup gen3.launch.py robot_ip:=<ROBOT_IP> dof:=6 launch_rviz:=true gripper:=robotiq_2f_85
```
&emsp; `Elmo`: 
```bash
ros2 launch elmo elmo_launch.py
```
1. First, set the carriage and lift to our starting position by: 
```bash
ros2 topic pub --once /elmo/id1/carriage/position/set std_msgs/msg/Float32 "{data: 0.27}"
ros2 topic pub --once /elmo/id1/lift/position/set std_msgs/msg/Float32 "{data: 0.4}"
```

2. Secondly, run the human detector node. For this, we will use the `Azure Kinect` camera. Run the driver by running the following command. Change the IP address according to your setup. 
```bash
ros2 launch azure_kinect_ros_driver driver.launch.py
```

&emsp; Then, start the human detector node by: 
```bash
source install/setup.bash
ros2 run human_detector human_detector
```

2. Next, launch the gesture detection node. For this we use the `Kinova Vision` camera that is mounted in the robotic arm behind the gripper. Launch the camera by the following command (again change the IP address accordingly!).
```bash
ros2 launch kinova_vision kinova_vision.launch.py launch_depth:=false device:=<ROBOT_IP>
```
&emsp; Then, start the gesture detection node by: 
```bash
source install/setup.bash
ros2 run gesture_detection thumbs_up_node
```

3. Additionally, launch the control node of our code. Run the code by: 
```bash
source install/setup.bash
ros2 run kinova_hardcoder hardcoded_triggered_full
```

4. Lastly (and optionally), run our API server and ROS event bridge. This step is necessary for our app to react to the robot state as well as interacting with it. 
```bash
source install/setup.bash
ros2 run api api_server
```

> [!TIP]
> Each packages contains their own README for more detailed documentation. 

# Home Assistant

The coffee machine is controlled through [Home Assistant](https://www.home-assistant.io/). Set these environment variables before running the nodes in `kinova_hardcoder`:

```bash
export HA_URL="http://<HOME_ASSISTANT_IP>:8123"
export HA_TOKEN="<your long-lived access token>"
```

Never commit the token.

# Docker Compose (ROS API Bridge)
> [!Optional]

For macOS (including Apple Silicon), you can run the `api` package without installing ROS locally.

1. Start Colima:
```bash
colima start --arch aarch64 --cpu 4 --memory 8
```

2. From this repository root, start the API bridge:
```bash
docker compose up --build ros-api
```

3. Test from another terminal:
```bash
curl http://localhost:8080/health
curl http://localhost:8080/state
```

See `/kinova-ros/docs/DOCKER.md` for full Docker flow and dependency wiring details.

# RViz Simulation Setup
The following steps are extracted from the official [Kinova Repository](https://github.com/Kinovarobotics/ros2_kortex). 
1. **For MoveIt, install and use Cyclone DDS**
```bash
sudo apt install ros-$ROS_DISTRO-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```
2. **Make sure that `colcon`, its extensions, and `vcs` are installed:**
```bash
sudo apt install python3-colcon-common-extensions python3-vcstool
```
3. **Cd into this workspace (if you haven't already).**
4. **At the root of this workspace, pull relevant packages:**
```bash
git clone https://github.com/Kinovarobotics/ros2_kortex.git src/ros2_kortex
vcs import src --skip-existing --input src/ros2_kortex/ros2_kortex.$ROS_DISTRO.repos
vcs import src --skip-existing --input src/ros2_kortex/ros2_kortex-not-released.$ROS_DISTRO.repos
```
5. **Pull additional simulation packages for Gazebo. Since we are on ROS2 Jazzy, run:**
```bash
vcs import src --skip-existing --input src/ros2_kortex/simulation.jazzy.repos
```
6. **Install MoveIt:**
```bash
sudo apt install ros-jazzy-moveit
```
7. Follow the instructions to install [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/getstarted/)

8. **Install dependencies, compile, and source the workspace:**
```bash
rosdep install --ignore-src --from-paths src -y -r
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

# Camera Calibration Using Checkerboard 
For this tutorial, we use A4 sized 8x6 25mm checkerboard available [here](https://markhedleyjones.com/media/projects/calibration-checkerboard-collection/Checkerboard-A4-25mm-8x6.pdf).

1. Install the calibration library:
```bash
sudo apt update
sudo apt install ros-jazzy-camera-calibration
```

2. Start the camera (webcam for my case)
```bash
ros2 run usb_cam usb_cam_node_exe
```

3. Run the calibrator
```bash
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 --ros-args -r image:=/image_raw -r camera/set_camera_info:=/usb_cam/set_camera_info
```

`Note:` The image and camera mapping might be a little different for your case. Check with: 
```bash
ros2 topic list
```
```bash
ros2 service list
```
4. A popup should appear. Bring the checker board in and out, left and right, up and down, until the calibrate button lights up. Click it, then click save. 

5. The calibration data should be saved to this path: `/tmp/calibrationdata.tar.gz`. Check your terminal to be sure. 

6. Navigate to that file, and uncompress it. 
```bash
cd /tmp
tar -zxvf calibrationdata.tar.gz
```
7. See whats inside:
```bash
ls
```
You will see a bunch of .png images (the snapshots it took) and two important files: `ost.txt` and `ost.yaml`.
8. Move the .yaml file to your package:
```bash
mkdir -p ~/ros2_ws/src/smart_kitchen/config
mv /tmp/ost.yaml ~/ros2_ws/src/smart_kitchen/config/c920.yaml
```
`Note`: this path should be your current workspace path, change when necessary! My camera was c920 and thus the file name. This would change with different cameras.
9. Change the camera_name to whatever your camera node expects. For my case it is `usb_cam`. Open the file:
```bash
nano ~/ros2_ws/src/smart_kitchen/config/c920.yaml
```
and change it accordingly. 

10. Now, run the `usb_cam` node (might be different for different cameras!)
```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -p camera_info_url:=file://$HOME/ros2_ws/src/smart_kitchen/config/c920.yaml
```
11. Verify: 
Open a new terminal and listen to the info topic:
```bash
ros2 topic echo /camera_info
```
You should now see real numbers (your calibration data) inside the K and D matrices instead of zeros!

# Configuration

The joint controller node supports the following parameters:

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `joint_names` | list | `['joint_1', ..., 'joint_6']` | List of joint names |
| `publish_rate` | float | `10.0` | Rate at which to publish commands (Hz) |

Example with custom parameters:

```bash
ros2 run robot joint_controller --ros-args \
  -p joint_names:="['joint_1','joint_2','joint_3','joint_4','joint_5','joint_6']" \
  -p publish_rate:=20.0
```

# Topics

### Subscribed Topics

- `/joint_states` (`sensor_msgs/JointState`) - Current joint positions, velocities, and efforts

### Published Topics

- `/joint_trajectory` (`trajectory_msgs/JointTrajectory`) - Joint trajectory commands

# Package Structure

```
kinova-ros/
├── src/
│   └── robot/              # Python package for robot control
│       ├── robot/
│       │   ├── __init__.py
│       │   └── joint_controller.py
│       ├── resource/
│       │   └── robot
│       ├── package.xml
│       ├── setup.py
│       └── setup.cfg
├── .gitignore
├── LICENSE
└── README.md
```

# Development

### Building

Build the entire workspace:

```bash
colcon build
```

Build with debug symbols:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

Build specific package:

```bash
colcon build --packages-select robot
```

### Testing

Run tests for all packages:

```bash
colcon test
```

View test results:

```bash
colcon test-result --all
```

### Cleaning

> [!WARNING]
> This will remove all build artifacts. You'll need to rebuild the workspace afterwards.

To clean the workspace:

```bash
rm -rf build/ install/ log/
```

# Authors

Developed by the Kinetic Kitchen team:

- Jimmy Tan ([@JimmyTan2000](https://github.com/JimmyTan2000))
- Gabriel Hamalwa ([@gabrielhamalwa](https://github.com/gabrielhamalwa))
- Jiacheng Chen ([@JiachengChen702](https://github.com/JiachengChen702))
- Anqi ([@AnQ777](https://github.com/AnQ777))

# License

This project is licensed under the MIT Licence - see the [LICENSE](LICENSE) file for details.

`src/ros2_controllers` contains packages from [ros-controls/ros2_controllers](https://github.com/ros-controls/ros2_controllers), licensed under the Apache License 2.0 - see [src/ros2_controllers/LICENSE](src/ros2_controllers/LICENSE).

# Contributing

Contributions are welcome! Please feel free to submit a Pull Request.

---

**Maintained by [PHRI Kinetic Kitchen](https://github.com/phri-kinetic-kitchen)**
