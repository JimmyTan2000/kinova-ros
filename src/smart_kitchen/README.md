# Purpose of this package:
This is a working pipeline of the whole smart kitchen that includes: 
- Human detection 
- Spice detection 
- Coordinate estimation using ArUco tags 
- Spice return (return location TBD)

# Important notes:
Before running this code, you should have already done camera calibration. Refer to the README.md in the root of this repository. 

# Testing individual components:
## Test Camera & Calibration (Hardware Layer)
`Goal`: Ensure the webcam is publishing images and the calibration data (intrinsics) correctly.
```bash
ros2 run usb_cam usb_cam_node_exe --ros-args -p camera_info_url:="file://$HOME/workspace/ros2_kortex_ws/src/smart_kitchen/config/c920.yaml"
```
Remember to `change the path` of the camera intrinsics accordingly! 

**Verification:** Open a new terminal and check the topic. You should see valid k and d matrices (not zeros).
```bash
ros2 topic echo /camera_info --once
```

## Human Detector
`Goal`: Confirm the YOLO model loads and detects people.
```bash
# Terminal 2 (Keep Camera running in Terminal 1)
source install/setup.bash
ros2 run smart_kitchen human_detector --ros-args -p camera_topic:=/image_raw
```
**Verification:** Walk in front of the camera.
- **Log Output:** [WARN] HUMAN DETECTED
- **Topic Check:** ros2 topic echo /kitchen/human_present should flip between True and False.

## ArUco Tracker
`Goal:` Confirm that 3D math is working using our specific camera calibration (in my specific case, c920.yaml). 

```bash
# Terminal 2 (Stop Human Detector first)
source install/setup.bash
ros2 run smart_kitchen aruco_tracker --ros-args -p camera_topic:=/image_raw -p info_topic:=/camera_info
```
**Verification:** Hold an ArUco tag in front of the camera.
```bash
ros2 topic echo /kitchen/spice_location_xyz
```
**Sanity Check:** If you move the tag straight back (away from the camera), only the z value should increase. If x or y drift significantly while moving straight back, your calibration might need to be redone.

## Kitchen Controller (Logic Layer)
**Goal:** Confirm the robot arm moves in simulation when it receives a command.

### Step A: Launch the simulation
```bash
# Terminal 1 (Close camera)
source install/setup.bash
ros2 launch kinova_gen3_6dof_robotiq_2f_85_moveit_config robot.launch.py robot_ip:=yyy.yyy.yyy.yyy use_fake_hardware:=true
```

### Step B: Run controller
```bash
# Terminal 2
source install/setup.bash
ros2 run smart_kitchen kitchen_controller
```

### Step C: Send a Fake Signal
Since the camera is off, manually trigger the robot to move to a specific point (e.g., x=0.3, y=0.0, z=0.3).
```bash
# Terminal 3
ros2 topic pub --once /kitchen/spice_location_xyz geometry_msgs/msg/Point "{x: 0.3, y: 0.0, z: 0.3}"
```
### Step D: Trigger a RESET [Safety Interrupt!]
At any time during execution, you can safely interrupt the robot and send it back to the home position using the reset topic:
```bash
# Terminal 3
ros2 topic pub --once /kitchen/reset std_msgs/msg/Bool "{data: true}"
```

**Verification:** Watch the robot in RViz move to that coordinate.
