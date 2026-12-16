Trick the TF tree. Fake hardware doesn't load the camera link, so we have to manually tell ROS that the camera is attached to the gripper so the math doesn't crash.

```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 end_effector_link camera_color_optical_frame
```

Run your unified python script. It will automatically start the sequence and pause at WAIT_ARUCO_3.

```bash
ros2 topic pub --once /kitchen/spice_location_xyz geometry_msgs/msg/PointStamped "{header: {frame_id: '3'}, point: {x: 0.0, y: 0.0, z: 0.30}}"
```
