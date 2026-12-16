ros2 launch kinova_vision kinova_vision.launch.py launch_depth:=false device:=ROBOT_IP
ros2 launch azure_kinect_ros_driver driver.launch.py
ros2 launch kinova_gen3_6dof_robotiq_2f_85_moveit_config robot.launch.py robot_ip:=ROBOT_IP use_fake_hardware:=false

ros2 topic pub -r 5 /kitchen/human_present std_msgs/msg/Bool "{data: false}"
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.8, max_effort: 100.0}}"
ros2 launch kortex_bringup gen3.launch.py robot_ip:=ROBOT_IP dof:=6 launch_rviz:=true gripper:=robotiq_2f_85
ros2 launch rosbridge_server rosbridge_websocket_launch.xml delay_between_messages:=0.0
ros2 launch elmo elmo_launch.py
ros2 launch kortex_bringup gen3.launch.py robot_ip:=ROBOT_IP dof:=6 launch_rviz:=true gripper:=robotiq_2f_85




ros2 topic pub /joint_trajectory_controller/joint_trajectory trajectory_msgs/JointTrajectory "{
  joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [
    { 
      positions: [-0.4448022305294703, -0.14405091599460462, -0.6351010693821726, -0.9870804180135844, -1.3188660813633621, -1.2040918278642172], 
      time_from_start: { sec: 10 } 
    }
  ]
}" -1


[0.21604052118573083, 0.08232354407036693, -0.4368585536299818, 0.07894411748273249, -1.2129122173945603, -1.6521090264616314]
