# Purpose
This package just serves as a boilerplate for path hardcoding. 

## How to run: 
After colcon build, run: 
```bash
source install/setup.bash
ros2 run kinova_hardcoder run_sequence
```

Run this to set the carriage and lift to intended position:
```bash
ros2 topic pub --once /elmo/id1/carriage/position/set std_msgs/msg/Float32 "{data: 0.27}"
ros2 topic pub --once /elmo/id1/lift/position/set std_msgs/msg/Float32 "{data: 0.4}"
```

Run this to test aruco tracker: 
```bash
ros2 topic echo /kitchen/spice_location_xyz
```

Run this to test hardcoded_moveit_sm:
```bash
ros2 topic pub -1 /kitchen/human_present std_msgs/msg/Bool "{data: false}"
ros2 topic pub -1 /kitchen/spice_location_xyz geometry_msgs/msg/PointStamped "{header: {frame_id: '3'}, point: {x: 0.4, y: 0.0, z: 0.2}}"
```
## Fake signals for simulation and testing

Human detected:
```bash
ros2 topic pub -r 5 /kitchen/human_present std_msgs/msg/Bool "{data: true}"
```
Area clear:
```bash
ros2 topic pub -r 5 /kitchen/human_present std_msgs/msg/Bool "{data: false}"
```

Reset:
```bash
ros2 topic pub --once /kitchen/reset std_msgs/msg/Bool "{data: true}"
```

Thumbs-up:
```bash
ros2 topic pub --once /kitchen/thumbs_up_detected std_msgs/msg/Bool "{data: true}"
```


## running coffee machine with ha with terminal

Set `HA_URL` and `HA_TOKEN` first (see "Home Assistant" in the main README).

1.in terminal, turn on the program 
```
curl -X POST \
  -H "Authorization: Bearer $HA_TOKEN" \
  -H "Content-Type: application/json" \
  -d '{
        "entity_id": "select.coffee_maker_active_program",
        "option": "consumer_products_coffee_maker_program_beverage_hot_water"
      }' \
  $HA_URL/api/services/select/select_option
  ```

2.or in node: simply call `node.start_coffee_machine()`

## fatigue detection commands:
ros2 topic pub /kitchen/fatigue_detected std_msgs/msg/Bool "{data: true}" --once
this keeps publishing true to this topic until we `ctrl+c`to stop it.




