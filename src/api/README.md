# api package

ROS 2 package exposing a minimal HTTP interface for orchestrator integration.

## Run

From the workspace root:

```bash
colcon build --packages-select api
source install/setup.bash
ros2 run api api_server
```

Makefile shortcuts (workspace root):

```bash
make api
```

Default host/port are `0.0.0.0:8080` and can be changed with ROS params:

```bash
ros2 run api api_server --ros-args -p host:=0.0.0.0 -p port:=8081
```

Or:

```bash
make api-8081
```

## Command-to-Event Bridge (Robot Events)

The API server includes the command-to-event bridge internally. It subscribes to
`/api/robot_commands`, executes supported tasks, and publishes `/api/robot_events` so the
orchestrator can show real status + cycle counts. There is no separate bridge node to run.

Supported command types (task_type):
- `go_home`, `robot.go_home`
- `reset`, `robot.reset` (mapped to go_home)

The bridge publishes `/api/robot_events` with `running`, `succeeded`, and `failed` updates and
drives the `/state` fields:
- `status`
- `cycle_count_today` (UTC daily reset)
- `fault_code`
- `last_heartbeat_at`

## Endpoints

- `GET /health`
- `GET /state`
- `GET /events?limit=50`
- `POST /reset`
- `POST /robot-commands`
- `GET /robot-commands/{task_id}`

## Topics

Published:
- `/api/robot_commands` (`std_msgs/String`) JSON command envelope
- `/api/robot_events` (`std_msgs/String`) JSON event payloads
- `/kitchen/reset` (`std_msgs/Bool`) reset signal

Subscribed:
- `/api/robot_commands` (`std_msgs/String`) JSON command envelope (consumed by the bridge)
- `/api/robot_events` (`std_msgs/String`) JSON event payloads
- `/kitchen/human_present` (`std_msgs/Bool`)
- `/kitchen/spice_location_xyz` (`geometry_msgs/Point`)

## Expected Robot Event Payload

`/api/robot_events` expects JSON like:

```json
{
  "task_id": "task_123",
  "event_type": "running|succeeded|failed|error",
  "status": "idle|running|paused|error",
  "fault_code": "E_STOP",
  "ts": "2026-02-25T10:15:12Z"
}
```


## Running coffee machine with HA

Set `HA_URL` and `HA_TOKEN` first (see "Home Assistant" in the main README).

1. In terminal, select program as espresso:


  ```
  curl -X POST   -H "Authorization: Bearer $HA_TOKEN"   -H "Content-Type: application/json"   -d '{
        "entity_id": "select.coffee_maker_selected_program",
        "option": "consumer_products_coffee_maker_program_beverage_espresso"
      }'   $HA_URL/api/services/select/select_option
```

2. In terminal, turn on the program (not sure which works; needs testing):

```
curl -X POST \
  -H "Authorization: Bearer $HA_TOKEN" \
  -H "Content-Type: application/json" \
  -d '{
        "entity_id": "switch.coffee_maker_power"
      }' \
  $HA_URL/api/services/switch/turn_on

```
```
curl -X POST \
  -H "Authorization: Bearer $HA_TOKEN" \
  -H "Content-Type: application/json" \
  -d '{
        "entity_id": "button.coffee_maker_start"
      }' \
  $HA_URL/api/services/button/press

```


3. Check available services:
```
curl -X POST \
  -H "Authorization: $HA_TOKEN" \
  -H "Content-Type: application/json" \
  -d '{
        "entity_id": "binary_sensor.coffee_maker_remote_start"
      }' \
  $HA_URL/api/services/homeassistant/turn_o
  ```
