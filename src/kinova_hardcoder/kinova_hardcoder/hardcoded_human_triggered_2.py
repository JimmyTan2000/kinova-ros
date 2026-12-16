import json
import os
import requests
import threading
from datetime import datetime, timezone

import rclpy
import time
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from std_msgs.msg import Bool
from std_msgs.msg import String


# ==============================
# Joint targets
# ==============================

HOME_POS = [
    0.0956808199323627, -0.6404470989543976, -0.8565876551285747,
    -0.15044303524301217, -1.340576703201907, -1.5252115310482282
]

# S1
SPICE1_POS = [
    -0.18167232744971695, -0.1937204682212359, -0.7336082023108954,
    -0.28588341880117163, -1.067324657450981, -1.459641841849387
]
SPICE1_LIFT = [
    -0.19710747649559934, -0.5133338874926974, -1.5316441303452057,
    -0.4445961018610989, -0.5970503563593388, -1.1603675164550795
]

SPICE1_PLACE = [
    -0.5692757167186846, 0.18417068880259113, -0.6973812220025479,
    -0.17549379372073393, -0.581396295471853, -1.467787386359504
]

SPICE1_RAISE = [
    -0.5979323953123723, -0.004968925961870596, -1.3848027541604164,
    -0.2509885516700816, -0.2933013877014785, -1.3743216173743003
]

# S2
SPICE2_POS = [
    0.21604052118573083, 0.08232354407036693, -0.4368585536299818,
    0.07894411748273249, -1.2129122173945603, -1.6521090264616314
]
SPICE2_LIFT = [
    0.22525039802549734, -0.1762549251602783, -1.115430934117736,
    0.06526843990647173, -0.7275106286790498, -1.6365790688809438
]
SPICE2_PLACE = [
    -0.31819501967488595, 0.035988311140406334, -0.8085394353735822,
    -1.1460807224712397, -1.080855113685237, -0.8563026968919356
]

SPICE2_RAISE = [
    -0.2218700809433738, 0.027828481267755226, -1.4618554613474615,
    -1.3928257932603891, -1.2704567369645563, -0.21838133991537045
]

# CUP_POS

CUP_POS = [
    -0.009075520362772593, 0.468999212851226, -0.20540269065897743,
    -0.08216171542225315, -0.8866952238841384, -1.5434163676277919
]
CUP_LIFT = [
    -0.02845054992531626, 0.21955309750549085, -1.0655850806269402,
    -0.10439058840892645, -0.4008803125674474, -1.468118150966892
]


CUP_PLACE = [
    -0.44490609381198354, -0.1441510508515913, -0.6347015952186608, 
    -1.0094610911823931, -1.270071111238713, -1.1905975906207864
]

CUP_RAISE = [
    -0.8625153190828732, -0.5606167147503998, -1.633857318246883,
    -0.7738698716707129, -0.6407911793672358, -0.95787779139643
]





class HardcodedSequenceNode(Node):

    def __init__(self):
        super().__init__('hardcoded_sequence_node')

        # Configuration
        self.test_mode = False
        self.clear_delay_sec = 5.0
        self.test_step_delay = 0.5
        self.arm_duration_sec = 6

        # Gripper settings
        self.grip_close_spice = 0.65
        self.grip_close_cup = 0.4
        self.grip_open = 0.0

        # Trigger state
        self.sequence_running = False
        self.ready_to_trigger = True
        self.last_clear_time = None
        self.human_present = False
        self.fatigue_detected = False
        self.coffee_running = False
        self.current_task_id = None
        self.current_task_type = None
        self.current_step_name = None

        # Plan state
        self.human_seen_once = False # To prevent triggering cleanup at startup
        self.plan_index = 0
        self.current_arm_goal = None
        self.cup_task_done = False
        self.assist_mode = True
        self.coffee_brewing_counter = 0
        self.cleanup_counter = 0

        # Subscribers
        self.create_subscription(Bool, '/kitchen/human_present', self.human_callback, 10)
        self.create_subscription(Bool, '/kitchen/reset', self.reset_callback, 10)
        self.create_subscription(Bool, '/kitchen/thumbs_up_detected', self.gesture_callback, 10)
        self.create_subscription(Bool,'/kitchen/fatigue_detected',self.fatigue_callback,10)
        

        # Timer
        self.create_timer(0.1, self._tick_clear_area)

        # Action clients
        self.joint_names = [
            "joint_1", "joint_2", "joint_3",
            "joint_4", "joint_5", "joint_6"
        ]

        self.arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory'
        )

        self.gripper_client = ActionClient(
            self,
            GripperCommand,
            '/robotiq_gripper_controller/gripper_cmd'
        )


        # Robot events
        self.event_pub = self.create_publisher(String, '/api/robot_events', 10)

        # Execution plan
        self.cup_fetch_plan = [
            ("MOVE_HOME", ("arm", HOME_POS)),
            ("OPEN_GRIPPER", ("grip", self.grip_open)),
            ("FETCH_APPROACH", ("arm", CUP_PLACE)),
            ("FETCH_GRIP", ("grip", self.grip_close_cup)),
            ("FETCH_LIFT", ("arm", CUP_LIFT)),
            ("FETCH_DELIVER", ("arm", CUP_POS)),
            ("FETCH_RELEASE", ("grip", self.grip_open)),
            ("FETCH_HOME", ("arm", HOME_POS)),
        ]

        self.cleanup_plan = [
            ("MOVE_HOME", ("arm", HOME_POS)),
            ("OPEN_GRIPPER", ("grip", self.grip_open)),

            ("S1_APPROACH", ("arm", SPICE1_POS)),
            ("S1_GRIP", ("grip", self.grip_close_spice)),
            ("S1_LIFT", ("arm", SPICE1_LIFT)),
            ("S1_PLACE", ("arm", SPICE1_PLACE)),
            ("S1_RELEASE", ("grip", self.grip_open)),
            ("S1_RAISE", ("arm", SPICE1_RAISE)),
            ("RETURN_HOME1", ("arm", HOME_POS)),

            ("S2_APPROACH", ("arm", SPICE2_POS)),
            ("S2_GRIP", ("grip", self.grip_close_spice)),
            ("S2_LIFT", ("arm", SPICE2_LIFT)),
            ("S2_PLACE", ("arm", SPICE2_PLACE)),
            ("S2_RELEASE", ("grip", self.grip_open)),
            ("S2_RAISE", ("arm", SPICE2_RAISE)),
            ("RETURN_HOME2", ("arm", HOME_POS)),

            ("CUP_APPROACH", ("arm", CUP_POS)),
            ("CUP_GRIP", ("grip", self.grip_close_cup)),
            ("CUP_LIFT", ("arm", CUP_LIFT)),
            ("CUP_RAISE", ("arm", CUP_RAISE)),
            ("CUP_PLACE", ("arm", CUP_PLACE)),
            ("CUP_RELEASE", ("grip", self.grip_open)),
            ("CUP_RAISE", ("arm", CUP_RAISE)),
            ("RETURN_HOME3", ("arm", HOME_POS)),
        ]

        self.get_logger().info("System ready. Waiting for human detection...")

    # ==============================
    # Trigger logic
    # ==============================

    def gesture_callback(self, msg: Bool):
        if not msg.data:
            return
        
        if not self.assist_mode:
            return

        if self.sequence_running:
            self.get_logger().info("Thumbs-up ignored: sequence running.")
            return

        if not self.cup_task_done:
            self.get_logger().info("Thumbs-up ignored: cup not ready yet.")
            return

        if self.coffee_running:
            return   # prevent repeated trigger

        self.get_logger().info("Thumbs-up detected → Coffee Brewing ☕️...")

        self.coffee_running = True 
        
        if self.coffee_brewing_counter==0:
        # Use a separate thread to avoid blocking the main ROS loop
            threading.Thread(
                target=self.start_coffee_machine,
                daemon=True
            ).start()


    def human_callback(self, msg: Bool):
        self.human_present = bool(msg.data)

        if self.sequence_running:
            return

        if self.human_present:

            if self.cup_task_done:
                return
            self.human_seen_once = True
            self.assist_mode = True
            #self.start_cup_fetch()
        else:
            self.assist_mode = False
            self.cup_task_done = False


    def _tick_clear_area(self):
        if not self.human_seen_once:
            return
        if self.assist_mode:
            return
        if self.sequence_running:
            self.last_clear_time = None
            return

        if self.human_present:
            self.last_clear_time = None
            self.ready_to_trigger = True
            return

        if not self.ready_to_trigger:
            return

        if self.last_clear_time is None:
            self.last_clear_time = time.time()
            self.get_logger().info("Area clear detected. Starting countdown...")
            return

        if (time.time() - self.last_clear_time) >= self.clear_delay_sec:
            self.get_logger().info("Area clear delay satisfied. Starting sequence.")
            self.last_clear_time = None
            self.ready_to_trigger = False
            self.start_sequence()


    def fatigue_callback(self, msg: Bool):
        self.fatigue_detected = bool(msg.data)

        if self.fatigue_detected:
            self.get_logger().info("Fatigue detected = True")
            if self.fatigue_detected and self.human_present:
                self.get_logger().info("Fatigue + Human present → Starting cup fetch")
                self.start_cup_fetch()




    # ==============================
    # Reset logic
    # ==============================

    def reset_callback(self, msg: Bool):
        if not msg.data:
            return

        self.get_logger().warn("RESET received. Stopping sequence.")
        if self.sequence_running and self.current_task_id:
            self._emit_event(
                event_type="failed",
                status="error",
                fault_code="RESET",
                phase="sequence.reset",
            )

        self.sequence_running = False
        self.plan_index = 0
        self.last_clear_time = None
        self.ready_to_trigger = False
        self.cup_task_done = False

        if not self.test_mode and self.current_arm_goal is not None:
            self.current_arm_goal.cancel_goal_async()

        self.get_logger().info("Returning arm to HOME.")
        self.send_arm_goal(HOME_POS, self.arm_duration_sec)


    # ==============================
    # Sequence control
    # ==============================

    # Fetch cup for coffee brewing when human detected
    def start_cup_fetch(self):
        if self.sequence_running:
            return
        if self.cup_task_done:
            return

        self.get_logger().info("Human detected. Fetching cup.")
        self.sequence_running = True
        self.cup_task_done = True
        self.current_task_id = f"cup_fetch_{int(time.time())}"
        self.current_task_type = "robot.deliver_empty_cup"
        self._emit_event(
            event_type="running",
            status="running",
            phase="sequence.start",
        )
        self.plan = self.cup_fetch_plan
        self.plan_index = 0
        self._execute_current_step()


    # Clean-up sequence when human leaves
    def start_sequence(self):
        self.sequence_running = True
        self.current_task_id = f"cleanup_{int(time.time())}"
        self.current_task_type = "robot.cleanup"
        self._emit_event(
            event_type="running",
            status="running",
            phase="sequence.start",
        )
        self.plan = self.cleanup_plan # add
        self.plan_index = 0
        self._execute_current_step()



    def _execute_current_step(self):
        if self.plan_index >= len(self.plan):
            self.get_logger().info("Sequence finished.")
            self.sequence_running = False
            if self.current_task_id:
                self._emit_event(
                    event_type="succeeded",
                    status="idle",
                    phase="sequence.complete",
                )
                self.current_task_id = None
                self.current_task_type = None
                self.current_step_name = None

            # Check which sequence just finished
            if self.plan == self.cleanup_plan:
                self.get_logger().info("Cleanup complete. Waiting in standby for human.")
                self.ready_to_trigger = False # Prevents _tick_clear_area from looping
            elif self.cleanup_counter == 0:
                # If it was the cup fetch plan, we are ready to trigger cleanup when they leave
                self.ready_to_trigger = True 
                self.cleanup_counter += 1
            return

        state_name, (kind, payload) = self.plan[self.plan_index]
        self.get_logger().info(f"State: {state_name}")
        self.current_step_name = state_name
        if self.current_task_id:
            self._emit_event(
                event_type="running",
                status="running",
                phase="step.start",
                step=state_name,
                kind=kind,
            )

        if kind == "arm":
            self.send_arm_goal(payload, self.arm_duration_sec)
        elif kind == "grip":
            self.send_gripper_goal(payload)


    def _advance(self):
        if not self.sequence_running:
            return
        if self.current_task_id and self.current_step_name:
            self._emit_event(
                event_type="running",
                status="running",
                phase="step.done",
                step=self.current_step_name,
            )
        self.plan_index += 1
        self._execute_current_step()

    # ==============================
    # Arm control
    # ==============================

    def send_arm_goal(self, positions, duration_sec):
        if self.test_mode:
            self.get_logger().info(f"[TEST] Arm → {positions}")

            timer = None

            def done():
                nonlocal timer
                timer.cancel()
                self._advance()

            timer = self.create_timer(self.test_step_delay, done)
            return

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = self.joint_names

        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        goal_msg.trajectory.points = [point]

        future = self.arm_client.send_goal_async(goal_msg)
        future.add_done_callback(self._arm_goal_response)

    def _arm_goal_response(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Arm goal rejected.")
            if self.current_task_id:
                self._emit_event(
                    event_type="failed",
                    status="error",
                    fault_code="ARM_GOAL_REJECTED",
                    phase="step.failed",
                    step=self.current_step_name,
                )
            self.sequence_running = False
            return

        self.current_arm_goal = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._arm_result)

    def _arm_result(self, future):
        self._advance()

    # ==============================
    # Gripper control
    # ==============================

    def send_gripper_goal(self, position):
        if self.test_mode:
            self.get_logger().info(f"[TEST] Gripper → {position}")

            timer = None

            def done():
                nonlocal timer
                timer.cancel()
                self._advance()

            timer = self.create_timer(self.test_step_delay, done)
            return

        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = float(position)
        goal_msg.command.max_effort = 100.0

        future = self.gripper_client.send_goal_async(goal_msg)
        future.add_done_callback(self._gripper_goal_response)

    def _gripper_goal_response(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Gripper goal rejected.")
            if self.current_task_id:
                self._emit_event(
                    event_type="failed",
                    status="error",
                    fault_code="GRIPPER_GOAL_REJECTED",
                    phase="step.failed",
                    step=self.current_step_name,
                )
            self.sequence_running = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._gripper_result)

    def _gripper_result(self, future):
        self._advance()

    # ==============================
    # Robot event publishing
    # ==============================
    def _emit_event(self, *, event_type: str, status: str, fault_code: str | None = None, **extra):
        if not self.current_task_id:
            return

        payload = {
            "task_id": self.current_task_id,
            "task_type": self.current_task_type,
            "event_type": event_type,
            "status": status,
            "fault_code": fault_code,
            "ts": datetime.now(timezone.utc).isoformat(),
        }
        payload.update({k: v for k, v in extra.items() if v is not None})
        msg = String()
        msg.data = json.dumps(payload)
        self.event_pub.publish(msg)

    # ==============================
    # Home Assistant integration
    # ==============================

    def start_coffee_machine(self):
        try:
            self.coffee_brewing_counter +=1
            BASE_URL = os.environ.get("HA_URL", "http://homeassistant.local:8123")
            TOKEN = os.environ.get("HA_TOKEN", "")

            url = f"{BASE_URL}/api/services/select/select_option"

            headers = {
                "Authorization": f"Bearer {TOKEN}",
                "Content-Type": "application/json",
            }

            payload = {
                "entity_id": "select.coffee_maker_active_program",
                "option": "consumer_products_coffee_maker_program_beverage_hot_water"
            }

            response = requests.post(
                url,
                headers=headers,
                json=payload,
                timeout=5
            )

            if response.status_code == 200:
                self.get_logger().info("Coffee machine triggered successfully.")
            else:
                self.get_logger().warn(
                    f"Coffee machine returned {response.status_code}: {response.text}"
                )
            

        except Exception as e:
            self.get_logger().error(f"Coffee machine error: {e}")

        finally:
            self.coffee_running = False



def main(args=None):
    rclpy.init(args=args)
    node = HardcodedSequenceNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
