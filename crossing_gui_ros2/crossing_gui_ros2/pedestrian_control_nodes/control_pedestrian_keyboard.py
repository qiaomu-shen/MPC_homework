#!/usr/bin/env python3
"""
    Node for controlling the pedestrian object.
    This node publishes the speed information for the pedestrian object in the GUI.
"""

"""
TODOS:

"""

# ================= Imports: =================
# Python:
import numpy as np

import time

from typing import Callable, Optional

# Pygame:
import os

os.environ["SDL_AUDIODRIVER"] = "dsp"  # to avoid alsa errors under WSL
from crossing_gui_ros2.simulation_gui_node import RED

# ROS2:
import rclpy
from rclpy.node import Node

from rclpy.executors import MultiThreadedExecutor

from rclpy.callback_groups import ReentrantCallbackGroup

from crossing_gui_ros2.simulation_node_functions.create_parameters import (
    DeclareSimulationParameters,
)
from crossing_gui_ros2.simulation_node_functions.vehicle_class_definition import Vehicle
from crossing_gui_ros2.simulation_node_functions.pedestrian_class_definition import (
    Pedestrian,
)

from std_srvs.srv import Empty

# ROS2 message and service definitions:
from crossing_gui_ros2_interfaces.msg import PedestrianSpeedInputMsg, SimulationOutput
from std_msgs.msg import Bool, String

# ================= Constants: =================
# Size of the speedchange on button push:
DELTASPEED = 0.2  # m/s

# Period of publishing the message:
TIMER_PERIOD = 1 / 15  # seconds (~ 15 fps)


class PedestrianControlNode(Node):
    """
    The Node for publishing the pedestrian control message.

    Args:

    Attributes:
    """

    def __init__(self):
        super().__init__("pedestrian_control_node")

        # ========== Initialize ROS2 things ==========

        # Declare node paramerers:
        parameter_declarator = DeclareSimulationParameters(
            self.declare_parameter, self.get_parameter
        )
        parameter_declarator.declare_parameters_for_pedestrian_control_node()

        # Create timer for publishing:
        self.timer = self.create_timer(TIMER_PERIOD, self.timer_callback)

        # Create publishers:
        self.publisher_pedestrian_speed_input = self.create_publisher(
            PedestrianSpeedInputMsg, "simulation/input/pedestrian_speed", 10
        )

        # Create subscribers:
        self.callback_group1 = ReentrantCallbackGroup()
        self.subscriber_simulation_output = self.create_subscription(
            SimulationOutput,
            "simulation/output",
            self.callback_simulation_output,
            10,
            callback_group=self.callback_group1,
        )
        self.subscriber_button_events = self.create_subscription(String, 'keyboard/button_pressed', self.button_event, 10)
        self.subscriber_log_state = self.create_subscription(
            Bool, "logstate", self.callback_log_state, 10
        )

        # Service client:
        self.callback_group = ReentrantCallbackGroup()
        self.reset_vehicle_client = self.create_client(
            Empty, "/reset_vehicle", callback_group=self.callback_group
        )
        # Wait for the service to be available
        while not self.reset_vehicle_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("service not available, waiting again...")

        self.callback_group2 = ReentrantCallbackGroup()
        self.start_log_client = self.create_client(
            Empty, "/startlog", callback_group=self.callback_group2
        )
        # Wait for the service to be available
        while not self.start_log_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Log service not available, waiting again...")

        # Create Pedestrian object to store pedestrian related information:
        self.pedestrian = Pedestrian(
            initial_x_position=self.get_parameter("pedestrian_initial_x").value,
            initial_y_position=self.get_parameter("pedestrian_initial_y").value,
            pedestrian_crossing_x=self.get_parameter("pedestrian_crossing_x").value,
            road_y=self.get_parameter("road_y").value,
        )
        self.vehicle = Vehicle()

        # Create pedestrian input message
        self.pedestrian_speed_input_message = PedestrianSpeedInputMsg()

        self.scenario_in_progress = False
        self.scenario_id = 0
        self.scenario_completion_since: Optional[float] = None

        self.log_running = False

        # ========== Initialize OTHER things: ==========
        # Size of the speedchange on button push:
        self.deltaspeed = DELTASPEED

        self.service_response = None
        self.running_flag = True
        self.pedestrian_y = 0.0

        self.scenario_start_time = time.monotonic()

        self.get_logger().info("Pedestrian controller ready")

        # END OF INIT

    def reset_button_callback(
        self, on_success: Optional[Callable[[], None]] = None
    ) -> None:
        request = Empty.Request()
        future = self.reset_vehicle_client.call_async(request)

        def done_callback(future) -> None:
            try:
                future.result()
            except Exception as exc:
                self.get_logger().error(f"Vehicle reset service failed: {exc}")
                return

            self.pedestrian.reset_to_initial_state()
            self.scenario_in_progress = False
            self.scenario_id = 0
            self.scenario_start_time = time.monotonic()
            self.scenario_completion_since = None
            if on_success is not None:
                on_success()

        future.add_done_callback(done_callback)

    def execute_pedmotion_scenario(self, scenario_id: int) -> None:
        elapsed_time = time.monotonic() - self.scenario_start_time

        if scenario_id == 1:
            # This is an average walking speed of a young male pedestrian, who is relatively sure
            # that he wants to cross the road.

            # There are papers which describe the walking speed of pedestrians in different situations.
            self.pedestrian.y_speed = -1.51
            self.pedestrian.intention = 0.7

        elif scenario_id == 2:
            # Until in negotiation area, go normal with the intention that we want to cross the road.
            # In the negotiation area, slow down to wait goal with the intention not to cross.
            # Upon reaching the negotiation area, change mind directly and cross the road.

            if elapsed_time < 1.0:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.9
            elif 1.0 <= elapsed_time < 3.0:
                self.pedestrian.y_speed = self.pedestrian.y_speed + 0.04
                self.pedestrian.intention = 0.1
            elif 3.0 <= elapsed_time < 4.0:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.9
            else:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.1

        elif scenario_id == 3:
            # Wait until vehicle is near enough, than suprise it with a crossing.
            # This is a border situation. If the distance is bigger, than the vehicle will stop,
            # but if the distance is smaller than the vehicle will not stop and just drive away.

            # trajectories allways cross
            # Generate a random walk signal both for velocity and for intention.

            mean = 0.5  # mean value of intention random walk
            std_dev = 0.5  # in 2 sigma 95% of the values are included
            max_jump = 0.4  # maximum jump in one step

            rand_num = np.random.normal(0, std_dev)
            next_value = self.pedestrian.intention + rand_num
            next_value = min(max(next_value, mean - max_jump), mean + max_jump)
            next_value = max(0.0, min(next_value, 1.0))

            self.pedestrian.intention = next_value

            mean = -1  # mean value of intention random walk
            std_dev = 1  # in 2 sigma 95% of the values are included
            max_jump = 0.4  # maximum jump in one step

            rand_num = np.random.normal(0, std_dev)
            next_value = self.pedestrian.y_speed + rand_num
            next_value = min(max(next_value, mean - max_jump), mean + max_jump)
            next_value = max(-2, min(next_value, 0.0))

            self.pedestrian.y_speed = next_value

        elif scenario_id == 4:
            # We approach the road withouth the intention to cross it.
            # In the negotiation area we go fast with the intention to cross the road.
            # On the pavement we stop if the vehicle is moving.
            # If the vehicle is not moving, we cross the road.

            # This is the perfect test case to see the effect of the decaying intention value.
            # You can see that when the pedestrian is waiting, the prediction is going down,
            # but still the vehicle waits enough not to hit the pedestrian who just changed his mind.

            # Basically when you want to cross the road but you fear being hit by the car.

            if self.pedestrian.y_distance_to_road >= 5.0:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.0
            if 1.5 + 1.5 < self.pedestrian.y_distance_to_road < 1.5 + 5.0:
                self.pedestrian.y_speed = -1.7
                self.pedestrian.intention = 1.0
            if 0.0 < self.pedestrian.y_distance_to_road <= 1.5 + 0.75:
                self.pedestrian.intention = 1.0
                if self.vehicle.x_speed > 1.0:
                    self.pedestrian.y_speed = 0.0
                else:
                    self.pedestrian.y_speed = -1.51
            if self.pedestrian.y_distance_to_road <= 1.5:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 1.0
        elif scenario_id == 5:
            # Slow pedestrian approaching the road with low intention.
            # Than crosses the road with even less intention.

            if elapsed_time < 2.5:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.67
            elif 2.5 <= elapsed_time < 6.5:
                self.pedestrian.y_speed = -1.0
                self.pedestrian.intention = 0.67
            else:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.05

        elif scenario_id == 6:
            # Lets create a situation where the pedestrian is coming, the vehicle stops.
            # In the moment the vehicle moves the pedestrian moves too a little bit.
            # Hopefully the vehicle stopps again, now the pedestrian really crosses the road.

            # for this situation we need to be able to remember what is happening

            if elapsed_time < 3.0:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 1.0
            elif 3.0 <= elapsed_time < 5.5:
                self.pedestrian.y_speed = 0.0
                self.pedestrian.intention = 1.0
            elif 5.5 <= elapsed_time < 6.0:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 1.0
            elif 6.0 <= elapsed_time < 9.0:
                self.pedestrian.y_speed = -1.0
                self.pedestrian.intention = 1.0
            else:
                self.pedestrian.y_speed = -1.51
                self.pedestrian.intention = 0.05

        # Check if scenario is finished:
        road_top_border = (
            10 - 1.5 - 1.0 - 1.0
        )  # road - roadwidth - pavement - extra
        vehicle_leave_scenario = 40 + 3 + 5  # crossing + vehicle + extra
        if (
            self.pedestrian.y_position < road_top_border
            and self.vehicle.x_position > vehicle_leave_scenario
        ):
            if self.scenario_completion_since is None:
                self.scenario_completion_since = time.monotonic()
            elif time.monotonic() - self.scenario_completion_since > 1.0:
                self.scenario_in_progress = False
                self.scenario_id = 0
                self.scenario_completion_since = None
                if self.log_running:
                    self.start_log_callback()
        else:
            self.scenario_completion_since = None

    def start_log_callback(
        self, on_success: Optional[Callable[[], None]] = None
    ) -> None:
        request = Empty.Request()
        future = self.start_log_client.call_async(request)

        def done_callback(future) -> None:
            try:
                future.result()
            except Exception as exc:
                self.get_logger().error(f"Logger service request failed: {exc}")
                return

            if on_success is not None:
                on_success()

        future.add_done_callback(done_callback)

    def start_scenario(self, scenario_id: int) -> None:
        self.scenario_in_progress = True
        self.scenario_id = scenario_id
        self.scenario_start_time = time.monotonic()
        self.scenario_completion_since = None

    def reset_and_start_scenario(self, scenario_id: int) -> None:
        self.reset_button_callback(lambda: self.start_scenario(scenario_id))

    def start_logging_then_scenario(self, scenario_id: int) -> None:
        self.start_log_callback(
            lambda: self.reset_and_start_scenario(scenario_id)
        )

    def adjust_pedestrian_speed(self, delta: float) -> None:
        self.pedestrian.y_speed += delta

    def stop_pedestrian(self) -> None:
        self.pedestrian.x_speed = 0.0
        self.pedestrian.y_speed = 0.0

    def button_event(self, msg: String) -> None:
        button = msg.data
        button_actions: dict[str, Callable[[], None]] = {
            "escape": lambda: setattr(self, "running_flag", False),
            "reset": self.reset_button_callback,
            "log": self.start_log_callback,
            "up": lambda: self.adjust_pedestrian_speed(-DELTASPEED),
            "down": lambda: self.adjust_pedestrian_speed(DELTASPEED),
            "q": lambda: setattr(self.pedestrian, "intention", 0.0),
            "w": lambda: setattr(self.pedestrian, "intention", 0.5),
            "e": lambda: setattr(self.pedestrian, "intention", 1.0),
            "a": lambda: setattr(self.pedestrian, "y_speed", -1.0),
            "s": lambda: setattr(self.pedestrian, "y_speed", -1.5),
            "d": lambda: setattr(self.pedestrian, "y_speed", -2.0),
            "space": self.stop_pedestrian,
        }
        action = button_actions.get(button)
        if action is not None:
            action()
        elif button.isnumeric():
            scenario_id = int(button)
            if self.log_running:
                self.reset_and_start_scenario(scenario_id)
            else:
                self.start_logging_then_scenario(scenario_id)

    def callback_log_state(self, msg: Bool) -> None:
        self.log_running = msg.data

    def callback_simulation_output(self, msg: SimulationOutput) -> None:
        """Callback function for the 'simulation/output' subscriber."""

        self.pedestrian.x_position = msg.pedestrian_x
        self.pedestrian.y_position = msg.pedestrian_y

        self.vehicle.x_position = msg.vehicle_x
        self.vehicle.y_position = msg.vehicle_y
        self.vehicle.x_speed = msg.vehicle_x_speed
        self.vehicle.y_speed = msg.vehicle_y_speed

    def publish_pedestrian_input(self) -> None:

        self.pedestrian_speed_input_message.pedestrian_x_speed = 0.0
        self.pedestrian_speed_input_message.pedestrian_y_speed = self.pedestrian.y_speed
        self.pedestrian_speed_input_message.pedestrian_intention = (
            self.pedestrian.intention
        )
        self.pedestrian_speed_input_message.pedestrian_displaymessage = (
            f"Intention: {self.pedestrian.intention:.2f}"
        )

        # Publish the message into 'Move_Pedestrian_with_arrows' topic:
        self.publisher_pedestrian_speed_input.publish(
            self.pedestrian_speed_input_message
        )

    def timer_callback(self) -> None:
        if self.scenario_in_progress:
            self.execute_pedmotion_scenario(self.scenario_id)

        self.publish_pedestrian_input()


def main(args=None):
    rclpy.init(args=args)
    pedestrian_control_node = None
    executor = None

    try:
        pedestrian_control_node = PedestrianControlNode()
        executor = MultiThreadedExecutor()
        executor.add_node(pedestrian_control_node)
        while rclpy.ok() and pedestrian_control_node.running_flag:
            executor.spin_once(timeout_sec=0.1)
        if not pedestrian_control_node.running_flag:
            pedestrian_control_node.get_logger().info("Shutdown")
    finally:
        try:
            if pedestrian_control_node is not None:
                if executor is not None:
                    executor.remove_node(pedestrian_control_node)
                    executor.shutdown()
                pedestrian_control_node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
