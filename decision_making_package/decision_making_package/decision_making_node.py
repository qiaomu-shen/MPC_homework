#!/usr/bin/env python

# Import Python:
import time
import numpy as np
from typing import List

import rclpy
from rclpy.node import Node
from decision_making_interface.msg import (
    EhmiDecisionResult,
    PedestrianIntentionStateList,
)

from std_msgs.msg import Float64

from crossing_gui_ros2_interfaces.msg import SimulationOutput
from crossing_gui_ros2_interfaces.srv import GetGuiParam

from .vehicle_class_definition import Vehicle
from .pedestrian_class_definition import Pedestrian


# Constants:
TIMER_PERIOD = 0.2
PREDICTION_HORIZON = 10

VEHICLE_ACCELERATION_MAX = 1.5
VEHICLE_ACCELERATION_MIN = -6

class DecisionMakingNode(Node):
    def __init__(self):
        super().__init__("decision_making_node")

        # ===== Creating Subscriber and Publisher ===== #
        self.ped_intention_subscription = self.create_subscription(PedestrianIntentionStateList, "relevant_pedestrian/intention_position", self.pedestrian_intention_state_list_callback, 10)

        self.decision_result_publisher = self.create_publisher(EhmiDecisionResult, "negotiation_node/out/decision_result", 10)

        self.get_gui_param_client = self.create_client(GetGuiParam, '/gui/get_gui_param')
        while not self.get_gui_param_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('/gui/get_gui_param service not available, waiting...')

        # Initialize the decision result message:
        self.ehmi_decision_result_message= EhmiDecisionResult()
        self.ehmi_decision_result_message.vehicle_acceleration_desired = 0.0 # float64

        self.state_data_received = False
        self.timer = self.create_timer(TIMER_PERIOD, self.timer_callback)

        # Initialize the vehicle and pedestrian objects: 
        # Values are overwritten from simulation output once started
        self.vehicle = Vehicle(initial_displaymessage="decision node init")
        self.pedestrian = Pedestrian(initial_displaymessage="decision node init", TIMER_PERIOD=TIMER_PERIOD)

        self.Index = 0

        self.get_logger().info("Decision making node ready")


    def pedestrian_intention_state_list_callback(self, ped_list: PedestrianIntentionStateList) -> None:
        """
        Callback function for handling PedestrianIntentionStateList.

        Args:
            ped_list (PedestrianIntentionStateList): List of pedestrian intention states.

        PedestrianIntentionStateList message definition:
            std_msgs/Header header
            PedestrianIntentionState[] pedestrian_states
                std_msgs/Header header
                string id
                float64 intention
                float64[2] position
                float64[2] velocity
        """
        # All state information is relative to the vehicle (position and velocity)
        # Variables called _relative are relative to vehicle
        # Variables called _absolute are relative to pedestrian crossing at [0,0]

        # Check how long the PedestrianIntentionStateList is:
        pedestrian_states = list(ped_list.pedestrian_states)
        num_pedestrians = len(pedestrian_states)

        if num_pedestrians == 0:
            # No data.
            self.get_logger().error("No data received, where am I? - existential crisis.")

        # Entry 0 is always the pedestrian crossing, followed by pedestrians (only 1 in PTCE homework)
        elif num_pedestrians > 0:
            # Pedestrian crossing position is available.
            if not self.state_data_received:
                self.get_logger().info("Received simulation data for the first time, starting control")
                self.state_data_received = True

            crossing_relative = { "position" : np.array([pedestrian_states[0].position[0],
                                                         pedestrian_states[0].position[1]]),
                                 "velocity" : np.array([pedestrian_states[0].velocity[0],
                                                         pedestrian_states[0].velocity[1]]) }

            vehicle_absolute = { "position" : -crossing_relative["position"],
                                "velocity" : -crossing_relative["velocity"] }

            self.vehicle.state = np.array([vehicle_absolute["position"][0],
                                          vehicle_absolute["velocity"][0],
                                          vehicle_absolute["position"][1],
                                          vehicle_absolute["velocity"][1]])

            if num_pedestrians > 1:
                # Pedestrian crossing and at least 1 pedestrian data are available.
                # We assume that the first pedestrian in the list is the relevant one.

                pedestrian_relative = { "position" : np.array([pedestrian_states[1].position[0],
                                                    pedestrian_states[1].position[1]]),
                                        "velocity" : np.array([pedestrian_states[1].velocity[0],
                                                    pedestrian_states[1].velocity[1]]) }

                pedestrian_absolute = { "position" : pedestrian_relative["position"] - crossing_relative["position"],
                                       "velocity" : pedestrian_relative["velocity"] + vehicle_absolute["velocity"] }

                self.pedestrian.update_pedestrian_state([pedestrian_absolute["position"][0],
                                                         pedestrian_absolute["velocity"][0],
                                                         pedestrian_absolute["position"][1],
                                                         pedestrian_absolute["velocity"][1],
                                                         pedestrian_states[1].intention,
                                                         pedestrian_states[1].id])

                distance_ped_to_cross = np.linalg.norm(pedestrian_absolute["position"])
                distance_veh_to_cross = np.linalg.norm(vehicle_absolute["position"])

                self.Index = 2 # Default: +
                if np.linalg.norm(pedestrian_absolute["velocity"]) > 0:
                    if distance_veh_to_cross <= 20:
                        if np.dot(vehicle_absolute["position"], vehicle_absolute["velocity"]) < 0:
                            # Vehicle is moving towards crossing
                            if distance_ped_to_cross <= distance_veh_to_cross:
                                # Pedestrian is closer to crossing
                                if np.dot(pedestrian_absolute["position"], pedestrian_absolute["velocity"]) < 0:
                                    # Pedestrian is moving towards crossing
                                    self.Index = 0 #--
                                else:
                                    self.Index = 1 #-


        else:
            # Something went wrong.
            self.get_logger().error("Invalid PedestrianIntentionStateList length")

    
    def simple_controller_and_publish(self):
            
        # Simple P controller to keep the desired velocity.
        if self.Index == 0:
            Kp = 0.5
            vehicle_input = Kp * (0.0 - self.vehicle.x_speed)
            vehicle_input = max(VEHICLE_ACCELERATION_MIN, min(vehicle_input, VEHICLE_ACCELERATION_MAX)) # deceleration limits
            displaymessage = "stopping"
                
        elif self.Index == 1:
            Kp = 0.3
            vehicle_input = Kp * (0.0 - self.vehicle.x_speed)
            vehicle_input = max(VEHICLE_ACCELERATION_MIN, min(vehicle_input, VEHICLE_ACCELERATION_MAX)) # deceleration limits
            displaymessage = "breaking"

        elif self.Index == 2:
            Kp = 0.4
            vehicle_input = Kp * (8.0 - self.vehicle.x_speed)
            vehicle_input = max(VEHICLE_ACCELERATION_MIN, min(vehicle_input, VEHICLE_ACCELERATION_MAX)) # acceleration limits
            displaymessage = "accelerating"
        else:
            vehicle_input = 0.0
            displaymessage = "undefined behavior"
        
        # Publish the normal input
        self.ehmi_decision_result_message.vehicle_acceleration_desired = vehicle_input
        self.ehmi_decision_result_message.ehmi_text_message = displaymessage
        self.decision_result_publisher.publish(self.ehmi_decision_result_message)


    def timer_callback(self):
        if self.state_data_received:
            # HERE IS THE CONTROLLER:
            self.simple_controller_and_publish()
        else:
            # Wait after init until data has been received, avoid starting control with invalid data
            return
        



def main(args=None):
    rclpy.init(args=args)
    decision_making_node_instance = DecisionMakingNode()

    try:
        rclpy.spin(decision_making_node_instance)
    except KeyboardInterrupt:
        pass
    finally:
        decision_making_node_instance.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()


