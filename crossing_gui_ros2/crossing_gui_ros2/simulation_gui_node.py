#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# If you use launch files, you have to build the package again!
# Command: colcon build --packages-select crossing_gui_ros2 --symlink-install

# To check for missing dependencies, run following command in the root of your workspace:
# rosdep install -i --from-path src --rosdistro humble -y

"""TODOS:

"""

# ============ SETUP: ============

# Do you want to generate matlab log-files?
LOG = False

# ============ IMPORTS: ============
# Import modules:
import sys
import os
os.environ['SDL_AUDIODRIVER'] = 'dsp'
import pygame

import math

# Import the file "create_parameters.py" which contains the "DeclareSimulationParameters" class:
# (Build the package first, otherwise it won't work, I have no idea why.)
from crossing_gui_ros2.simulation_node_functions import create_parameters

# Import ROS2:
import rclpy
from rclpy.node import Node

# Import ROS2 message definitions:
from crossing_gui_ros2_interfaces.msg import SimulationOutput
from crossing_gui_ros2_interfaces.msg import Log
from std_msgs.msg import String

# Import ROS2 service definitions:
from crossing_gui_ros2_interfaces.srv import GetGuiParam
 
# ============ CONSTANTS: ============
# Color constants:
#            R    G    B
GRAY     = (100, 100, 100)
DARKGREY = (50, 50, 50)
NAVYBLUE = ( 60,  60, 100)
WHITE    = (255, 255, 255)
RED      = (255,   0,   0)
GREEN    = (  0, 255,   0)
DARKGREEN= (  0, 100,   0)
KITGREEN = (  0, 150, 130)
BLUE     = (  0,   0, 255)
YELLOW   = (255, 255,   0)
ORANGE   = (255, 128,   0)
PURPLE   = (255,   0, 255)
CYAN     = (  0, 255, 255)
BLACK    = (  0,   0,   0)
BACKGROUNDCOLOR = KITGREEN
BRIGHTBLUE = (0, 50, 255)
DARKTURQUOISE = (3, 54, 73)

KEYBOARD_WINDOW_HEIGHT = 300

# Speed of the simulation:
FPS = 100

# Asset folder setup:
SCRIPTFOLDER = os.path.dirname(os.path.realpath(__file__))
IMGSFOLDER = os.path.join(SCRIPTFOLDER, 'imgs')
FONTSFOLDER = os.path.join(SCRIPTFOLDER, 'fonts')

# Text constants:
FONTNAME = 'freesansbold.ttf'
FONTNAME = 'AzeretMono-Medium.ttf'
TEXTCOLOR = BLACK
BASICFONTSIZE = 20
pygame.font.init()
FONT = pygame.font.Font(os.path.join(FONTSFOLDER, FONTNAME), BASICFONTSIZE)
TEXTBACKGROUNDCOLOR = None # (Background is set to transparent)

# ============ SPRITE OBJECTS: ============
class Object(pygame.sprite.Sprite):
    """Class for moving objects on the screen.
    Currently there are 2 objects, the vehicle and the pedestrian.
    """

    def __init__(self, image_name, image_width = 100, pixel_per_meter_input = 20):
        """Load the image, scale it and position it according to the coordinates.

        Args:
            image_name (_type_): Filename of an image for the object.
            image_width (int, optional): The width of the image in pixel. Defaults to 100.
        """
        self.pixel_per_meter = pixel_per_meter_input
        pygame.sprite.Sprite.__init__(self)
        self.image = pygame.image.load(os.path.join(IMGSFOLDER, image_name)).convert()
        self.image = self.scaling(self.image, image_width)
        self.image.set_colorkey(BLACK)
        self.rect = self.image.get_rect()
        self.xacceleration = 0.0
        self.yacceleration = 0.0
        self.xspeed = 0.0
        self.yspeed = 0.0
        self.x = 5.0
        self.y = 5.0
        self.displaymessage = "-"
        self.intention = 0.5
        self.rect.center = (self.x * self.pixel_per_meter, self.y * self.pixel_per_meter) # in pixel
        self.onborder = False

    def getx(self):             return self.x
    def gety(self):             return self.y
    def getdisplaymessage(self):return self.displaymessage
    def getxspeed(self):        return self.xspeed
    def getyspeed(self):        return self.yspeed
    def getxacceleration(self): return self.xacceleration
    def getyacceleration(self): return self.yacceleration
    def getonborder(self):      return self.onborder
    def getintention(self):     return self.intention

    def setx(self, x):
        self.x = x; self.rect.center = (self.x* self.pixel_per_meter, self.y* self.pixel_per_meter)
    def sety(self, y):
        self.y = y; self.rect.center = (self.x* self.pixel_per_meter, self.y* self.pixel_per_meter)
    def setdisplaymessage(self, displaymessage):  self.displaymessage = displaymessage
    def setxspeed(self, speed): self.xspeed = speed
    def setyspeed(self, speed): self.yspeed = speed
    def setxaccleration(self, acceleration): self.xacceleration = acceleration
    def setyacceleration(self, acceleration): self.yacceleration = acceleration
    def setonborder(self, onborder): self.onborder = onborder
    def setintention(self, intention): self.intention = intention

    # Scale the loaded image (mainly for car because it was too big on screen):
    def scaling(self,image, target_image_width):
        rect = image.get_rect()
        scaling_factor = target_image_width / rect.width
        original_width  = rect.width
        original_height = rect.height
        scaled_width  = original_width  * scaling_factor
        scaled_height = original_height * scaling_factor
        scaled_image = pygame.transform.scale(image, (scaled_width, scaled_height))
        return scaled_image

    # Draw text next to the object:
    def draw_displaymessage_and_intention(self, surface):
        textsurf = FONT.render(self.displaymessage +  str(self.intention), True, TEXTCOLOR, TEXTBACKGROUNDCOLOR)
        textrect = textsurf.get_rect()
        textrect.topleft = (self.rect.bottomright)
        surface.blit(textsurf, textrect)

    def draw_displaymessage(self, surface):
        textsurf = FONT.render("Display: " + self.displaymessage, True, TEXTCOLOR, TEXTBACKGROUNDCOLOR)
        textrect = textsurf.get_rect()
        textrect.topleft = (self.rect.bottomright)
        surface.blit(textsurf, textrect)

    def draw_intention(self, surface):
        textsurf = FONT.render("Intention: " + str(self.intention), True, TEXTCOLOR, TEXTBACKGROUNDCOLOR)
        textrect = textsurf.get_rect()
        textrect.topleft = (self.rect.bottomright)
        surface.blit(textsurf, textrect)

class Button:
    def __init__(self, screen, x, y, width, height, color, text, text_color):
        self.screen = screen
        self.rect = pygame.Rect(x, y, width, height)
        self.color = color
        self.text = text
        self.text_color = text_color

        self.draw()

    def draw(self):
        pygame.draw.rect(self.screen, self.color, self.rect)
        font = pygame.font.Font(None, 36)
        text = font.render(self.text, True, self.text_color)
        text_rect = text.get_rect(center=self.rect.center)
        self.screen.blit(text, text_rect)

    def is_controller_button_clicked(self, current_mouse_pos):
        return self.rect.collidepoint(current_mouse_pos)
    
# ============ MAIN PROGRAM CLASS: ============

class SimulationGuiNode(Node):
    """Main program class.

    Args:
        Node (_type_): Native ROS2 object
    """

    def __init__(self):
        super().__init__('simulation_gui_node')
        self.running = True
        self.log_running = False

        # Create parameters:
        parameter_declarator = create_parameters.DeclareSimulationParameters(self.declare_parameter, self.get_parameter)
        parameter_declarator.declare_parameters_for_simulation_gui_node()

        # Get parameters from ROS2 parameter server:
        self.getlogger_enable_gui = self.get_parameter('getlogger_enable_gui').value

        # Initialize fps:
        timer_period = 1/100 # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Initialize window:
        self.pixel_per_meter = self.get_parameter('pixel_per_meter').value
        self.window_width = self.meter2pixel(self.get_parameter('window_width').value)
        self.window_height = self.meter2pixel(self.get_parameter('window_height').value)
        self.size = ( self.window_width, self.window_height + KEYBOARD_WINDOW_HEIGHT)

        # Initialize pygame:
        pygame.init()
        self.display_surface = pygame.display.set_mode(self.size)
        pygame.display.set_caption('Pedestrian Crossing Simulation')
        pygame.display.set_icon(pygame.image.load(os.path.join(IMGSFOLDER, "gui_icon.png")))

        simulation_rect = pygame.Rect(0, 0, self.window_width, self.window_height)
        self.sim_surface = self.display_surface.subsurface(simulation_rect)
        self.sim_background = pygame.Surface(self.sim_surface.get_size()).convert()

        ui_rect = pygame.Rect(0, self.window_height, self.window_width, KEYBOARD_WINDOW_HEIGHT)
        self.ui_surface = self.display_surface.subsurface(ui_rect)

        # Subscribers:
        self.is_joy_control = False
        self.subscriber_simulation_output = self.create_subscription(SimulationOutput, 'simulation/output', self.callback_simulation_output, 10)

        # Publishers:
        self.publisher_log = self.create_publisher(Log, 'simulation/output/log', 10)
        self.publisher_keyboard = self.create_publisher(String, 'keyboard/button_pressed', 10)

        # Service clients:
        self.service_server_getguiparam = self.create_service(srv_type=GetGuiParam, srv_name="/gui/get_gui_param", callback=self.service_callback_getguiparam)

        # Sprite group: (otherwise sprites will be deleted)
        self.all_objects = pygame.sprite.Group()

        # Pedestrian setup:
        self.pedestrian = Object("walkingperson.png", self.meter2pixel(self.get_parameter("pedestrian_size").value), self.pixel_per_meter)
        self.pedestrian.setx(self.get_parameter('pedestrian_initial_x').value) # [m]
        self.pedestrian.sety(self.get_parameter('pedestrian_initial_y').value) # [m]
        self.pedestrian.setdisplaymessage('stopping')
        self.pedestrian.setxspeed(0.0) # [m/s]
        self.pedestrian.setyspeed(0.0) # [m/s]
        self.all_objects.add(self.pedestrian)
        self.pedestrian.setonborder(False)

        # Vehicle setup:
        self.vehicle = Object('vehicle.png', self.meter2pixel(self.get_parameter("vehicle_length").value), self.pixel_per_meter)
        self.vehicle.setx(self.get_parameter('vehicle_initial_x').value) # [m]
        self.vehicle.sety(self.get_parameter('vehicle_initial_y').value) # [m]
        self.vehicle.setdisplaymessage('driving')
        self.vehicle.setxspeed(self.get_parameter("vehicle_initial_x_speed").value) # [m/s]
        self.vehicle.setyspeed(self.get_parameter("vehicle_initial_y_speed").value) # [m/s]
        self.all_objects.add(self.vehicle)

        # Road rectangle setup:
        self.road_color = DARKGREY
        self.road_lane_width = 3.0
        # Create Rect object and set virtual attributes:
        self.road_rect = pygame.Rect(1,1,1,1) # dummy values
        self.road_rect.height = self.meter2pixel(self.road_lane_width)
        self.road_rect.width = self.window_width
        self.road_rect.centery = self.meter2pixel(self.get_parameter('road_y').value)
        self.road_rect.left = 0

        self.system_predicted_states = []

        self.system_predicted_states_drawn = []

        self.draw_simulation_background(self.sim_background)
        self.draw_keyboard_ui()

    def meter2pixel(self, meter):
        return meter*self.pixel_per_meter

    def pixel2meter(self, pixel):
        return pixel/self.pixel_per_meter

    def callback_simulation_output(self, msg: SimulationOutput) -> None:
        """
        Save incoming messages from the simulation node.
        """
        self.pedestrian.setx(msg.pedestrian_x)
        self.pedestrian.sety(msg.pedestrian_y)
        self.pedestrian.setxspeed(msg.pedestrian_x_speed)
        self.pedestrian.setyspeed(msg.pedestrian_y_speed)
        self.pedestrian.setdisplaymessage(msg.pedestrian_displaymessage)
        self.pedestrian.setintention(msg.pedestrian_intention)

        self.vehicle.setx(msg.vehicle_x)
        self.vehicle.sety(msg.vehicle_y)
        self.vehicle.setxspeed(msg.vehicle_x_speed)
        self.vehicle.setyspeed(msg.vehicle_y_speed)
        self.vehicle.setxaccleration(msg.vehicle_x_acceleration)
        self.vehicle.setyacceleration(msg.vehicle_y_acceleration)
        self.vehicle.setdisplaymessage(msg.vehicle_displaymessage)


    def service_callback_getguiparam(self, request, response):
        """
        Callback function for the 'getguiparam' service.

        Retrieves the value of a specified parameter and returns it in the response.

        Definition:
        string param_name
        ---
        float64 param_value

        Args:
            request: The service request containing the parameter name.
            response: The service response to be filled with the parameter value.

        Returns:
            The response object with the parameter value set.
        """
        param_name = request.param_name
        param_value = self.get_parameter(param_name).value
        response.param_value = param_value
        return response

    def timer_callback(self):
            """
            Callback function that is called periodically by a timer.
            It handles pygame events, updates the display, and checks for program termination.

            Args:
                None

            Returns:
                None
            """

            self.sim_surface.blit(self.sim_background, (0, 0))
            self.draw_simulation_update()

            self.on_event()

            pygame.display.flip()

            if self.running == False:
                self.get_logger().info("Shutdown")
                pygame.quit()
                sys.exit()
            else:
                self.start_log.text = "START LOG" if not self.log_running else "STOP LOG"
                self.start_log.draw()

    def publish_button_event(self, button):
        msg = String()
        msg.data = button
        self.publisher_keyboard.publish(msg)

    def draw_simulation_background(self, surface):

        def draw_background():
            surface.fill(BACKGROUNDCOLOR)

        def draw_road():
            pygame.draw.rect(surface, self.road_color, self.road_rect)

        def draw_pavement():
            pawement_color = GRAY
            pawement_rect = pygame.Rect(1,1,1,1)
            pawement_rect.width = self.road_rect.width
            pawement_rect.height = self.meter2pixel(1.5)
            pawement_rect.centery = self.road_rect.bottom + pawement_rect.height / 2
            pygame.draw.rect(surface, pawement_color, pawement_rect)

            pawement_rect.centery = self.road_rect.top - pawement_rect.height / 2
            pygame.draw.rect(surface, pawement_color, pawement_rect)

        def draw_grid():
            # Draw 10 meter grid:
            # Draw grid lines
            grid_size = self.meter2pixel(10.0)  # Size of each grid cell in meters
            grid_color = (200, 200, 200)  # Color of the grid lines

            # Calculate the number of grid cells in each direction
            num_cells_x = int(self.window_width / grid_size)
            num_cells_y = int(self.window_height / grid_size)

            # Calculate the coordinates of the pedestrian crossing location
            crossing_x = int(self.meter2pixel(self.get_parameter('pedestrian_crossing_x').value))
            crossing_y = int(self.meter2pixel(self.get_parameter('road_y').value))

            # Draw vertical grid lines
            # Draw line at pedestrian_crossing_x position
            pygame.draw.line(surface, grid_color, (crossing_x, 0), (crossing_x, self.window_height))

            # Draw lines every 10 meters to the left of pedestrian_crossing_x
            for i in range(1, int(crossing_x / grid_size) + 1):
                x = crossing_x - i * grid_size
                pygame.draw.line(surface, grid_color, (x, 0), (x, self.window_height))

            # Draw lines every 10 meters to the right of pedestrian_crossing_x
            for i in range(1, int((self.window_width - crossing_x) / grid_size) + 1):
                x = crossing_x + i * grid_size
                pygame.draw.line(surface, grid_color, (x, 0), (x, self.window_height))

            # Draw horizontal grid lines
            # Draw line at road_y position
            pygame.draw.line(surface, grid_color, (0, crossing_y), (self.window_width, crossing_y))

            # Draw lines every 10 meters above road_y
            for i in range(1, int(crossing_y / grid_size) + 1):
                y = crossing_y - i * grid_size
                pygame.draw.line(surface, grid_color, (0, y), (self.window_width, y))

            # Draw lines every 10 meters below road_y
            for i in range(1, int((self.window_height - crossing_y) / grid_size) + 1):
                y = crossing_y + i * grid_size
                pygame.draw.line(surface, grid_color, (0, y), (self.window_width, y))

        def draw_circle():
            crossing_radius = 5
            crossing_x = int(self.meter2pixel(self.get_parameter('pedestrian_crossing_x').value))
            crossing_y = int(self.meter2pixel(self.get_parameter('road_y').value))
            pygame.draw.circle(surface, (255, 0, 0), (crossing_x, crossing_y), crossing_radius)
            
        # The order is important!
        draw_background()
        draw_road()
        draw_pavement()
        draw_grid()
        draw_circle()

    def draw_simulation_update(self):
        def draw_stateinfo():
            # Draw vehicle information on the bottom of the screen:
            switcher = {
                0: "Vehicle information:",
                1: f"{'a_x':<4} = " + str( round(self.vehicle.getxacceleration(),2) ) + " [m/s^2]",
                2: f"{'v_x':<4} = " + str( round(self.vehicle.getxspeed(),2) ) + " [m/s]",
                3: f"{'x'  :<4} = " + str( round(self.vehicle.getx(),2) ) + " [m]",
                4: f"{'y'  :<4} = " + str( round(self.vehicle.gety(),2) ) + " [m]",
                5: "displaymessage = \"" + self.vehicle.getdisplaymessage() + "\""
            }
            row_count = len(switcher)
            for i in range(row_count):
                textsurf = FONT.render(switcher.get(i,"---"), True, TEXTCOLOR, None)
                textposition = textsurf.get_rect()
                textheight = textposition.height
                textposition.topleft = (10, self.window_height - 10 - row_count*textheight + i*textheight)
                self.sim_surface.blit(textsurf, textposition)


        def draw_vertical_distance(): # currently not used
            pygame.draw.line(self.sim_surface, BLACK, (self.meter2pixel(self.pedestrian.getx()), self.meter2pixel(self.pedestrian.gety())),
                                (self.meter2pixel(self.pedestrian.getx()),self.meter2pixel(self.vehicle.gety())), 3)
            vdist = (self.pedestrian.gety() - self.vehicle.gety())
            vdist = abs(vdist)
            textsurf = FONT.render("{:.2f} [m]".format(vdist), True, TEXTCOLOR, WHITE)
            textrect = textsurf.get_rect()
            textrect.midleft = (self.meter2pixel(self.pedestrian.getx()),
                                self.meter2pixel(self.vehicle.gety() + (self.pedestrian.gety() - self.vehicle.gety())/2))
            self.sim_surface.blit(textsurf, textrect)

        def draw_horizontal_distance(): # currently not used
            pygame.draw.line(self.sim_surface, BLACK, (self.meter2pixel(self.vehicle.getx()), self.meter2pixel(self.vehicle.gety())),
                                (self.meter2pixel(self.pedestrian.getx()),self.meter2pixel(self.vehicle.gety())), 3)
            hdist = (self.vehicle.getx() - self.pedestrian.getx())
            hdist = abs(hdist)
            textsurf = FONT.render("{:.2f} [m]".format(hdist), True, TEXTCOLOR, WHITE)
            textrect = textsurf.get_rect()
            textrect.midbottom = (self.meter2pixel(self.vehicle.getx() + (self.pedestrian.getx() - self.vehicle.getx())/2),
                                self.meter2pixel(self.vehicle.gety()))
            self.sim_surface.blit(textsurf, textrect)

        def draw_absolute_distance(): # currently not used
            pygame.draw.line(self.sim_surface, BLACK, (self.meter2pixel(self.pedestrian.getx()), self.meter2pixel(self.pedestrian.gety())),
                            (self.meter2pixel(self.vehicle.getx()),self.meter2pixel(self.vehicle.gety())), 3)
            adist = math.sqrt((self.pedestrian.getx() - self.vehicle.getx())**2 +
                                (self.pedestrian.gety() - self.vehicle.gety())**2)
            textsurf = FONT.render("{:.2f} [m]".format(adist), True, TEXTCOLOR, WHITE)
            textrect = textsurf.get_rect()
            textrect.midtop = ((self.meter2pixel(self.pedestrian.getx()) + self.meter2pixel(self.vehicle.getx()))/2,
                            (self.meter2pixel(self.pedestrian.gety()) + self.meter2pixel(self.vehicle.gety()))/2)
            self.sim_surface.blit(textsurf, textrect)

        def draw_personalspaces():
            pygame.draw.circle(self.sim_surface, BLACK, (self.meter2pixel(self.pedestrian.getx()), self.meter2pixel(self.pedestrian.gety())), self.meter2pixel(self.get_parameter("pedestrian_personal_space_radius").value), 1)
            # pygame.draw.circle(self.sim_surface, BLACK, (self.meter2pixel(self.vehicle.getx()), self.meter2pixel(self.vehicle.gety())), self.meter2pixel(self.get_parameter("vehicle_collision_radius").value), 1)
            pygame.draw.circle(self.sim_surface, RED, (self.meter2pixel(self.vehicle.getx()), self.meter2pixel(self.vehicle.gety())), self.meter2pixel(1.5), 1)
            pygame.draw.circle(self.sim_surface, RED, (self.meter2pixel(self.vehicle.getx()-1.5), self.meter2pixel(self.vehicle.gety())), self.meter2pixel(1.5), 1)
            pygame.draw.circle(self.sim_surface, RED, (self.meter2pixel(self.vehicle.getx()+1.5), self.meter2pixel(self.vehicle.gety())), self.meter2pixel(1.5), 1)

        def draw_intention_and_displaymessage():
            self.pedestrian.draw_intention(self.sim_surface)
            self.vehicle.draw_displaymessage(self.sim_surface)

        def draw_vehicleacceleration():
            self.all_objects.draw(self.sim_surface)

        draw_stateinfo()
        draw_personalspaces()
        draw_intention_and_displaymessage()
        draw_vehicleacceleration()

    def create_keyboard_text(self, text, color, bgcolor, top, left):
        # Create the Surface and Rect objects for some text:
        textsurf = FONT.render(text, True, color, bgcolor)
        textrect = textsurf.get_rect()
        textrect.topleft = (top, left)
        return (textsurf, textrect)
    
    def draw_keyboard_ui(self):
        # Set background color:
        self.ui_surface.fill(WHITE)
        # Draw some informations on the window:
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "UP: increment speed", TEXTCOLOR, TEXTBACKGROUNDCOLOR, 10, 10
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "DOWN: decrement speed",
            TEXTCOLOR,
            TEXTBACKGROUNDCOLOR,
            10,
            TEXT_RECT.bottom,
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "1: 1.0 [m/s]", TEXTCOLOR, TEXTBACKGROUNDCOLOR, 10, TEXT_RECT.bottom
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "2: 1.5 [m/s]", TEXTCOLOR, TEXTBACKGROUNDCOLOR, 10, TEXT_RECT.bottom
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "3: 2.0 [m/s]", TEXTCOLOR, TEXTBACKGROUNDCOLOR, 10, TEXT_RECT.bottom
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "SPACE: 0 [m/s]", TEXTCOLOR, TEXTBACKGROUNDCOLOR, 10, TEXT_RECT.bottom
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "q: 0.0 intention value",
            TEXTCOLOR,
            TEXTBACKGROUNDCOLOR,
            10,
            TEXT_RECT.bottom,
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "w: 0.5 intention value",
            TEXTCOLOR,
            TEXTBACKGROUNDCOLOR,
            10,
            TEXT_RECT.bottom,
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)
        TEXT_SURF, TEXT_RECT = self.create_keyboard_text(
            "e: 1.0 intention value",
            TEXTCOLOR,
            TEXTBACKGROUNDCOLOR,
            10,
            TEXT_RECT.bottom,
        )
        self.ui_surface.blit(TEXT_SURF, TEXT_RECT)

        # Create the buttons:
        self.reset_button = Button(
            self.ui_surface, 500 - 200, 10, 80, 40, RED, "RESET", WHITE
        )

        self.pedmotion_1_button = Button(
            self.ui_surface, 500 - 200, 55, 80, 40, BRIGHTBLUE, "1", WHITE
        )
        self.pedmotion_2_button = Button(
            self.ui_surface, 500 - 200, 100, 80, 40, BRIGHTBLUE, "2", WHITE
        )
        self.pedmotion_3_button = Button(
            self.ui_surface, 500 - 200, 145, 80, 40, BRIGHTBLUE, "3", WHITE
        )
        self.pedmotion_4_button = Button(
            self.ui_surface, 500 - 200, 190, 80, 40, BRIGHTBLUE, "4", WHITE
        )
        self.pedmotion_5_button = Button(
            self.ui_surface, 500 - 200, 235, 80, 40, BRIGHTBLUE, "5", WHITE
        )
        self.pedmotion_6_button = Button(
            self.ui_surface, 500 - 200, 280, 80, 40, BRIGHTBLUE, "6", WHITE
        )

        self.start_log = Button(
            self.ui_surface, 500 - 100, 10, 140, 40, GREEN, "LOG", WHITE
        )

    def reset_button_callback(self):
        self.publish_button_event("reset")

    def pedmotion_button_callback(self, id):
        self.publish_button_event("pedmotion_" + id)

    def start_log_callback(self):
        self.publish_button_event("log")
        self.log_running = not self.log_running

    def on_event(self):    
        # Handling mouse events:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            elif event.type == pygame.KEYUP:
                if event.key == pygame.K_ESCAPE:
                    self.running = False
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                ui_pos = (event.pos[0], event.pos[1] - self.window_height)
                if self.reset_button.is_controller_button_clicked(ui_pos):
                    self.reset_button_callback()
                elif self.start_log.is_controller_button_clicked(ui_pos):
                    self.start_log_callback()
                else:
                    for i, button in enumerate(
                        [
                            self.pedmotion_1_button,
                            self.pedmotion_2_button,
                            self.pedmotion_3_button,
                            self.pedmotion_4_button,
                            self.pedmotion_5_button,
                            self.pedmotion_6_button,
                        ]
                    ):
                        if button.is_controller_button_clicked(ui_pos):
                            self.pedmotion_button_callback(str(i+1))

        # Load information about all keys:
        keys = pygame.key.get_pressed()

        # Pressed key events:
        if keys[pygame.K_UP] and not keys[pygame.K_DOWN]:
            self.publish_button_event("up")
        elif keys[pygame.K_DOWN] and not keys[pygame.K_UP]:
            self.publish_button_event("down")
        elif keys[pygame.K_ESCAPE]:
            self.publish_button_event("escape")
        elif keys[pygame.K_1]:
            self.publish_button_event("1")
        elif keys[pygame.K_2]:
            self.publish_button_event("2")
        elif keys[pygame.K_3]:
            self.publish_button_event("3")
        elif keys[pygame.K_SPACE]:
            self.publish_button_event("space")
        elif keys[pygame.K_q]:
            self.publish_button_event("q")
        elif keys[pygame.K_w]:
            self.publish_button_event("w")
        elif keys[pygame.K_e]:
            self.publish_button_event("e")

        return None
    

def main(args=None):
    rclpy.init(args=args)

    simulation_gui_node = SimulationGuiNode()

    rclpy.spin(simulation_gui_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    simulation_gui_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()