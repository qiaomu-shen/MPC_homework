#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# If you use launch files, you have to build the package again!
# Command: colcon build --packages-select crossing_gui_ros2 --symlink-install

# To check for missing dependencies, run following command in the root of your workspace:
# rosdep install -i --from-path src --rosdistro humble -y

"""TODOS:

"""

# ============ IMPORTS: ============
# Import modules:
import os
os.environ['SDL_AUDIODRIVER'] = 'dsp'
import pygame

# Import the file "create_parameters.py" which contains the "DeclareSimulationParameters" class:
# (Build the package first, otherwise it won't work, I have no idea why.)
from crossing_gui_ros2.simulation_node_functions import create_parameters

# Import ROS2:
import rclpy
from rclpy.node import Node

# Import ROS2 message definitions:
from crossing_gui_ros2_interfaces.msg import SimulationOutput
from crossing_gui_ros2_interfaces.msg import Log
from std_msgs.msg import String, Bool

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

MIN_SIMULATION_HEIGHT = 180

# Speed of the simulation:
FPS = 100

# Asset folder setup:
SCRIPTFOLDER = os.path.dirname(os.path.realpath(__file__))
IMGSFOLDER = os.path.join(SCRIPTFOLDER, 'imgs')
FONTSFOLDER = os.path.join(SCRIPTFOLDER, 'fonts')

# Text constants:
FONTNAME = 'AzeretMono-Medium.ttf'
TEXTCOLOR = BLACK
BASICFONTSIZE = 20
pygame.font.init()
FONT = pygame.font.Font(os.path.join(FONTSFOLDER, FONTNAME), BASICFONTSIZE)
BUTTON_FONT = pygame.font.Font(None, 36)
TEXTBACKGROUNDCOLOR = None # (Background is set to transparent)
KEYBOARD_INSTRUCTION_COLUMNS = (
    ("UP: increment speed", "DOWN: decrement speed"),
    (
        "q: 0.0 intention value",
        "w: 0.5 intention value",
        "e: 1.0 intention value",
    ),
    ("a: 1.0 [m/s]", "s: 1.5 [m/s]", "d: 2.0 [m/s]", "SPACE: 0 [m/s]"),
)
KEYBOARD_MARGIN = 12
KEYBOARD_COLUMN_GAP = 50
KEYBOARD_TEXT_TOP = 8
KEYBOARD_TEXT_BUTTON_GAP = 8
KEYBOARD_BUTTON_HEIGHT = 40
KEYBOARD_BUTTON_GAP = 8
KEYBOARD_BOTTOM_PADDING = 8
KEYBOARD_COLUMN_WIDTHS = tuple(
    max(FONT.size(text)[0] for text in column)
    for column in KEYBOARD_INSTRUCTION_COLUMNS
)
KEYBOARD_WINDOW_HEIGHT = (
    KEYBOARD_TEXT_TOP
    + max(len(column) for column in KEYBOARD_INSTRUCTION_COLUMNS)
    * FONT.get_linesize()
    + KEYBOARD_TEXT_BUTTON_GAP
    + KEYBOARD_BUTTON_HEIGHT
    + KEYBOARD_BOTTOM_PADDING
)
MIN_WINDOW_WIDTH = max(
    2 * KEYBOARD_MARGIN
    + sum(KEYBOARD_COLUMN_WIDTHS)
    + KEYBOARD_COLUMN_GAP * (len(KEYBOARD_INSTRUCTION_COLUMNS) - 1),
    2 * KEYBOARD_MARGIN
    + 80
    + 6 * 44
    + 140
    + KEYBOARD_BUTTON_GAP * 7,
)
KEYS_TO_PUBLISH = {
    pygame.K_UP,
    pygame.K_DOWN,
    pygame.K_ESCAPE,
    pygame.K_a,
    pygame.K_s,
    pygame.K_d,
    pygame.K_SPACE,
    pygame.K_q,
    pygame.K_w,
    pygame.K_e,
}


def _world_to_screen(x, y, pixel_per_meter, origin_x, origin_y):
    return (
        origin_x + int(x * pixel_per_meter),
        origin_y - int(y * pixel_per_meter),
    )


# ============ SPRITE OBJECTS: ============
class Object(pygame.sprite.Sprite):
    """Class for moving objects on the screen.
    Currently there are 2 objects, the vehicle and the pedestrian.
    """

    def __init__(
        self,
        image_name,
        image_width=100,
        pixel_per_meter_input=20,
        origin_x=0,
        origin_y=0,
    ):
        """Load the image, scale it and position it according to the coordinates.

        Args:
            image_name (_type_): Filename of an image for the object.
            image_width (int, optional): The width of the image in pixel. Defaults to 100.
        """
        self.pixel_per_meter = pixel_per_meter_input
        self.origin_x = origin_x
        self.origin_y = origin_y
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
        self.rect.center = _world_to_screen(
            self.x, self.y, self.pixel_per_meter, self.origin_x, self.origin_y
        )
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
        self.x = x
        self.rect.center = _world_to_screen(
            self.x, self.y, self.pixel_per_meter, self.origin_x, self.origin_y
        )

    def sety(self, y):
        self.y = y
        self.rect.center = _world_to_screen(
            self.x, self.y, self.pixel_per_meter, self.origin_x, self.origin_y
        )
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
        self.text_surface = BUTTON_FONT.render(self.text, True, self.text_color)

        self.draw()

    def draw(self):
        pygame.draw.rect(self.screen, self.color, self.rect)
        text_rect = self.text_surface.get_rect(center=self.rect.center)
        self.screen.blit(self.text_surface, text_rect)

    def set_text(self, text):
        if text != self.text:
            self.text = text
            self.text_surface = BUTTON_FONT.render(self.text, True, self.text_color)
            self.draw()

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
        self.getlogger_enable_gui = self.get_parameter('getlogger_enable_gui').get_parameter_value().bool_value

        # Initialize fps:
        timer_period = 1 / FPS
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # Initialize window:
        self.pixel_per_meter = self.get_parameter('pixel_per_meter').get_parameter_value().integer_value
        self.logical_window_width = max(
            1, self.meter2pixel(self.get_parameter('window_width').get_parameter_value().double_value)
        )
        self.logical_window_height = max(
            1, self.meter2pixel(self.get_parameter('window_height').get_parameter_value().double_value)
        )
        self.origin_x = int(
            self.get_parameter('pedestrian_crossing_x').get_parameter_value().double_value
            * self.logical_window_width
        )
        self.origin_y = int(
            self.get_parameter('road_y').get_parameter_value().double_value
            * self.logical_window_height
        )
        initial_size = (
            max(self.logical_window_width, MIN_WINDOW_WIDTH),
            max(
                self.logical_window_height + KEYBOARD_WINDOW_HEIGHT,
                MIN_SIMULATION_HEIGHT + KEYBOARD_WINDOW_HEIGHT,
            ),
        )

        # Initialize pygame:
        pygame.init()
        self.display_surface = pygame.display.set_mode(
            initial_size, pygame.RESIZABLE
        )
        pygame.display.set_caption('Pedestrian Crossing Simulation')
        pygame.display.set_icon(pygame.image.load(os.path.join(IMGSFOLDER, "gui_icon.png")))

        self.sim_surface = pygame.Surface(
            (self.logical_window_width, self.logical_window_height)
        ).convert()
        self.sim_background = pygame.Surface(
            self.sim_surface.get_size()
        ).convert()
        self.ui_surface = pygame.Surface(
            (self.display_surface.get_width(), KEYBOARD_WINDOW_HEIGHT)
        ).convert()
        self.viewport_rect = self.calculate_simulation_viewport()

        # Subscribers:
        self.is_joy_control = False
        self.subscriber_simulation_output = self.create_subscription(SimulationOutput, 'simulation/output', self.callback_simulation_output, 10)
        self.subscriber_log_state = self.create_subscription(Bool, 'logstate', self.callback_logstate, 10)

        # Publishers:
        self.publisher_log = self.create_publisher(Log, 'simulation/output/log', 10)
        self.publisher_keyboard = self.create_publisher(String, 'keyboard/button_pressed', 10)

        # Service clients:
        self.service_server_getguiparam = self.create_service(srv_type=GetGuiParam, srv_name="/gui/get_gui_param", callback=self.service_callback_getguiparam)

        # Sprite group: (otherwise sprites will be deleted)
        self.all_objects = pygame.sprite.Group()

        # Pedestrian setup:
        self.pedestrian = Object(
            "walkingperson.png",
            self.meter2pixel(
                self.get_parameter("pedestrian_size").get_parameter_value().double_value
            ),
            self.pixel_per_meter,
            self.origin_x,
            self.origin_y,
        )
        self.pedestrian.setx(self.get_parameter('pedestrian_initial_x').get_parameter_value().double_value) # [m]
        self.pedestrian.sety(self.get_parameter('pedestrian_initial_y').get_parameter_value().double_value) # [m]
        self.pedestrian.setdisplaymessage('stopping')
        self.pedestrian.setxspeed(0.0) # [m/s]
        self.pedestrian.setyspeed(0.0) # [m/s]
        self.all_objects.add(self.pedestrian)
        self.pedestrian.setonborder(False)

        # Vehicle setup:
        self.vehicle = Object(
            "vehicle.png",
            self.meter2pixel(
                self.get_parameter("vehicle_length").get_parameter_value().double_value
            ),
            self.pixel_per_meter,
            self.origin_x,
            self.origin_y,
        )
        self.vehicle.setx(self.get_parameter('vehicle_initial_x').get_parameter_value().double_value) # [m]
        self.vehicle.sety(self.get_parameter('vehicle_initial_y').get_parameter_value().double_value) # [m]
        self.vehicle.setdisplaymessage('driving')
        self.vehicle.setxspeed(self.get_parameter("vehicle_initial_x_speed").get_parameter_value().double_value) # [m/s]
        self.vehicle.setyspeed(self.get_parameter("vehicle_initial_y_speed").get_parameter_value().double_value) # [m/s]
        self.all_objects.add(self.vehicle)

        # Road rectangle setup:
        self.road_color = DARKGREY
        self.road_lane_width = 3.0
        # Create Rect object and set virtual attributes:
        self.road_rect = pygame.Rect(1,1,1,1) # dummy values
        self.road_rect.height = self.meter2pixel(self.road_lane_width)
        self.road_rect.width = self.logical_window_width
        self.road_rect.centery = self.origin_y
        self.road_rect.left = 0

        self.draw_simulation_background(self.sim_background)
        self.draw_keyboard_ui()

    def meter2pixel(self, meter:float) -> int:
        return int(meter*self.pixel_per_meter)

    def world_to_screen(self, x: float, y: float) -> tuple[int, int]:
        return _world_to_screen(
            x, y, self.pixel_per_meter, self.origin_x, self.origin_y
        )

    def calculate_simulation_viewport(self):
        display_width, display_height = self.display_surface.get_size()
        available_height = display_height - KEYBOARD_WINDOW_HEIGHT
        scale = min(
            display_width / self.logical_window_width,
            available_height / self.logical_window_height,
        )
        viewport_width = round(self.logical_window_width * scale)
        viewport_height = round(self.logical_window_height * scale)
        return pygame.Rect(
            (display_width - viewport_width) // 2,
            (available_height - viewport_height) // 2,
            viewport_width,
            viewport_height,
        )

    def resize_window(self, width, height):
        size = (
            max(int(width), MIN_WINDOW_WIDTH),
            max(int(height), MIN_SIMULATION_HEIGHT + KEYBOARD_WINDOW_HEIGHT),
        )
        if self.display_surface.get_size() != size:
            self.display_surface = pygame.display.set_mode(
                size, pygame.RESIZABLE
            )

        if self.ui_surface.get_width() != size[0]:
            self.ui_surface = pygame.Surface(
                (size[0], KEYBOARD_WINDOW_HEIGHT)
            ).convert()

        self.viewport_rect = self.calculate_simulation_viewport()
        self.draw_keyboard_ui()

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

    def callback_logstate(self, msg):
        self.log_running = msg.data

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

            self.on_event()

            self.sim_surface.blit(self.sim_background, (0, 0))
            self.draw_simulation_update()

            log_button_text = "STOP LOG" if self.log_running else "START LOG"
            self.start_log.set_text(log_button_text)

            self.display_surface.fill(BACKGROUNDCOLOR)
            scaled_simulation = pygame.transform.smoothscale(
                self.sim_surface, self.viewport_rect.size
            )
            self.display_surface.blit(scaled_simulation, self.viewport_rect)
            ui_top = self.display_surface.get_height() - KEYBOARD_WINDOW_HEIGHT
            self.display_surface.blit(self.ui_surface, (0, ui_top))
            pygame.display.flip()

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
            # Calculate the coordinates of the pedestrian crossing location
            # Draw vertical grid lines
            # Draw line at pedestrian_crossing_x position
            pygame.draw.line(
                surface,
                grid_color,
                (self.origin_x, 0),
                (self.origin_x, self.logical_window_height),
            )

            # Draw lines every 10 meters to the left of pedestrian_crossing_x
            for i in range(1, int(self.origin_x / grid_size) + 1):
                x = self.origin_x - i * grid_size
                pygame.draw.line(surface, grid_color, (x, 0), (x, self.logical_window_height))

            # Draw lines every 10 meters to the right of pedestrian_crossing_x
            for i in range(1, int((self.logical_window_width - self.origin_x) / grid_size) + 1):
                x = self.origin_x + i * grid_size
                pygame.draw.line(surface, grid_color, (x, 0), (x, self.logical_window_height))

            # Draw horizontal grid lines
            # Draw line at road_y position
            pygame.draw.line(
                surface,
                grid_color,
                (0, self.origin_y),
                (self.logical_window_width, self.origin_y),
            )

            # Draw lines every 10 meters above road_y
            for i in range(1, int(self.origin_y / grid_size) + 1):
                y = self.origin_y - i * grid_size
                pygame.draw.line(surface, grid_color, (0, y), (self.logical_window_width, y))

            # Draw lines every 10 meters below road_y
            for i in range(1, int((self.logical_window_height - self.origin_y) / grid_size) + 1):
                y = self.origin_y + i * grid_size
                pygame.draw.line(surface, grid_color, (0, y), (self.logical_window_width, y))

        def draw_circle():
            crossing_radius = 5
            pygame.draw.circle(
                surface,
                (255, 0, 0),
                (self.origin_x, self.origin_y),
                crossing_radius,
            )
            
        # The order is important!
        draw_background()
        draw_road()
        draw_pavement()
        draw_grid()
        draw_circle()

    def draw_simulation_update(self):
        self.draw_stateinfo()
        self.draw_personalspaces()
        self.draw_intention_and_displaymessage()
        self.draw_vehicleacceleration()

    def draw_stateinfo(self):
        # Draw vehicle information on the bottom of the screen:
        switcher = {
            0: "Vehicle information:",
            1: f"{'a_x':<4} = " + str(round(self.vehicle.getxacceleration(), 2)) + " [m/s^2]",
            2: f"{'v_x':<4} = " + str(round(self.vehicle.getxspeed(), 2)) + " [m/s]",
            3: f"{'x':<4} = " + str(round(self.vehicle.getx(), 2)) + " [m]",
            4: f"{'y':<4} = " + str(round(self.vehicle.gety(), 2)) + " [m]",
            5: 'displaymessage = "' + self.vehicle.getdisplaymessage() + '"',
        }
        row_count = len(switcher)
        for i in range(row_count):
            textsurf = FONT.render(switcher.get(i, "---"), True, TEXTCOLOR, None)
            textposition = textsurf.get_rect()
            textheight = textposition.height
            textposition.topleft = (
                10,
                self.logical_window_height - 10 - row_count * textheight + i * textheight,
            )
            self.sim_surface.blit(textsurf, textposition)

    def draw_personalspaces(self):
        pygame.draw.circle(
            self.sim_surface,
            BLACK,
            self.world_to_screen(self.pedestrian.getx(), self.pedestrian.gety()),
            self.meter2pixel(self.get_parameter("pedestrian_personal_space_radius").get_parameter_value().double_value),
            1,
        )
        pygame.draw.circle(
            self.sim_surface,
            RED,
            self.world_to_screen(self.vehicle.getx(), self.vehicle.gety()),
            self.meter2pixel(1.5),
            1,
        )
        pygame.draw.circle(
            self.sim_surface,
            RED,
            self.world_to_screen(self.vehicle.getx() - 1.5, self.vehicle.gety()),
            self.meter2pixel(1.5),
            1,
        )
        pygame.draw.circle(
            self.sim_surface,
            RED,
            self.world_to_screen(self.vehicle.getx() + 1.5, self.vehicle.gety()),
            self.meter2pixel(1.5),
            1,
        )

    def draw_intention_and_displaymessage(self):
        self.pedestrian.draw_intention(self.sim_surface)
        self.vehicle.draw_displaymessage(self.sim_surface)

    def draw_vehicleacceleration(self):
        self.all_objects.draw(self.sim_surface)

    def create_keyboard_text(self, text, color, bgcolor, x, y):
        # Create the Surface and Rect objects for some text:
        textsurf = FONT.render(text, True, color, bgcolor)
        textrect = textsurf.get_rect()
        textrect.topleft = (x, y)
        return (textsurf, textrect)
    
    def draw_keyboard_ui(self):
        self.ui_surface.fill(WHITE)
        column_x = KEYBOARD_MARGIN
        for column_index, instructions in enumerate(
            KEYBOARD_INSTRUCTION_COLUMNS
        ):
            for row, instruction in enumerate(instructions):
                text_surface, text_rect = self.create_keyboard_text(
                    instruction,
                    TEXTCOLOR,
                    TEXTBACKGROUNDCOLOR,
                    column_x,
                    KEYBOARD_TEXT_TOP + row * FONT.get_linesize(),
                )
                self.ui_surface.blit(text_surface, text_rect)
            column_x += (
                KEYBOARD_COLUMN_WIDTHS[column_index] + KEYBOARD_COLUMN_GAP
            )

        text_rows = max(
            len(column) for column in KEYBOARD_INSTRUCTION_COLUMNS
        )
        button_y = (
            KEYBOARD_TEXT_TOP
            + text_rows * FONT.get_linesize()
            + KEYBOARD_TEXT_BUTTON_GAP
        )
        scenario_button_width = 44
        button_x = KEYBOARD_MARGIN
        self.reset_button = Button(
            self.ui_surface,
            button_x,
            button_y,
            80,
            KEYBOARD_BUTTON_HEIGHT,
            RED,
            "RESET",
            WHITE,
        )
        button_x += 80 + KEYBOARD_BUTTON_GAP
        self.pedmotion_buttons = []
        for scenario_id in range(1, 7):
            self.pedmotion_buttons.append(
                Button(
                    self.ui_surface,
                    button_x,
                    button_y,
                    scenario_button_width,
                    KEYBOARD_BUTTON_HEIGHT,
                    BRIGHTBLUE,
                    str(scenario_id),
                    WHITE,
                )
            )
            button_x += scenario_button_width + KEYBOARD_BUTTON_GAP
        self.start_log = Button(
            self.ui_surface,
            button_x,
            button_y,
            140,
            KEYBOARD_BUTTON_HEIGHT,
            GREEN,
            "STOP LOG" if self.log_running else "START LOG",
            WHITE,
        )

    def on_event(self):    
        # Handling mouse events:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
                self.publish_button_event(pygame.key.name(pygame.K_ESCAPE))
            elif event.type == pygame.VIDEORESIZE:
                self.resize_window(event.w, event.h)
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    self.running = False
                if event.key in KEYS_TO_PUBLISH:
                    self.publish_button_event(pygame.key.name(event.key))
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                ui_top = self.display_surface.get_height() - KEYBOARD_WINDOW_HEIGHT
                if event.pos[1] >= ui_top:
                    ui_pos = (event.pos[0], event.pos[1] - ui_top)
                    if self.reset_button.is_controller_button_clicked(ui_pos):
                        self.publish_button_event("reset")
                    elif self.start_log.is_controller_button_clicked(ui_pos):
                        self.publish_button_event("log")
                    else:
                        for i, button in enumerate(self.pedmotion_buttons):
                            if button.is_controller_button_clicked(ui_pos):
                                self.publish_button_event(str(i + 1))

        return None
    

def main(args=None):
    rclpy.init(args=args)
    simulation_gui_node = None
    try:
        simulation_gui_node = SimulationGuiNode()
        while rclpy.ok() and simulation_gui_node.running:
            rclpy.spin_once(simulation_gui_node, timeout_sec=0.1)
        if not simulation_gui_node.running:
            simulation_gui_node.get_logger().info("Shutdown")
    except KeyboardInterrupt:
        pass
    finally:
        try:
            pygame.quit()
        finally:
            try:
                if simulation_gui_node is not None:
                    simulation_gui_node.destroy_node()
            finally:
                if rclpy.ok():
                    rclpy.shutdown()

if __name__ == '__main__':
    main()