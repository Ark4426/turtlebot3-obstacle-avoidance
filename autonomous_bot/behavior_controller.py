import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Image
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
import cv2
import numpy as np
from enum import Enum

# --- FSM STATES ---
class FSMState(Enum):
    IDLE = 0
    MANUAL_CONTROL = 1
    AUTONOMOUS_SEEKING = 2
    OBSTACLE_AVOIDANCE = 3
    GOAL_FOUND = 4

# --- CONSTANTS ---
# Note: These may need tuning depending on the environment
LIDAR_SAFETY_THRESHOLD = 0.4  # meters
FORWARD_SPEED = 0.15          # m/s
TURN_SPEED = 0.5              # rad/s
MANUAL_TIMEOUT = 2.0          # seconds
GOAL_PROXIMITY_THRESHOLD = 0.4 # meters, how close to get to the goal
# Define the HSV color range for a bright blue object
# To find values for other colors, you can use an online HSV color picker
BLUE_LOWER = np.array([100, 150, 50])
BLUE_UPPER = np.array([140, 255, 255])


class BehaviorController(Node):
    def __init__(self):
        super().__init__('behavior_controller')

        # --- FSM and State Data ---
        self.state = FSMState.IDLE
        self.get_logger().info(f"Starting in state: {self.state.name}")
        self.last_manual_cmd_time = None
        self.manual_cmd = Twist()
        self.goal_status = "GOAL_NOT_VISIBLE" # GOAL_LEFT, GOAL_RIGHT, GOAL_CENTER, GOAL_NOT_VISIBLE
        self.min_lidar_dist = float('inf')

        # --- ROS2 Publishers and Subscribers ---
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        
        self.camera_subscriber = self.create_subscription(
            Image, '/camera/image_raw', self.camera_callback, 10)

        self.keyboard_subscriber = self.create_subscription(
            Twist, '/keyboard_vel', self.keyboard_callback, 10)
        
        # --- Timers and Utilities ---
        # Main FSM logic loop runs at 10 Hz
        self.fsm_timer = self.create_timer(0.1, self.fsm_update)
        self.bridge = CvBridge()

    def keyboard_callback(self, msg):
        """Receives and stores manual control commands."""
        self.manual_cmd = msg
        self.last_manual_cmd_time = self.get_clock().now()

    def scan_callback(self, msg):
        """Processes LIDAR data to find the minimum distance in a forward arc."""
        # Consider a 60-degree forward-facing arc (30 degrees to the left, 30 to the right)
        # The LIDAR has 360 points, so this corresponds to the first and last 30 points
        num_ranges = len(msg.ranges)
        forward_arc = msg.ranges[:30] + msg.ranges[-30:]
        
        # Filter out 'inf' values before finding the minimum
        valid_ranges = [r for r in forward_arc if r > 0.0]
        if valid_ranges:
            self.min_lidar_dist = min(valid_ranges)
        else:
            self.min_lidar_dist = float('inf')

    def camera_callback(self, msg):
        """Processes camera images to detect a colored goal object."""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return

        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv_image, BLUE_LOWER, BLUE_UPPER)
        
        # Find contours in the mask
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if contours:
            # Assume the largest contour is the goal object
            largest_contour = max(contours, key=cv2.contourArea)
            
            # Check if the contour is reasonably large to avoid noise
            if cv2.contourArea(largest_contour) > 500:
                # Calculate the center of the contour
                M = cv2.moments(largest_contour)
                if M["m00"] > 0:
                    cx = int(M["m10"] / M["m00"])
                    image_center_x = cv_image.shape[1] / 2
                    
                    # Determine if the goal is to the left, right, or center
                    if cx < image_center_x - 50:
                        self.goal_status = "GOAL_LEFT"
                    elif cx > image_center_x + 50:
                        self.goal_status = "GOAL_RIGHT"
                    else:
                        self.goal_status = "GOAL_CENTER"
                return

        self.goal_status = "GOAL_NOT_VISIBLE"

    def fsm_update(self):
        """The main Finite State Machine logic loop."""
        
        # --- State Transition Logic ---
        # This section determines the current state based on sensor inputs and timers.
        # It follows the priority: Obstacle > Manual > Autonomous logic.

        next_state = self.state # Assume state does not change

        # High-priority check: Obstacle detected
        if self.min_lidar_dist < LIDAR_SAFETY_THRESHOLD:
            next_state = FSMState.OBSTACLE_AVOIDANCE
        # Check for recent manual command to enter MANUAL_CONTROL
        elif self.last_manual_cmd_time and (self.get_clock().now() - self.last_manual_cmd_time).nanoseconds / 1e9 < MANUAL_TIMEOUT:
            next_state = FSMState.MANUAL_CONTROL
        else:
            # State-specific transitions
            if self.state == FSMState.MANUAL_CONTROL:
                # Timeout from manual control returns to IDLE
                next_state = FSMState.IDLE
            elif self.state == FSMState.IDLE:
                 # In IDLE, if we see a goal, start seeking
                if self.goal_status != "GOAL_NOT_VISIBLE":
                    next_state = FSMState.AUTONOMOUS_SEEKING
            elif self.state == FSMState.AUTONOMOUS_SEEKING:
                # If goal is centered and close enough, transition to GOAL_FOUND
                if self.goal_status == "GOAL_CENTER" and self.min_lidar_dist < GOAL_PROXIMITY_THRESHOLD:
                    next_state = FSMState.GOAL_FOUND
                # If we lose sight of the goal, go back to IDLE
                elif self.goal_status == "GOAL_NOT_VISIBLE":
                    next_state = FSMState.IDLE
            elif self.state == FSMState.OBSTACLE_AVOIDANCE:
                # If the obstacle is cleared, go back to seeking
                if self.min_lidar_dist >= LIDAR_SAFETY_THRESHOLD:
                    next_state = FSMState.AUTONOMOUS_SEEKING
            elif self.state == FSMState.GOAL_FOUND:
                # Stays in GOAL_FOUND until manually reset (e.g., by a new manual command)
                pass
        
        # Log state changes
        if next_state != self.state:
            self.get_logger().info(f"State transition: {self.state.name} -> {next_state.name}")
            self.state = next_state

        # --- State Action Logic ---
        # This section executes actions based on the current state.
        
        twist_msg = Twist()
        if self.state == FSMState.IDLE:
            # Do nothing, velocity is zero
            pass
        elif self.state == FSMState.MANUAL_CONTROL:
            # Forward the command from the keyboard
            twist_msg = self.manual_cmd
        elif self.state == FSMState.AUTONOMOUS_SEEKING:
            # Turn towards the goal or move forward if it's centered
            if self.goal_status == "GOAL_LEFT":
                twist_msg.angular.z = TURN_SPEED
            elif self.goal_status == "GOAL_RIGHT":
                twist_msg.angular.z = -TURN_SPEED
            elif self.goal_status == "GOAL_CENTER":
                twist_msg.linear.x = FORWARD_SPEED
        elif self.state == FSMState.OBSTACLE_AVOIDANCE:
            # Stop forward motion and turn away from the obstacle
            twist_msg.angular.z = TURN_SPEED 
        elif self.state == FSMState.GOAL_FOUND:
            # Stop the robot
            pass

        self.cmd_vel_publisher.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    behavior_controller = BehaviorController()
    rclpy.spin(behavior_controller)
    behavior_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
