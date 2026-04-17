import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Image
from enum import Enum

from cv_bridge import CvBridge
import cv2

# --- FSM States ---
class State(Enum):
    IDLE = 0
    MANUAL_CONTROL = 1
    MOVING_FORWARD = 2
    TURN_LEFT = 3
    TURN_RIGHT = 4
    REVERSING = 5

# --- Constants ---
SAFE_DISTANCE = 0.8     # Normal clearance
CRITICAL_DISTANCE = 0.6 # Too close!
FORWARD_SPEED = 0.4
TURN_SPEED = 0.6
REVERSE_SPEED = -0.3
REVERSE_TIME = 1.0      # Seconds to reverse

class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.subscriber = self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.keyboard_subscriber = self.create_subscription(Twist, '/keyboard_vel', self.keyboard_callback, 10)
        self.bridge = CvBridge()
        self.camera_subscriber = self.create_subscription(Image, '/camera/image_raw', self.camera_callback, 10)

        self.timer = self.create_timer(0.1, self.fsm_update)  # 10 Hz

        self.state = State.IDLE
        self.min_distance = float('inf')
        self.left_dist = float('inf')
        self.right_dist = float('inf')
        self.reverse_start_time = None

        self.last_manual_cmd_time = None
        self.manual_cmd = Twist()  # Initialize to zero Twist
        self.respawn_requested = False
        self.get_logger().info("Starting in IDLE state with teleport client ready.")

    def keyboard_callback(self, msg):
        """Receives and stores manual control commands."""
        if msg.linear.x == 99.0:
            self.get_logger().info("Respawn command received from keyboard!")
            self.respawn_requested = True
        else:
            self.manual_cmd = msg
            self.last_manual_cmd_time = self.get_clock().now()


    def lidar_callback(self, msg):
        ranges = msg.ranges
        valid = lambda r: r > 0.0 and not r == float('inf')

        # Get sectors (make sure your LIDAR has 360 points)
        left_sector = [r for r in ranges[60:120] if valid(r)]
        right_sector = [r for r in ranges[-120:-60] if valid(r)]
        front_sector = [r for r in ranges[:30] + ranges[-30:] if valid(r)]

        self.left_dist = min(left_sector) if left_sector else float('inf')
        self.right_dist = min(right_sector) if right_sector else float('inf')
        self.min_distance = min(front_sector) if front_sector else float('inf')

    def camera_callback(self, msg):
        try:
            # Convert ROS image to OpenCV image
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

            # Show image
            cv2.imshow("Camera View", cv_image)
            cv2.waitKey(1)

            self.get_logger().info("Displaying camera frame.")
        except Exception as e:
            self.get_logger().error(f"Camera callback failed: {e}")

    def fsm_update(self):
        now = self.get_clock().now()
        previous_state = self.state

        manual_override = (
            self.last_manual_cmd_time is not None and 
            (now - self.last_manual_cmd_time).nanoseconds / 1e9 < 2.0  # 2 seconds timeout
        )

        if self.respawn_requested:
            self.state = State.RESPAWN
            self.respawn_requested = False  # Reset flag

        elif manual_override:
            self.state = State.MANUAL_CONTROL

        elif self.state == State.MANUAL_CONTROL:
            # Timeout: go back to autonomous mode
            if not manual_override:
                self.state = State.MOVING_FORWARD

        elif self.state == State.IDLE:
            self.state = State.MOVING_FORWARD

        elif self.state == State.MOVING_FORWARD:
            if self.min_distance < CRITICAL_DISTANCE:
                self.reverse_start_time = now
                self.state = State.REVERSING
            elif self.min_distance < SAFE_DISTANCE:
                if self.left_dist > self.right_dist:
                    self.state = State.TURN_LEFT
                else:
                    self.state = State.TURN_RIGHT

        elif self.state == State.REVERSING:
            if self.reverse_start_time and (now - self.reverse_start_time).nanoseconds / 1e9 > REVERSE_TIME:
                if self.left_dist > self.right_dist:
                    self.state = State.TURN_LEFT
                else:
                    self.state = State.TURN_RIGHT

        elif self.state in [State.TURN_LEFT, State.TURN_RIGHT]:
            if self.min_distance > SAFE_DISTANCE:
                self.state = State.MOVING_FORWARD


        if self.state != previous_state:
            self.get_logger().info(f"Transition: {previous_state.name} → {self.state.name}")

        # --- FSM Actions ---
        twist = Twist()

        if self.state == State.IDLE:
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        elif self.state == State.MANUAL_CONTROL:
            twist = self.manual_cmd  # Use last keyboard command

        elif self.state == State.MOVING_FORWARD:
            twist.linear.x = FORWARD_SPEED
            twist.angular.z = 0.0

        elif self.state == State.REVERSING:
            twist.linear.x = REVERSE_SPEED
            twist.angular.z = 0.0

        elif self.state == State.TURN_LEFT:
            twist.angular.z = TURN_SPEED

        elif self.state == State.TURN_RIGHT:
            twist.angular.z = -TURN_SPEED

        self.publisher.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
