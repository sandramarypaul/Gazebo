import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import numpy as np

class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider')
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,
            '/camera/depth/depth_camera/depth/image_raw',
            self.depth_callback,
            10)
        self.publisher = self.create_publisher(
            Twist,
            '/ackermann_steering_controller/reference_unstamped',
            10)
        self.get_logger().info('Obstacle Avoidance Node Started!')

    def depth_callback(self, msg):
        depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        h, w = depth_image.shape
        cx, cy = w // 2, h // 2
        front = depth_image[cy-20:cy+20, cx-20:cx+20]
        left  = depth_image[cy-20:cy+20, cx-80:cx-40]
        right = depth_image[cy-20:cy+20, cx+40:cx+80]

        def min_dist(region):
            valid = region[np.isfinite(region) & (region > 0)]
            return float(np.min(valid)) if len(valid) > 0 else 999.0

        front_dist = min_dist(front)
        left_dist  = min_dist(left)
        right_dist = min_dist(right)

        self.get_logger().info(f'Front: {front_dist:.2f}m | Left: {left_dist:.2f}m | Right: {right_dist:.2f}m')

        cmd = Twist()
        if front_dist < 1.0:
            if right_dist > left_dist:
                self.get_logger().warn('Obstacle ahead! Steering RIGHT')
                cmd.linear.x  =  0.3
                cmd.angular.z = -0.5
            else:
                self.get_logger().warn('Obstacle ahead! Steering LEFT')
                cmd.linear.x  =  0.3
                cmd.angular.z =  0.5
        else:
            self.get_logger().info('Path clear, moving forward')
            cmd.linear.x  = 0.5
            cmd.angular.z = 0.0

        self.publisher.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
