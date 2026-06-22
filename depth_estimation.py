import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np

class DepthEstimator(Node):
    def __init__(self):
        super().__init__('depth_estimator')
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image,
            '/camera/depth/depth_camera/depth/image_raw',
            self.depth_callback,
            10)
        self.get_logger().info('Depth Estimator Node Started!')

    def depth_callback(self, msg):
        # Convert ROS image to numpy array
        depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

        # Get center region of image (what's directly ahead)
        h, w = depth_image.shape
        cx, cy = w // 2, h // 2
        region = depth_image[cy-20:cy+20, cx-20:cx+20]

        # Filter out invalid (NaN/inf/zero) values
        valid = region[np.isfinite(region) & (region > 0)]

        if len(valid) > 0:
            min_dist = float(np.min(valid))
            self.get_logger().info(f'Closest obstacle ahead: {min_dist:.2f} meters')
            if min_dist < 1.0:
                self.get_logger().warn(f'WARNING: Obstacle very close! {min_dist:.2f}m')
        else:
            self.get_logger().info('No obstacle detected ahead')

def main(args=None):
    rclpy.init(args=args)
    node = DepthEstimator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
