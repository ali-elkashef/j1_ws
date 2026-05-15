import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8MultiArray
import numpy as np

class MockAINode(Node):
    def __init__(self):
        super().__init__('mock_ai_node')
        
        self.publisher = self.create_publisher(Int8MultiArray, '/ai_segmented_lanes', 10)
        self.timer = self.create_timer(1.0, self.publish_fake_segmentation)
        
        self.map_size = 100
        self.get_logger().info('Mock AI Node Started: Publishing 0s and 1s...')

    def publish_fake_segmentation(self):
        grid = np.zeros((self.map_size, self.map_size), dtype=np.int8)

        right_lane_y = 30  # 30 cells (right side)
        left_lane_y = 70   # 70 cells (left side)
        
        for x in range(self.map_size):
            grid[right_lane_y][x] = 1
            grid[left_lane_y][x] = 1

        msg = Int8MultiArray()
        msg.data = grid.flatten().tolist()
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MockAINode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()