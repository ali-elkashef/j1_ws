import rclpy
from rclpy.node import Node
from std_msgs.msg import Int8MultiArray
from nav_msgs.msg import OccupancyGrid
import numpy as np
import math
from tf2_ros import Buffer, TransformListener

class BevCostmapNode(Node):
    def __init__(self):
        super().__init__('bev_costmap_node')

        self.map_size = 100
        self.resolution = 0.05
        self.center = self.map_size // 2
        self.inflation_radius = 0.3
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.subscription = self.create_subscription(
            Int8MultiArray, '/ai_segmented_lanes', self.ai_callback, 10)
        
        self.publisher = self.create_publisher(OccupancyGrid, '/bev_map', 10)

        self.get_logger().info('BEV Costmap Node Started: Waiting for AI array...')

    def ai_callback(self, msg):
        raw_array = np.array(msg.data, dtype=np.int8).reshape((self.map_size, self.map_size))
        
        costmap_grid = np.where(raw_array == 1, 100, 0).astype(np.int8)

        self.inflate(costmap_grid)

        self.publish_grid(costmap_grid)

    def inflate(self, grid):
        inflation_cells = int(self.inflation_radius / self.resolution)
        inflated = grid.copy()

        for row in range(self.map_size):
            for col in range(self.map_size):
                if grid[row][col] == 100:
                    for drow in range(-inflation_cells, inflation_cells + 1):
                        for dcol in range(-inflation_cells, inflation_cells + 1):
                            nrow = row + drow
                            ncol = col + dcol
                            if 0 <= nrow < self.map_size and 0 <= ncol < self.map_size:
                                distance = math.sqrt(drow**2 + dcol**2)
                                if distance <= inflation_cells:
                                    cost = int(100 * (1 - distance / inflation_cells))
                                    if cost > inflated[nrow][ncol]:
                                        inflated[nrow][ncol] = cost
        grid[:] = inflated

    def publish_grid(self, grid):
        try:
            # Anchor the map to the robot's real position in the world
            t = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            robot_x = t.transform.translation.x
            robot_y = t.transform.translation.y
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=2.0)
            return

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.info.resolution = self.resolution
        msg.info.width = self.map_size
        msg.info.height = self.map_size
        msg.info.origin.position.x = robot_x - (self.center * self.resolution)
        msg.info.origin.position.y = robot_y - (self.center * self.resolution)
        msg.info.origin.position.z = 0.0
        msg.data = grid.flatten().tolist()
        
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = BevCostmapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()