import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import numpy as np
import math
from tf2_ros import Buffer, TransformListener


class CameraCostmapNode(Node):

    def __init__(self):
        super().__init__('camera_costmap_node')

        self.map_size = 100 
        self.resolution = 0.05
        self.center = self.map_size // 2
        self.inflation_radius = 0.3

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.camera_sub = self.create_subscription(
            PointCloud2, '/rosbot/camera_depth/point_cloud', self.pointcloud_callback, 10)
        self.camera_pub = self.create_publisher(OccupancyGrid, '/camera_map', 10)

        self.get_logger().info('CameraCostmapNode started...')

    def get_sensor_transform(self, sensor_frame):
        try:
            transform = self.tf_buffer.lookup_transform(
                'base_link',
                sensor_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
            tx = transform.transform.translation.x
            ty = transform.transform.translation.y
            q = transform.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            )
            return tx, ty, yaw
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed (sensor->base_link): {e}', throttle_duration_sec=2.0)
            return None, None, None

    def pointcloud_callback(self, msg: PointCloud2):
        # Initialize ALL cells as unknown (-1)
        camera_map = np.full((self.map_size, self.map_size), -1, dtype=np.int8)

        sensor_frame = msg.header.frame_id
        tx, ty, tyaw = self.get_sensor_transform(sensor_frame)
        if tx is None:
            return

        # Mark FOV cone as free space
        self.mark_camera_fov_free(camera_map, tx, ty, tyaw)

        for point in pc2.read_points(msg, field_names=('x', 'y', 'z')):
            x, y, z = point

            if math.isnan(x) or math.isnan(y) or math.isnan(z):
                continue
            if math.isinf(x) or math.isinf(y) or math.isinf(z):
                continue
            
            if z < -0.1 or z > 0.3:
                continue

            base_x = tx + x * math.cos(tyaw) - y * math.sin(tyaw)
            base_y = ty + x * math.sin(tyaw) + y * math.cos(tyaw)

            gx = int(self.center + base_x / self.resolution)
            gy = int(self.center + base_y / self.resolution)

            if 0 <= gx < self.map_size and 0 <= gy < self.map_size:
                camera_map[gy][gx] = 100

        self.inflate(camera_map)
        self.publish_grid(camera_map, sensor_frame)

    def mark_camera_fov_free(self, grid, tx, ty, tyaw, fov_deg=60.0, max_range=3.0):
        fov_rad = math.radians(fov_deg / 2.0)
        max_cells = int(max_range / self.resolution)
        sensor_gx = int(self.center + tx / self.resolution)
        sensor_gy = int(self.center + ty / self.resolution)

        for r in range(1, max_cells + 1):
            for angle_offset in np.linspace(-fov_rad, fov_rad, num=max_cells * 2):
                angle = tyaw + angle_offset
                gx = int(sensor_gx + r * math.cos(angle))
                gy = int(sensor_gy + r * math.sin(angle))
                if 0 <= gx < self.map_size and 0 <= gy < self.map_size:
                    if grid[gy][gx] != 100:
                        grid[gy][gx] = 0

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

    def publish_grid(self, grid, sensor_frame):
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            robot_x = t.transform.translation.x
            robot_y = t.transform.translation.y
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed (odom->base_link): {e}', throttle_duration_sec=2.0)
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
        self.camera_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CameraCostmapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()