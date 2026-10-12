import rclpy
from sensor_msgs.msg import PointCloud
from rclpy.node import Node 


class PointCloudSubscriber(Node):
    def __init__(self):
        super().__init__('point_cloud_subscriber')
        self.subscription = self.create_subscription(
            PointCloud,
            '/pointcloud',
            self.point_cloud_callback,
            10
        )
        self.subscription  # prevent unused variable warning

    def point_cloud_callback(self, msg):
        # if msg is None:
        #     return
        self.points = []
        self.get_logger().info('Received PointCloud message with %d points' % len(msg.points))
        data = msg.points
        # Process the point cloud data as needed
        len_data = len(data)
        for i in range(len_data):
            x = data[i].x
            y = data[i].y
            z = data[i].z
            self.points.append((x, y, z))

            print(f"Point {i}: ({x}, {y}, {z})")
        print(f"Total points received: {len(self.points)}")
        
if __name__ == '__main__':
    rclpy.init()
    point_cloud_subscriber = PointCloudSubscriber()
    rclpy.spin(point_cloud_subscriber)
    point_cloud_subscriber.destroy_node()
    rclpy.shutdown()
