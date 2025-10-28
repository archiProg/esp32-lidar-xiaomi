import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial
import math

class SerialLaserNode(Node):
    def __init__(self):
        super().__init__('esp32_laser_node')
        self.publisher_ = self.create_publisher(LaserScan, '/scan', 10)
        self.ser = serial.Serial('/dev/ttyUSB0', 921600, timeout=1)

        # Timer to check serial continuously
        self.timer = self.create_timer(0.01, self.read_serial)

        # Buffer for one full scan
        self.scan_ranges = []
        self.angle_step_deg = 1
        self.expected_points = int(360 / self.angle_step_deg)

    def read_serial(self):
        while self.ser.in_waiting:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()
            self.get_logger().debug(f'Raw line: {line}')
            # Skip non-numeric lines like "Scan completed"
            if not line or not line[0].isdigit():
                continue
            parts = line.split()
            if len(parts) >= 2:
                try:
                    distance_m = float(parts[1]) / 1000.0  # mm → meters
                    if distance_m == 0.0:
                        distance_m = float('nan')  # ignore invalid points in RViz
                    self.scan_ranges.append(distance_m)
                except:
                    continue

            # Publish when we reach all points for 360°
            if len(self.scan_ranges) >= self.expected_points:
                self.publish_scan()
                self.scan_ranges = []

    def publish_scan(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser_frame'
        msg.angle_min = 0.0
        msg.angle_max = 2 * math.pi
        msg.angle_increment = math.radians(self.angle_step_deg)
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / 5.0  # 5 Hz
        msg.range_min = 0.05
        msg.range_max = 10.0
        msg.ranges = self.scan_ranges
        msg.intensities = []

        self.publisher_.publish(msg)
        self.get_logger().info(f'Published 360° scan with {len(self.scan_ranges)} points.')

def main(args=None):
    rclpy.init(args=args)
    node = SerialLaserNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
