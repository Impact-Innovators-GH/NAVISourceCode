import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import serial

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        # Open serial port
        self.ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)

        # Subscribe to movement commands
        self.create_subscription(String, 'cmd_serial', self.send_to_arduino, 10)

        # Timer to read Arduino data
        self.create_timer(0.1, self.read_from_arduino)

        self.get_logger().info("Serial Bridge Started")

    def send_to_arduino(self, msg):
        command = msg.data + '\n'
        self.ser.write(command.encode())
        self.get_logger().info(f"Sent: {msg.data}")

    def read_from_arduino(self):
        if self.ser.in_waiting > 0:
            data = self.ser.readline().decode().strip()
            self.get_logger().info(f"Received: {data}")

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
