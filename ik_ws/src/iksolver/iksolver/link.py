import rclpy
from rclpy.node import Node
from ik_interfaces.msg import ServoPulses

import serial

class Link(Node):
    def __init__(self):
        super().__init__('link')
        self.subscription = self.create_subscription(ServoPulses, 'servo_us', self.send_msg, 10)
        self.last_packet = None
        
        self.declare_parameter('port', '/dev/cu.usbserial-110')
        self.declare_parameter('baud', 115200)

        self.PORT = self.get_parameter('port').value
        self.BAUD = self.get_parameter('baud').value

        self.connected = False

        try:
            self.esp32 = serial.Serial(self.PORT, self.BAUD, timeout=1)
            self.get_logger().info(f"Opened {self.PORT} - waiting for ESP32 to boot...")
            self.connected = True
            self.esp32.reset_input_buffer()

            while self.esp32.in_waiting:
                print("ESP32:", self.esp32.readline().decode(errors="replace").strip())
        except serial.SerialException as e:
            self.get_logger().info(f"Could not open {self.PORT} - opening in TEST mode.")
            pass

    def send_msg(self, msg):
        message = f"S3 {int(msg.wrist)} S4 {int(msg.elbow)} S5 {int(msg.shoulder)} S6 {int(msg.base)}\n"

        msg_content = message.strip()
        self.last_packet = msg_content

        if self.connected:
            self.esp32.write(message.encode())
            self.esp32.flush()
            self.get_logger().info(f"Transmitted to ESP-32 : {msg_content}")
        else:
            self.get_logger().info(f"Final TEST Packet : {msg_content}")

    def destroy_node(self):
        if hasattr(self, 'esp32') and self.esp32.is_open:
            self.esp32.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Link()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()