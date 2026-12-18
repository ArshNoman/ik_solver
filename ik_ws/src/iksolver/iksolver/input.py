import rclpy
from rclpy.node import Node
from ik_interfaces.msg import ServoPulses
from ik_interfaces.srv import IkFloats

import math

SERVICE_TIMEOUT_SEC = 2.0

class Input(Node):
    def __init__(self):
        super().__init__('input')
        self.publisher = self.create_publisher(ServoPulses, 'servo_us', 10)
        self.client = self.create_client(IkFloats, 'ik_floats')
 
    def send_coords(self, x, y, z, phi):
        if not self.client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_SEC):
            self.get_logger().error('ik_floats service is not available')
            return None

        floats = IkFloats.Request()
        floats.x = float(x)
        floats.y = float(y)
        floats.z = float(z)
        floats.phi = float(phi)

        future = self.client.call_async(floats)
        rclpy.spin_until_future_complete(self, future, timeout_sec=SERVICE_TIMEOUT_SEC)
        if not future.done():
            self.get_logger().error('ik_floats call timed out')
            return None
        return future.result()

    def publish_us(self, servo_us):
        self.publisher.publish(servo_us)

    def take_input(self):
        while rclpy.ok():
            try:
                self.get_logger().info("φ is set to AUTO by default. Please specify a fourth parameter to change it.")
                raw = input("Enter X Y Z φ parameters: ")
            except (EOFError, KeyboardInterrupt):
                self.get_logger().error("EOF or KeyboardInterrupt")
                break
            parts = raw.split()
            if len(parts) > 4 or len(parts) < 3:
                self.get_logger().info("Please enter at least 3 coordinates, φ is optional.")
                continue
            try:
                if len(parts) == 4:
                    x, y, z, phi = map(int, parts)
                    phi = math.radians(phi)
                elif len(parts) == 3:
                    x, y, z = map(int, parts)
                    if z < 100:
                        phi = math.radians(-45)
                    else:
                        phi = math.radians(0)    
            except ValueError:
                self.get_logger().info("Coordinates and φ must be integers")
                continue
            
            response = self.send_coords(x, y, z, phi)
            if response is None:
                continue
            servo_us = response.servo_us
            success = response.success
            msg = response.msg

            if success:
                self.publish_us(servo_us)
            else:
                self.get_logger().error(msg)
     

def main(args=None):
    rclpy.init(args=args)
    node = Input()
    node.take_input()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()