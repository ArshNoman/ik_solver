import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from iksolver.ik import solveIK, ikConfigure
from ik_interfaces.srv import IkFloats

# Hobby-servo pulse window. A command is valid only before it would be clipped.
PULSE_MIN = 500
PULSE_MAX = 2500

# URDF zero has the arm upright. solveIK measures theta1 from the horizontal,
# with positive rotation toward +z about -Y. elbow and wrist_flex use that same axis.
ARM_JOINTS = (
    'shoulder_pan',
    'shoulder_lift',
    'elbow',
    'wrist_flex',
    'wrist_roll',
    'grip_left',
    'grip_right',
    'tendon_left',
    'tendon_right',
    'finger_left',
    'finger_right',
)

class Solver(Node):
    def __init__(self):
        super().__init__('solver')
        self.service = self.create_service(IkFloats, 'ik_floats', self.solver_callback)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.joint_positions = [0.0] * len(ARM_JOINTS)
        self.joint_timer = self.create_timer(0.1, self.publish_joint_state)

        self.declare_parameter('US_PER_DEGREE', 11.1)

        self.declare_parameter('SERVO1_RESET_DUTY', 770)
        self.declare_parameter('SERVO1_CLOSED_DUTY', 1470)
        self.declare_parameter('SERVO1_OPEN_DUTY', 600)

        self.declare_parameter('SERVO3_RESET_DUTY', 2500)

        self.declare_parameter('SERVO4_RESET_DUTY', 1595)

        self.declare_parameter('SERVO5_RESET_DUTY', 500)

        self.declare_parameter('SERVO6_RESET_DUTY', 500)

        self.declare_parameter('L1', 105)
        self.declare_parameter('L2', 90)
        self.declare_parameter('L3', 60)

        self.us = self.get_parameter('US_PER_DEGREE').value

        self.s1r = self.get_parameter('SERVO1_RESET_DUTY').value
        self.s1c = self.get_parameter('SERVO1_CLOSED_DUTY').value
        self.s1o = self.get_parameter('SERVO1_OPEN_DUTY').value

        self.s3r = self.get_parameter('SERVO3_RESET_DUTY').value

        self.s4r = self.get_parameter('SERVO4_RESET_DUTY').value

        self.s5r = self.get_parameter('SERVO5_RESET_DUTY').value

        self.s6r = self.get_parameter('SERVO6_RESET_DUTY').value

        self.l1 = self.get_parameter('L1').value
        self.l2 = self.get_parameter('L2').value
        self.l3 = self.get_parameter('L3').value

        ikConfigure(self.us, self.s1r, self.s1c, self.s1o, self.s3r, self.s4r, self.s5r, self.s6r, self.l1, self.l2, self.l3)

        self.get_logger().info('[SOLVER] All parameters are CONFIGURED - Service is READY')

    def solver_callback(self, request, response):
        pulses, response.joint_angles, reachable = solveIK(request.x, request.y, request.z, request.phi)
        response.servo_us.wrist = float(pulses[0])
        response.servo_us.elbow = float(pulses[1])
        response.servo_us.shoulder = float(pulses[2])
        response.servo_us.base = float(pulses[3])
        in_range = all(PULSE_MIN <= pulse <= PULSE_MAX for pulse in pulses)

        if not reachable:
            response.success = False
            response.msg = '[FAILURE] Wrist point is out of reach'
        elif not in_range:
            response.success = False
            response.msg = '[FAILURE] Servo pulse out of range ' + str(pulses)
        else:
            response.success = True
            response.msg = '[SUCCESS]'
            self.joint_positions = self.urdf_positions(response.joint_angles)
            self.publish_joint_state()

        return response

    def urdf_positions(self, joint_angles):
        theta1, theta2, theta3, yaw = joint_angles
        solved = {
            'shoulder_pan': float(yaw),
            'shoulder_lift': math.pi / 2.0 - float(theta1),
            'elbow': float(theta2),
            'wrist_flex': float(theta3),
        }
        return [solved.get(name, 0.0) for name in ARM_JOINTS]

    def publish_joint_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.name = list(ARM_JOINTS)
        msg.position = list(self.joint_positions)
        self.joint_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = Solver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()