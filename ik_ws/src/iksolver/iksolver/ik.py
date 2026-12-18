import math

def ikConfigure(us, s1r, s1c, s1o, s3, s4, s5, s6, l1, l2, l3):
    global US_PER_DEGREE, SERVO1_OPEN_DUTY, SERVO1_CLOSED_DUTY, SERVO1_RESET_DUTY, SERVO3_RESET_DUTY, SERVO4_RESET_DUTY, SERVO5_RESET_DUTY, SERVO6_RESET_DUTY, L1, L2, L3

    US_PER_DEGREE = us #11.1

    SERVO1_RESET_DUTY = s1r #770
    SERVO1_CLOSED_DUTY = s1c #1470
    SERVO1_OPEN_DUTY = s1o #600

    # SERVO2_RESET_DUTY = 2560

    SERVO3_RESET_DUTY = s3 #2500

    SERVO4_RESET_DUTY = s4 #1595

    SERVO5_RESET_DUTY = s5 #500

    SERVO6_RESET_DUTY = s6 #500

    L1 = l1 #105 mm, elbow joint origin in learm.urdf.xacro
    L2 = l2 #90 mm, wrist_flex joint origin
    L3 = l3 #60 mm, wrist_roll joint origin

def solveIK(x, y, z, phi):
    servo6_degree = math.degrees(math.atan2(y, x))
    servo6_us = int(SERVO6_RESET_DUTY + servo6_degree * US_PER_DEGREE)

    r = math.sqrt(x**2 + y**2)

    wx = r - L3 * math.cos(phi)
    wz = z - L3 * math.sin(phi)

    rw = math.sqrt((wx ** 2) + (wz ** 2))

    theta2_numerator = (L1 ** 2) + (L2 ** 2) - (rw ** 2)
    theta2_denominator = 2 * L1 * L2
    c = theta2_numerator / theta2_denominator
    reachable = -1.0 <= c <= 1.0
    c = max(-1.0, min(1.0, c))
    theta2 = math.pi - math.acos(c)

    theta1 = math.atan2(wz, wx) - math.atan2(L2 * math.sin(theta2), L1 + L2 * math.cos(theta2))

    theta3 = phi - theta1 - theta2

    theta1_deg = math.degrees(theta1)
    theta2_deg = math.degrees(theta2)
    theta3_deg = math.degrees(theta3)

    servo3_us = int(SERVO3_RESET_DUTY + theta3_deg * US_PER_DEGREE)
    servo4_us = int(SERVO4_RESET_DUTY + theta2_deg * US_PER_DEGREE)
    servo5_us = int(SERVO5_RESET_DUTY + theta1_deg * US_PER_DEGREE)

    pulses = [servo3_us, servo4_us, servo5_us, servo6_us]
    angles = [theta1, theta2, theta3, math.radians(servo6_degree)]
    return pulses, angles, reachable
