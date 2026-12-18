import ctypes
import math
import os
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState

from ik_interfaces.msg import ServoPulses
from ik_interfaces.srv import IkFloats

from iksolver.ik import ikConfigure, solveIK
from iksolver.link import Link
from iksolver.solver import ARM_JOINTS, PULSE_MAX, PULSE_MIN, Solver

L1 = 105.0
L2 = 90.0
L3 = 60.0


def setup_module():
    ikConfigure(
        11.1, 770, 1470, 600, 2500, 1595, 500, 500, L1, L2, L3)


def planar_fk(theta1, theta2, theta3, yaw):
    phi = theta1 + theta2 + theta3
    radial = (
        L1 * math.cos(theta1)
        + L2 * math.cos(theta1 + theta2)
        + L3 * math.cos(phi))
    z = (
        L1 * math.sin(theta1)
        + L2 * math.sin(theta1 + theta2)
        + L3 * math.sin(phi))
    return radial * math.cos(yaw), radial * math.sin(yaw), z, phi


def test_fk_matches_solveik_on_reachable_poses():
    checked = 0
    worst = 0.0
    for theta1 in (0.2, 0.8, 1.2):
        for theta2 in (0.3, 1.0, 1.6):
            for theta3 in (-0.8, 0.0, 0.5):
                for yaw in (0.0, 0.7, -0.4):
                    x, y, z, phi = planar_fk(theta1, theta2, theta3, yaw)
                    _pulses, angles, reachable = solveIK(x, y, z, phi)
                    if not reachable:
                        continue
                    x2, y2, z2, phi2 = planar_fk(*angles)
                    err = max(
                        abs(x2 - x),
                        abs(y2 - y),
                        abs(z2 - z),
                        abs(math.atan2(math.sin(phi2 - phi), math.cos(phi2 - phi))),
                    )
                    worst = max(worst, err)
                    checked += 1
    assert checked >= 50
    assert worst < 1e-6


def _spin_until(executor, predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


def _pulses(servo_us):
    return [servo_us.wrist, servo_us.elbow, servo_us.shoulder, servo_us.base]


def _positions(msg):
    return list(msg.position)


def _preload_interface_libs():
    # colcon on macOS does not forward DYLD_LIBRARY_PATH into pytest, so the
    # generated type support has to be opened by absolute path first.
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):
        libdir = os.path.join(prefix, 'lib')
        if not os.path.isdir(libdir):
            continue
        for name in sorted(os.listdir(libdir)):
            if name.startswith('libik_interfaces__') and name.endswith('.dylib'):
                ctypes.CDLL(os.path.join(libdir, name), mode=ctypes.RTLD_GLOBAL)


def test_solver_and_link_graph(monkeypatch):
    def refuse_serial(*_args, **_kwargs):
        import serial
        raise serial.SerialException('serial closed for test')

    monkeypatch.setattr('iksolver.link.serial.Serial', refuse_serial)
    _preload_interface_libs()

    rclpy.init()
    solver = Solver()
    link = Link()
    client = rclpy.create_node('ik_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(solver)
    executor.add_node(link)
    executor.add_node(client)
    try:
        assert link.connected is False

        states = []
        client.create_subscription(JointState, 'joint_states', states.append, 10)
        cli = client.create_client(IkFloats, 'ik_floats')
        pub = client.create_publisher(ServoPulses, 'servo_us', 10)

        assert _spin_until(executor, cli.service_is_ready)
        assert _spin_until(executor, lambda: len(states) > 0)
        assert list(states[-1].name) == list(ARM_JOINTS)
        assert _positions(states[-1]) == [0.0] * len(ARM_JOINTS)

        def call(x, y, z, phi):
            request = IkFloats.Request()
            request.x = x
            request.y = y
            request.z = z
            request.phi = phi
            future = cli.call_async(request)
            assert _spin_until(executor, future.done)
            return future.result()

        unreachable = call(400.0, 0.0, 0.0, 0.0)
        assert unreachable.success is False
        assert 'out of reach' in unreachable.msg
        held = len(states)
        assert _spin_until(executor, lambda: len(states) > held)
        assert _positions(states[-1]) == [0.0] * len(ARM_JOINTS)

        out_of_range = call(150.0, 0.0, 40.0, 0.0)
        assert out_of_range.success is False
        assert 'out of range' in out_of_range.msg
        assert any(pulse < PULSE_MIN or pulse > PULSE_MAX for pulse in _pulses(out_of_range.servo_us))
        assert _positions(states[-1]) == [0.0] * len(ARM_JOINTS)

        solved = call(0.0, 0.0, 140.0, 0.0)
        assert solved.success is True
        assert all(PULSE_MIN <= pulse <= PULSE_MAX for pulse in _pulses(solved.servo_us))
        home = [0.0] * len(ARM_JOINTS)
        assert _spin_until(executor, lambda: _positions(states[-1]) != home)
        assert states[-1].header.frame_id == 'base_link'
        pan = ARM_JOINTS.index('shoulder_pan')
        assert _positions(states[-1])[pan] == solved.joint_angles[3]

        command = ServoPulses()
        command.wrist = solved.servo_us.wrist
        command.elbow = solved.servo_us.elbow
        command.shoulder = solved.servo_us.shoulder
        command.base = solved.servo_us.base

        def delivered():
            pub.publish(command)
            return link.last_packet is not None

        assert _spin_until(executor, delivered)
        assert link.last_packet == (
            f"S3 {int(command.wrist)} S4 {int(command.elbow)} "
            f"S5 {int(command.shoulder)} S6 {int(command.base)}"
        )
    finally:
        solver.destroy_node()
        link.destroy_node()
        client.destroy_node()
        rclpy.shutdown()
