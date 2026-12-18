# LeArm IK

Give the Hiwonder LeArm an XYZ target and an optional tool pitch. This ROS 2 workspace solves the inverse kinematics and turns the result into servo commands for the wrist flex, elbow, shoulder, and base. It also previews the solved pose in TF, so you can try it without the arm or ESP32 plugged in.

## Try it without hardware

I tested this with ROS 2 Jazzy and Python 3.12 on Apple Silicon using [RoboStack](https://robostack.github.io/). Start with an active Jazzy environment. You'll need `colcon`, CMake, a C/C++ toolchain, and `rosidl_default_generators` to build the workspace. The nodes use `xacro`, `robot_state_publisher`, and PySerial. Install `pytest` if you want to run the tests.

From the repo root:

```sh
cd ik_ws
colcon build
source install/setup.zsh
ros2 launch iksolver solver.launch.py start_link:=false
```

Use `install/setup.bash` if you're in Bash. Stick with a regular `colcon build` on the tested setup: its version of setuptools no longer supports the editable install used by `--symlink-install`.

Once the solver logs `Service is READY`, activate the same ROS environment in a second terminal and run this from `ik_ws`:

```sh
source install/setup.zsh
ros2 run iksolver input
```

Enter `X Y Z [pitch]` as whole numbers. The CLI takes XYZ in millimeters and pitch in degrees. If you leave pitch out, it uses −45° below `Z = 100 mm` and 0° otherwise.

- `0 0 140` - accepted; the pose preview updates.
- `400 0 0` - the wrist target is out of reach.
- `150 0 40` - the geometry works, but at least one pulse is outside the servo range.

If your first request says the service isn't available, give ROS a moment to discover the solver and try again.

To see the frames in RViz, add a TF display and set the fixed frame to `base_link`. The STL files aren't bundled; you'll need the `learm_ros2` mesh package to see the arm itself.

## What happens to a target

1. `input` sends the target to the `ik_floats` service. The service uses millimeters for XYZ and radians for `phi` (tool pitch). The origin is at the shoulder, not `base_link`; at zero yaw, +X is forward and +Z is up.
2. The solver works out the base yaw, then uses the law of cosines to solve the shoulder–elbow–wrist chain in a plane. It uses one elbow branch and takes a straight elbow as zero. The three link lengths in [the solver config](ik_ws/src/iksolver/config/solver_params.yaml) are 105, 90, and 60 mm, taken from the URDF.
3. The service returns joint angles in radians and pulse widths in microseconds. A solve succeeds only if the wrist target is reachable and all four pulses are within 500–2,500 µs. Out-of-range pulses are rejected rather than clipped.
4. On success, the solver converts the angles to the URDF's joint conventions (zero is upright) and publishes `joint_states` for `robot_state_publisher` to turn into TF. A failed solve leaves the last accepted pose in place. This is a preview of the IK solution, not hardware feedback: calling the service directly updates the preview but doesn't send a servo command.

## Connect the ESP32

The `input` node publishes successful results on `servo_us`. The `link` node subscribes and sends this line over UART at 115200 baud:

```text
S3 <us> S4 <us> S5 <us> S6 <us>\n
```

S3 is wrist flex, S4 is elbow, S5 is shoulder, and S6 is base. The gripper (S1) and wrist roll (S2) are in the URDF but aren't commanded by this solver.

The default port is `/dev/cu.usbserial-110`. To use another port, copy [the link config](ik_ws/src/iksolver/config/link_params.yaml), change `port`, and pass your file to the launch command:

```sh
ros2 launch iksolver solver.launch.py link_params:=/absolute/path/to/link_params.yaml
```

If you launch with the bridge enabled and the port can't open, `link` logs the packet in test mode instead of sending it. This is useful if you want to see the UART output with the ESP32 unplugged.

## Run the tests

From `ik_ws`, with the workspace sourced:

```sh
colcon test --packages-select iksolver
colcon test-result --verbose
```

The tests check the IK against forward kinematics and use real ROS 2 nodes to check service responses, joint-state updates, and UART packet formatting. No hardware is needed.
