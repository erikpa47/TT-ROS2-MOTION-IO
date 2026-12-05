# ROS 2 host driver

This is the host-side ROS 2 package for TT-ROS2-MOTION-IO. It runs on a Raspberry Pi or Jetson that has a compatible Linux SPI interface. ROS 2 runs on the host; the Tiny Tapeout ASIC is an SPI peripheral.

## Package

\`tt_ros2_motion_io\` provides:

- SPI register access using Linux \`spidev\`, SPI mode 0.
- Subscription to \`/cmd_vel\` (\`geometry_msgs/msg/Twist\`).
- Differential-drive conversion to PWM and H-bridge direction registers.
- Encoder polling and publication of \`/joint_states\` and \`/odom\`.
- A command timeout watchdog that disables the motor outputs.

## Build on a ROS 2 host

Install the system SPI Python binding and ROS 2 dependencies, then copy or clone this repository into a ROS 2 workspace:

\`\`\`bash
sudo apt install python3-spidev
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/erikpa47/TT-ROS2-MOTION-IO.git
cd ~/ros2_ws
colcon build --packages-select tt_ros2_motion_io
source install/setup.bash
\`\`\`

Enable SPI in the host OS and grant the runtime user access to \`/dev/spidevB.D\`. The default parameters use bus 0, device 0; configure these to match the board.

Run:

\`\`\`bash
ros2 launch tt_ros2_motion_io motion_io.launch.py
\`\`\`

## Important platform note

Raspberry Pi and Jetson systems may ship with different operating systems and ROS 2 support. The SPI protocol is independent of ROS 2, but the selected ROS 2 distribution must be supported by the installed OS image. In particular, stock JetPack 4 / Ubuntu 18.04 on Jetson Nano should not be assumed to support native ROS 2 Humble; use a supported OS/image or an explicitly validated alternative.

## Hardware safety

- Connect the ASIC outputs to a compatible dual H-bridge, never directly to motors.
- The host watchdog is a software backup, not a safety-rated stop.
- Keep an independent physical motor-power interlock.
- Check GF180MCU pad voltages, board pin routing and motor-driver logic levels before wiring.
- Validate SPI clock timing and actual encoder scaling on the assembled hardware before robot operation.
