# Morpheus2

**ROS 2 Jazzy workspace for assistive robotics, robotic teleoperation, obstacle-aware haptic feedback, and human-robot interaction experiments.**

> Morpheus2 is free software distributed under the terms of the GNU General Public License v3.0 or later (GPL-3.0-or-later). See the `COPYING` file for full license terms.
>
> Maintained by Brian Sanyu Huo ([bshuo@ucdavis.edu](mailto:bshuo@ucdavis.edu)) at the [HRVIP Lab](https://hrvip.ucdavis.edu/), UC Davis.
>
> For an interactive workspace walkthrough (launch command builder, FACTR config plots, CSV log explorer, and test runner), open [morpheus2_walkthrough.ipynb](./morpheus2_walkthrough.ipynb).

---

## Table of Contents

- [Workspace Architecture](#workspace-architecture)
- [Installation & Docker Setup](#installation--docker-setup)
- [Hardware Setup (HRVIP Lab)](#hardware-setup-hrvip-lab)
- [Software Launch Instructions](#software-launch-instructions)
  - [All-in-One Launch Files](#all-in-one-launch-files)
  - [FACTR Teleoperation & Interactive Simulation](#factr-teleoperation--interactive-simulation)
  - [Modular Package Launches](#modular-package-launches)
- [Arduino Haptics Setup (`/dev/arduino`)](#arduino-haptics-setup-devarduino)
- [FACTR Dynamixel USB Latency Setup (`latency_timer=1`)](#factr-dynamixel-usb-latency-setup-latency_timer1)
- [Pupil Neon Eye-Tracking Network Check](#pupil-neon-eye-tracking-network-check)
- [Testing & Verification](#testing--verification)
- [Lab Reference](#lab-reference)

---

## Workspace Architecture

The repository sits inside `/root/ros2_ws/src` in the Docker container and uses ROS 2 Jazzy (`rmw_cyclonedds_cpp`), MoveIt 2, Pinocchio, and Gazebo Harmonic.

| Package | Purpose | Key Files / Entrypoints |
| --- | --- | --- |
| `morpheus_main` | Top-level orchestration launch files | `ur_main.launch.py`, `trossen_main.launch.py` |
| `morpheus_driver` | Robot drivers, end-effector pose publisher, gripper action servers | `ur_control.launch.py`, `xsarm_control.launch.py`, `ee_pose_publisher.py`, `robotiq_action_controller.py`, `onrobot_action_controller.py` |
| `morpheus_teleop` | Gamepad, Xbox 360, and keyboard-to-Joy twist teleoperation | `gamepad_twist.launch.py`, `key_gamepad_twist.launch.py`, `xbox360_twist.launch.py` |
| `morpheus_moveit` | MoveIt 2 & MoveIt Servo configurations | `ur_moveit.launch.py`, `xsarm_moveit.launch.py` |
| `morpheus_description` | URDF/Xacro models, SRDF scenes, calibration YAML, RViz configs, obstacle meshes | — |
| `morpheus_collision` | Distance-field collision monitoring (`collision/yaw/contact`) and Jacobian-transpose repulsion (`collision/torques`) | `collision.launch.py` |
| `morpheus_haptics` | Serial bridge to wearable vibrotactile Arduino sleeves/bands | `collision_send.launch.py` |
| `morpheus_trajectory` | Named-target MoveIt actions, goal haptics, and trajectory visualization | `move_to_named_target_action_server.launch.py`, `goal_haptics.launch.py`, `trajectory.launch.py` |
| `morpheus_spawner` | Dynamic MoveIt collision object spawner and attacher | `spawner.launch.py` |
| `morpheus_sim` | Gazebo Harmonic simulation launches | `ur5e_gazebo.launch.py`, `morpheus_gazebo.launch.py` |
| `morpheus_data` | Session orchestration and synchronized CSV / MCAP rosbag2 recording | `data.launch.py` |
| `morpheus_analysis` | Post-hoc CSV analysis and plotting utilities | `analysis.launch.py`, `scripts/analysis.py` |
| `morpheus_msgs` | Custom `.msg`, `.srv`, and `.action` interfaces | — |

Key submodules in `src/submodules/` include `FACTR_Teleop` (bilateral force-feedback leader-follower teleoperation), `gello_software` (including vendored `DynamixelSDK`), `cartesian_controllers`, `onrobot_driver` / `onrobot_description`, `robotiq_ros`, and the Interbotix Trossen ROS 2 stacks (Universal Robots stacks `ur_robot_driver` / `ur_description` are installed via apt/rosdep).

---

## Installation & Docker Setup

### 1. Prerequisites
- Install [Docker Engine / Docker Desktop](https://docs.docker.com/engine/install/) with NVIDIA Container Toolkit (required by `compose.yml` GPU reservations).
- Install [VS Code](https://code.visualstudio.com/download) with the **Docker** and **Dev Containers** / **Remote Development** extensions.

### 2. Clone Repository & Submodules

```bash
git clone https://github.com/huoshengyu/Morpheus2
cd Morpheus2
git submodule update --init --recursive
```

### 3. Build and Start the Container

Use the base `compose.yml` combined with the host-specific override (`compose.ubuntu.yml` on native Ubuntu Linux, or `compose.wsl.yml` on WSL2):

```bash
# Native Ubuntu Linux (host networking, X11/Wayland sockets, and /dev + usb-serial passthrough)
docker compose -f compose.yml -f compose.ubuntu.yml up -d --build

# Windows WSL2 (WSLg mounts + USB bus passthrough; use `usbipd attach --wsl` for serial hardware)
docker compose -f compose.yml -f compose.wsl.yml up -d --build
```

The container (`morpheus2`) mounts this directory to `/root/ros2_ws/src`, targets ROS 2 Jazzy on Ubuntu 24.04 with CUDA 13.3, and includes a Python 3.12 virtual environment at `/root/ros2_ws/.venv`.

### 4. Attach VS Code & Configure Display Forwarding

1. Open VS Code, click the **Docker** icon in the left sidebar, right-click the running `morpheus2` container, and select **Attach Visual Studio Code**.
2. To forward GUI applications (RViz, Gazebo, Matplotlib) on Ubuntu Linux, run on the **host** terminal before launching GUIs inside the container:

   ```bash
   xhost +
   w
   ```

   Note the `TTY` display value (for example `:1` or `:0`), then inside the container terminal set:

   ```bash
   export DISPLAY=:1
   ```

### 5. Build the ROS 2 Workspace

Inside the container at `/root/ros2_ws`:

```bash
colcon build --symlink-install
source install/setup.bash
```

*(Ensure `source /opt/ros/jazzy/setup.bash` and `source /root/ros2_ws/install/setup.bash` are active in every new terminal.)*

---

## Hardware Setup (HRVIP Lab)

### Powering On Equipment

- **FACTR / IRSS Leader Arm:** Plug the 12V power brick into the AC outlet and the USB cable into the host PC.
- **Gamepad / PS4 Controller:** Plug in via USB or connect over Bluetooth before launching teleop.
- **UR5e Arm:** Power on the control box. Ensure the teach pendant mode matches your operation mode (see below).
- **Trossen ViperX 300 S (VX300s):** Plug in the 12V power adapter and connect the U2D2 USB controller to the host PC.
- **OnRobot RG2-FT:** Plug in the Ethernet cable from the OnRobot compute box to the switch (green LEDs indicate link), and connect the black power cable at the base of the robot.
- **Robotiq 2f-85:** Connect the RS-485 USB adapter to the host PC.

### UR5e Teach Pendant: Remote vs. Local Control

1. Unlock the screen with the pendant password (or check the password noted on the control box).
2. In the top-right dropdown next to the hamburger menu, switch between **Remote Control** and **Local Control**:
   - **Local Control:** Move the arm manually via the pendant or Freedrive, and start the External Control program if required.
   - **Remote Control:** Required for ROS 2 `ur_robot_driver` control. Also verify **Installation -> External Control** matches your host IP and port configuration.
3. On the bottom-left power indicator, power on the robot and release brakes until the status turns **Green**.

---

## Software Launch Instructions

### All-in-One Launch Files

Use `morpheus_main` to launch the robot driver, MoveIt 2 / Servo, teleop controller, optional collision avoidance, haptics, object spawner, and data logger together.

#### Universal Robots (`ur_main.launch.py`)

Key arguments and defaults:
- `ur_type` (default: `ur5e`)
- `robot_ip` (default: `192.168.1.102`)
- `use_mock_hardware` (`false` | `true`, default: `false` — follower robot mock hardware)
- `use_sim_time` (`false` | `true`, default: `false`)
- `robot_name` (default: `""` — optional ROS namespace)
- `tf_prefix` (default: `""` — optional URDF/SRDF joint/link prefix)
- `ee_type` (`""` | `robotiq` | `onrobot`, default: `""`)
- `connection_type` (`tcp` | `serial`, default: `tcp` — OnRobot gripper connection type when `ee_type:=onrobot`)
- `gripper_ip` (default: `""` — resolves to `192.168.1.1` for `onrobot` or `robot_ip` for `robotiq`)
- `gripper_port` (default: `""` — resolves to `502` for OnRobot Modbus TCP or `63352` for Robotiq socket/TCP)
- `tool_tcp_port` (default: `54321` — UR tool communication bridge TCP port)
- `trajectory_controller` (default: `""` — defaults to `joint_trajectory_controller` in mock/sim or `scaled_joint_trajectory_controller` on real hardware)
- `controller` (`""` | `none` | `gamepad` | `ps4` | `xbox` | `xbox360` | `keyboard` | `leader_follower` | `factr`, default: `gamepad`)
- `frame_id` (default: `base_link`)
- `use_mock_leader` (`""` | `false` | `true`, default: `""` — matches `use_mock_hardware` unless explicitly overridden)
- `factr_config` (default: `ur5e.yaml` — YAML file in `factr_teleop/configs/`)
- `sim_leader_gui` (`false` | `true`, default: `false`)
- `collision` (`false` | `true`, default: `false`)
- `collision_haptics` (`false` | `true`, default: `false`)
- `haptics_protocol` (`sleeve` | `band`, default: `sleeve`)
- `silent_on_axial` (`false` | `true`, default: `false` — silence `band` haptics on purely axial contacts)
- `launch_rviz` (`true` | `false`, default: `true`)
- `spawner` (`false` | `true`, default: `false`)
- `data` (`false` | `true`, default: `false`)

Examples:

```bash
# UR5e mock hardware with keyboard twist teleop, collision, and spawner
ros2 launch morpheus_main ur_main.launch.py \
  use_mock_hardware:=true controller:=keyboard collision:=true spawner:=true

# Real UR5e with Robotiq gripper, gamepad teleop, collision haptics, and data logging
ros2 launch morpheus_main ur_main.launch.py \
  robot_ip:=192.168.1.102 ee_type:=robotiq controller:=gamepad \
  collision:=true collision_haptics:=true data:=true
```

#### Trossen Robotics (`trossen_main.launch.py`)

Key arguments and defaults:
- `robot_model` (default: `vx300s`)
- `robot_name` (defaults to `robot_model`)
- `use_mock_hardware` (`false` | `true`, default: `false` — follower robot mock hardware)
- `use_sim_time` (`false` | `true`, default: `false`)
- `controller` (`gamepad` | `xbox` | `xbox360` | `ps4` | `keyboard` | `leader_follower` | `factr` | `none`, default: `gamepad`)
- `frame_id` (defaults to `<robot_name>/base_link`)
- `end_effector` (defaults to `<robot_name>/ee_gripper_link`)
- `factr_config` (default: `vx300s.yaml` — YAML file in `factr_teleop/configs/`)
- `use_mock_leader` (`""` | `false` | `true`, default: `""` — matches `use_mock_hardware` unless explicitly overridden)
- `sim_leader_gui` (`false` | `true`, default: `false`)
- `collision` (`false` | `true`, default: `false`)
- `collision_haptics` (`false` | `true`, default: `false`)
- `haptics_protocol` (`sleeve` | `band`, default: `sleeve`)
- `silent_on_axial` (`false` | `true`, default: `false` — silence `band` haptics on purely axial contacts)
- `launch_rviz` (`true` | `false`, default: `true`)
- `spawner` (`false` | `true`, default: `false`)
- `data` (`false` | `true`, default: `false`)

Examples:

```bash
# VX300s mock hardware with keyboard twist teleop
ros2 launch morpheus_main trossen_main.launch.py \
  robot_model:=vx300s use_mock_hardware:=true controller:=keyboard

# Real VX300s with gamepad, collision, haptics, and spawner
ros2 launch morpheus_main trossen_main.launch.py \
  robot_model:=vx300s controller:=gamepad collision:=true collision_haptics:=true spawner:=true
```

---

### FACTR Teleoperation & Interactive Simulation

Setting `controller:=factr` automatically configures `forward_position_controller` on both `ur_main.launch.py` and `trossen_main.launch.py`, starts `factr_teleop_ur_ros` (`ur5e.yaml` or `vx300s.yaml`), and pairs with `collision:=true` for bilateral collision resistance.

**Real hardware FACTR + real follower:**

```bash
# UR5e with physical FACTR leader arm
ros2 launch morpheus_main ur_main.launch.py \
  robot_ip:=192.168.1.102 controller:=factr collision:=true

# VX300s with physical FACTR leader arm
ros2 launch morpheus_main trossen_main.launch.py \
  robot_model:=vx300s controller:=factr collision:=true
```

**Real hardware FACTR + simulated/mock follower:**

```bash
# Physical FACTR leader controlling mock UR5e follower (with collision resistance)
ros2 launch morpheus_main ur_main.launch.py \
  use_mock_hardware:=true use_mock_leader:=false controller:=factr collision:=true

# Physical FACTR leader controlling mock VX300s follower (with collision resistance)
ros2 launch morpheus_main trossen_main.launch.py \
  robot_model:=vx300s use_mock_hardware:=true use_mock_leader:=false controller:=factr collision:=true
```

**Interactive simulation (without physical leader or follower hardware):**

1. **GUI joint sliders (`sim_leader_gui:=true`):** launches `joint_state_publisher_gui` mapped to `leader/joint_states` alongside `use_mock_hardware:=true controller:=factr`:

   ```bash
   # VX300s FACTR simulation with joint slider GUI
   ros2 launch morpheus_main trossen_main.launch.py \
     robot_model:=vx300s use_mock_hardware:=true controller:=factr sim_leader_gui:=true

   # UR5e FACTR simulation with joint slider GUI
   ros2 launch morpheus_main ur_main.launch.py \
     use_mock_hardware:=true controller:=factr sim_leader_gui:=true
   ```

2. **Simulated Dynamixel leader node (`factr_sim_leader`):** for interactive leader motion / torque feedback testing without hardware, launch the main stack without `sim_leader_gui:=true` and run `factr_sim_leader` in a second sourced terminal:

   ```bash
   # For VX300s
   ros2 run factr_teleop factr_sim_leader --config vx300s.yaml --ros-args -r __ns:=/vx300s

   # For UR5e
   ros2 run factr_teleop factr_sim_leader --config ur5e.yaml --ros-args -r __ns:=/ur5e
   ```

---

### Modular Package Launches

If you prefer running subsystems individually across separate terminals:

```bash
# Robot drivers
ros2 launch morpheus_driver ur_control.launch.py
ros2 launch morpheus_driver xsarm_control.launch.py

# MoveIt 2 & Servo
ros2 launch morpheus_moveit ur_moveit.launch.py
ros2 launch morpheus_moveit xsarm_moveit.launch.py

# Teleop twist inputs
ros2 launch morpheus_teleop key_gamepad_twist.launch.py
ros2 launch morpheus_teleop gamepad_twist.launch.py
ros2 launch morpheus_teleop xbox360_twist.launch.py

# Collision monitoring, haptics, and dynamic obstacle spawner
ros2 launch morpheus_collision collision.launch.py
ros2 launch morpheus_haptics collision_send.launch.py serial_port:=/dev/arduino protocol:=sleeve mock_mode:=false
ros2 launch morpheus_spawner spawner.launch.py

# Trajectory actions and goal haptics
ros2 launch morpheus_trajectory move_to_named_target_action_server.launch.py
ros2 launch morpheus_trajectory goal_haptics.launch.py
ros2 launch morpheus_trajectory trajectory.launch.py

# Data recording (CSV & optional MCAP bag) and post-hoc analysis
ros2 launch morpheus_data data.launch.py namespace:=ur5e base_dir:=/root/ros2_ws/data record_csv:=true record_bag:=false subject_id:=subject_01 task_name:=teleoperation trial:=1
ros2 launch morpheus_analysis analysis.launch.py filename:=/root/ros2_ws/data/<session>.csv
ros2 run morpheus_analysis analysis.py /root/ros2_ws/data/<session>.csv --save --no-show

# Gazebo Harmonic simulation
ros2 launch morpheus_sim ur5e_gazebo.launch.py
ros2 launch morpheus_sim morpheus_gazebo.launch.py
```

`collision_send.launch.py` supports `protocol:=sleeve` (`morpheus_haptic_driver.ino`), `protocol:=band` (`vibro_serial.ino`), and `mock_mode:=true` for testing without an attached microcontroller. (`ur_main.launch.py` and `trossen_main.launch.py` expose the same options via `haptics_protocol:=band` and `silent_on_axial:=true|false`.)

---

## Arduino Haptics Setup (`/dev/arduino`)

On the **host** Linux machine, create a persistent udev symlink so the Arduino serial bridge always appears at `/dev/arduino`:

1. Create `/etc/udev/rules.d/99-arduino.rules`:

   ```bash
   sudo nano /etc/udev/rules.d/99-arduino.rules
   ```

2. Add the udev rule (matches the CH340 USB-serial adapter; adjust `idVendor` / `idProduct` from `lsusb` if your board differs):

   ```udev
   SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="arduino"
   ```

3. Reload udev rules and verify the symlink:

   ```bash
   sudo udevadm control --reload-rules
   sudo udevadm trigger
   ls -l /dev/arduino
   ```

---

## FACTR Dynamixel USB Latency Setup (`latency_timer=1`)

FACTR's 500 Hz Dynamixel control loop requires the FTDI USB-serial adapter's `latency_timer` to be `1` ms (the Linux default is `16` ms). On the **host** Linux machine, create `/etc/udev/rules.d/99-dynamixel.rules`:

```udev
ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"
```

Reload udev rules, replug the FTDI adapter, and verify:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

### Physical UR5e FACTR Calibration & Bringup Runbook

1. **Inspect servos, USB latency, signs, and offsets (no follower robot moved):**

   ```bash
   # Probe /dev/serial/by-id, latency_timer, baud/return-delay, and offsets
   ros2 run factr_teleop factr_calibrate --config ur5e.yaml --scan-baud

   # Optional: write 4 Mbps baud rate & Return Delay = 0 on detected servos
   ros2 run factr_teleop factr_calibrate --config ur5e.yaml --scan-baud --configure-servos

   # Verify positive joint directions and test isolated leader gravity compensation
   ros2 run factr_teleop factr_calibrate --config ur5e.yaml --sign-check --grav-comp-test
   ```

2. **Test physical FACTR leader against mock UR5e + Robotiq + collision:**

   ```bash
   ros2 launch morpheus_main ur_main.launch.py \
     use_mock_hardware:=true use_mock_leader:=false ee_type:=robotiq controller:=factr collision:=true spawner:=true
   ```

3. **Run physical FACTR leader against real UR5e (start at reduced speed on Teach Pendant):**

   ```bash
   ros2 launch morpheus_main ur_main.launch.py \
     robot_ip:=192.168.1.102 ee_type:=robotiq controller:=factr collision:=true
   ```

---

## Pupil Neon Eye-Tracking Network Check

When streaming gaze/IMU data over UDP from the Pupil Neon companion phone on the lab Wi-Fi:

1. Connect both the host PC and the Pupil Neon companion device to the lab wireless router.
2. Ping the companion phone IP (check the phone's Wi-Fi settings) from the host PC:

   ```bash
   ping 192.168.1.113
   ```

3. Verify UDP packets on port `16571` (`wlo1` interface):

   ```bash
   sudo tcpdump -i wlo1 udp port 16571
   ```

   If packets do not arrive, confirm the companion app is actively streaming and verify host firewall rules for port `16571`.

---

## Testing & Verification

Run the ROS 2 package unit and integration tests from `/root/ros2_ws`:

```bash
colcon test --packages-select morpheus_collision morpheus_driver morpheus_data morpheus_analysis morpheus_spawner morpheus_haptics morpheus_teleop morpheus_sim
colcon test-result --verbose
```

Run the FACTR simulated leader tests directly with `pytest`:

```bash
pytest src/submodules/FACTR_Teleop/src/factr_teleop/test/test_sim_leader.py
```

---

## Lab Reference

- Additional UC Davis HRVIP lab notes & setup documentation: [Morpheus Student Group (Notion)](https://www.notion.so/Morpheus-Student-Group-4d9b4c5947c34823b4dcc76b30b47f8b)
