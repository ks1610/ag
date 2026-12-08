 
# Autonomous Wheeled Humanoid Delivery Robot

 
<p align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white" />
  <img src="https://img.shields.io/badge/Nav2-Navigation-3B82F6?style=for-the-badge" />
  <img src="https://img.shields.io/badge/LiDAR-LD14-E67E22?style=for-the-badge" />
  <img src="https://img.shields.io/badge/YOLOv8-Computer_Vision-8A2BE2?style=for-the-badge" />
  <img src="https://img.shields.io/badge/Arduino-Firmware-00979D?style=for-the-badge&logo=arduino&logoColor=white" />
  <img src="https://img.shields.io/badge/Raspberry_Pi-4-C51A4A?style=for-the-badge&logo=raspberrypi&logoColor=white" />
</p>

An autonomous wheeled humanoid robot designed for navigation, object recognition, and pick-and-place delivery tasks. The project supports both Gazebo Harmonic simulation and real-world operation using a Raspberry Pi 4 and an Arduino-based motor and actuator control system.

<p align="center">
  <img src="report/asset/robot.png" alt="Robot" width="600">
</p>
---

## Table of Contents

- [1. Project Overview](#1-project-overview)
- [2. System Architecture](#2-system-architecture)
  - [2.1 Hardware and Software Architecture](#21-hardware-and-software-architecture)
  - [2.2 Data Flow: Sensors to Actuators](#22-data-flow-sensors-to-actuators)
  - [2.3 Autonomous Pick-and-Place Workflow](#23-autonomous-pick-and-place-workflow)
- [3. Repository Structure](#3-repository-structure)
- [4. Hardware Components and Connections](#4-hardware-components-and-connections)
  - [4.1 Main Components](#41-main-components)
  - [4.2 Arduino 1 Pin Configuration](#42-arduino-1-master-pin-configuration)
  - [4.3 Arduino 2 Pin Configuration](#43-arduino-2-slave-pin-configuration)
  - [4.4 Communication Interfaces](#44-communication-interfaces)
- [5. Software Requirements](#5-software-requirements)
- [6. Installation and Build](#6-installation-and-build)
- [7. Running the Simulation](#7-running-the-simulation)
- [8. Running the Real Robot](#8-running-the-real-robot)
  - [8.1 Start Navigation and RViz](#81-start-navigation-and-rviz)
  - [8.2 Start Autonomous Pick-and-Place](#82-start-autonomous-pick-and-place)
  - [8.3 Manual Keyboard Control](#83-manual-keyboard-control)
  - [8.4 Mapping and Saving a Map](#84-mapping-and-saving-a-map)
- [9. Important ROS 2 Topics](#9-important-ros-2-topics)
- [10. Troubleshooting](#10-troubleshooting)

---

## 1. Project Overview

This project develops a wheeled humanoid delivery robot using ROS 2 Jazzy, Nav2, a 2D LiDAR, computer vision, and an Arduino-based control system. The Raspberry Pi 4 acts as the main processing unit: it receives LiDAR scans and camera images, performs localization, navigation, and visual object detection, then coordinates motion and manipulation commands. Arduino 1 manages the upper-body actuators and lift while communicating with Arduino 2 over I2C. Arduino 2 controls the differential-drive wheels and reads their encoders. The repository includes robot models, simulation environments, firmware, vision resources, navigation configurations, and real-robot launch files for autonomous delivery and manipulation tasks.

### Main Features

- Differential-drive mobile robot with two powered wheels.
- 2D LiDAR-based mapping, localization, and obstacle detection.
- Autonomous navigation using ROS 2 Nav2.
- Camera-based object recognition using YOLOv8 resources.
- Arduino-based wheel, arm, and lift control.
- Encoder feedback for wheel odometry.
- Autonomous pick-and-place mission.
- Gazebo Harmonic simulation support.
- RViz visualization and robot state monitoring.

---

## 2. System Architecture

### 2.1 Hardware and Software Architecture

The Raspberry Pi 4 is the central processing unit. It runs ROS 2 Jazzy and coordinates sensor data, navigation, computer vision, and high-level robot tasks.

| Subsystem | Main Component | Responsibility |
|---|---|---|
| Main computer | Raspberry Pi 4 | Runs ROS 2, Nav2, perception, and mission control |
| Navigation sensor | LD14 2D LiDAR | Provides laser scans for localization and obstacle detection |
| Vision sensor | Camera | Captures images for object recognition |
| Navigation | Nav2 + AMCL | Path planning, localization, and autonomous movement |
| Vision | YOLOv8 | Detects objects in camera images |
| Main controller | Arduino 1 | Controls upper-body actuators and lift; communicates with Arduino 2 |
| Wheel controller | Arduino 2 | Controls left/right wheel motors and reads encoders |
| Motor drivers | BTS7960 | Drives DC motors |
| Servo controller | PCA9685 | Controls arm servos |

### 2.2 Data Flow: Sensors to Actuators

The system uses the Raspberry Pi as the bridge between high-level ROS 2 processing and low-level Arduino hardware control.

```text
                 ENVIRONMENT
                      |
          +-----------+-----------+
          |                       |
          v                       v
    +-----------+           +-----------+
    |  LD14     |           |  Camera   |
    |  LiDAR    |           |           |
    +-----------+           +-----------+
          |                       |
          | LaserScan             | Image
          v                       v
    +-----------------------------------+
    |          RASPBERRY PI 4           |
    |             ROS 2 Jazzy           |
    |                                   |
    |  +-------------+  +-------------+ |
    |  | Nav2 / AMCL |  | YOLOv8      | |
    |  | Navigation  |  | Detection   | |
    |  +-------------+  +-------------+ |
    |          |              |         |
    |          +------+-------+         |
    |                 |                 |
    |       Mission / Motion Control    |
    |                 |                 |
    |          serial_bridge            |
    +-----------------+-----------------+
                      |
                 UART / USB
                      |
                      v
             +----------------+
             |   ARDUINO 1    |
             |     MASTER     |
             |                |
             | - Arm servos   |
             | - Lift motor   |
             | - Limit switch |
             +----------------+
                      |
                 I2C 100 kHz
                      |
                      v
             +----------------+
             |   ARDUINO 2    |
             |     SLAVE      |
             |                |
             | - Wheel control|
             | - Encoder read |
             +----------------+
                      |
                      v
             +----------------+
             | BTS7960 Drivers|
             | Left / Right   |
             +----------------+
                      |
                      v
                WHEEL MOTORS
```

**Processing flow:**

1. The LD14 LiDAR scans the surrounding environment and sends laser scan data to the Raspberry Pi.
2. The camera captures images and sends them to the Raspberry Pi for visual processing.
3. ROS 2 nodes process sensor data. Nav2 and AMCL handle localization, path planning, and navigation. The vision subsystem uses YOLOv8 resources for object detection.
4. The mission controller coordinates navigation and manipulation commands.
5. `serial_bridge` converts ROS 2 commands into the serial protocol understood by Arduino 1.
6. Arduino 1 controls the arm servos and lift motor. It also sends wheel-control information to Arduino 2 over I2C.
7. Arduino 2 controls the left and right wheel motors through BTS7960 drivers and reads encoder feedback.
8. Odometry and hardware status are returned to the Raspberry Pi for monitoring and robot control.

### 2.3 Autonomous Pick-and-Place Workflow

The current real-robot mission follows this sequence:

```text
                 +----------------------+
                 |        START         |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Start Navigation     |
                 | Nav2 + AMCL + LiDAR  |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Wait for Navigation  |
                 | and Localization     |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Navigate to Position |
                 | 1                    |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Move Forward 0.5 m   |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Execute PICK         |
                 | Arduino 1            |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Navigate to Position |
                 | 2                    |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Execute RELEASE      |
                 | Arduino 1            |
                 +----------+-----------+
                            |
                            v
                 +----------------------+
                 | Mission Completed    |
                 +----------------------+
```

The mission currently uses predefined map coordinates and movement parameters. Camera-based detection is part of the project's vision resources; it should be treated as a separate subsystem unless its detection output is explicitly connected to the mission controller.

---

## 3. Repository Structure

```text

ag/\
│\
├── cad/                                        # Mechanical design and 3D CAD models of the robot\
├── curcuit/                                    # Electronic circuit diagrams and hardware connection designs\
├── maps/                                       # Occupancy grid maps saved from the real-world environment\
├── model/                                      # YOLOv8 model weights, training resources, and object detection programs\
├── program/                                    # Arduino firmware and low-level hardware control programs\
│   ├── device/                                 # Individual hardware testing programs for actuators and electronic components\
│   │   ├── arduino1test/                       # Arduino 1 standalone testing programs\
│   │   ├── communication/                      # Serial and I2C communication testing programs\
│   │   ├── dongcodc/                           # DC motor control testing programs\
│   │   ├── dongcodcencoder/                    # DC motor and rotary encoder testing programs\
│   │   ├── pcamodule/                          # PCA9685 servo driver module testing programs\
│   │   ├── servo/                              # Servo motor control and position testing programs\
│   │   ├── steppermotor/                       # Stepper motor control testing programs\
│   │   └── testsignal.py                       # Signal testing utility\
│   │\
│   └── main/                                   # Main firmware for the two Arduino controllers\
│       ├── arduino1/arduino1.ino               # Master controller for arm servos, lift motor, and Arduino communication\
│       └── arduino2/arduino2.ino               # Slave controller for differential-drive motors and encoder feedback\
│\
├── report/                                     # Project documentation, technical reports, and related assets\
├── src/                                        # ROS 2 workspace source code\
│   ├── fullrobotassem/                         # Main ROS 2 package for robot simulation, navigation, and mission control\
│   │   ├── bluetooth_robot_kit/                # Bluetooth-based robot control application and related resources\
│   │   ├── config/                             # ROS 2, Nav2, localization, and mapping configuration files\
│   │   ├── launch/                             # ROS 2 launch files for simulation, hardware, navigation, and missions\
│   │   │   ├── auto_pick_place.launch.py       # Launches the autonomous pick-and-place mission on the real robot\
│   │   │   ├── auto_pick_real.launch.py        # Launches the automatic picking task on the simulator robot\
│   │   │   ├── display.launch                  # Robot model visualization launch configuration\
│   │   │   ├── display.launch.py               # Launches robot visualization in RViz\
│   │   │   ├── gazebo.launch                   # Gazebo simulation launch configuration\
│   │   │   ├── gazebo.launch.py                # Launches the robot simulation in Gazebo Harmonic\
│   │   │   ├── mapping.launch.py               # Launches SLAM-based mapping in simulation\
│   │   │   ├── mapping_all.launch.py           # Launches the complete real-robot mapping system\
│   │   │   ├── maze_navigation.launch.py       # Launches autonomous navigation in a maze environment\
│   │   │   ├── nav2_auto.launch.py             # Launches autonomous navigation using Nav2 in simulation\
│   │   │   ├── nav2_real.launch.py             # Configures and launches Nav2 for real-robot navigation\
│   │   │   ├── navigation_real.launch.py       # Launches the complete real-robot navigation and hardware interface system\
│   │   │   ├── pick_and_place.launch.py        # Launches the pick-and-place task in simulation\
│   │   │   └── real_mapping.launch.py          # Launches mapping on the physical robot\
│   │   │\
│   │   ├── maps/                               # Occupancy grid maps and map resources for simulation\
│   │   ├── meshes/                             # 3D mesh models used to construct the robot and simulation objects\
│   │   ├── scripts/                            # Python scripts and ROS 2 nodes for navigation, perception, and robot control\       
│   │   │   ├── bluetooth_teleop.py             # Bridge bluetooth app control
│   │   │   ├── box_picker_node.py              # Pick reuquest on simmulator
│   │   │   ├── mission_node.py                 # Position navigate test on simulator
│   │   │   ├── pick_place_mission.py           # Request pick and place mission for real Robot
│   │   │   ├── request_pick.py                 # Single pick request on simulator 
│   │   │   └── upper_body_pannel.py            # Upper body control pannel on simulator
│   │   │
│   │   ├── textures/                           # Texture and material files for robot and simulation models\
│   │   ├── urdf/                               # URDF and Xacro files describing robot links, joints, and sensor configurations\
│   │   ├── worlds/                             # Gazebo world files defining simulation environments and objects\
│   │   ├── .gitignore                          # Git exclusion rules for the ROS 2 package\
│   │   ├── CMakeLists.txt                      # CMake build configuration and resource installation rules\
│   │   ├── export.log                          # Log file generated during resource export or processing\
│   │   └── package.xml                         # ROS 2 package metadata and dependency declarations\
│   │\
│   └── robot_hardware/                         # ROS 2 hardware interface package for Raspberry Pi and Arduino communication\
│       ├── resource/                           # Ament resource index files for ROS 2 package discovery\
│       ├── robot_hardware/                     # Python module containing hardware communication and interface implementations\
│       │   ├── serial_bridge.py                # Serial communication bridge between ROS 2 and Arduino 1\
│       │   ├── serial_bridge.py.bak            # Backup copy of the serial communication bridge\
│       │   └── __init__.py                     # Python package initialization file\
│       ├── test/                               # Unit tests and package testing resources\
│       ├── package.xml                         # ROS 2 package metadata and dependency declarations\
│       ├── setup.cfg                           # Python package installation and script configuration\
│       └── setup.py                            # Python package build and installation configuration\
│\
├── .gitignore                                  # Git rules for excluding generated files and unnecessary resources\
├── CardboardBox.v1i.yolov8.zip                 # YOLOv8 cardboard box detection dataset\
└── Readme.md                                   # Project overview, system architecture, installation, and usage instructions\

```

> The tree highlights the main project files. Some generated files, local workspace files, and auxiliary scripts are omitted for readability.

### Important Directories

| Directory | Description |
|---|---|
| `cad/` | Mechanical design |
| `curcuit/` | Electronic circuit design |
| `model/` | YOLOv8 models, training, and camera inference resources |
| `program/main/` | Main Arduino firmware |
| `program/device/` | Individual motor, encoder, and servo tests |
| `config/` | ROS 2, Nav2, and mapping parameters |
| `launch/` | Simulation, mapping, navigation, and mission launch files |
| `maps/` | Saved occupancy-grid maps |
| `scripts/` | Python ROS 2 nodes and control scripts |
| `urdf/` | Robot and object descriptions |
| `worlds/` | Gazebo simulation environments |

---

## 4. Hardware Components and Connections

### 4.1 Main Components

| No. | Component | Quantity | Function |
|---:|---|---:|---|
| 1 | Raspberry Pi 4 | 1 | Main ROS 2 computer |
| 2 | Arduino Uno | 2 | Main and wheel controllers |
| 3 | LD14 2D LiDAR | 1 | Mapping and obstacle detection |
| 4 | Camera | 1 | Visual object recognition |
| 5 | JGA37 DC gear motor with encoder | 2 | Differential-drive wheels |
| 6 | BTS7960 motor driver | 3 | Two wheel motors and one lift motor |
| 7 | PCA9685 servo driver | 1 | Arm servo control |
| 8 | Servo motors | As required | Robot arm movement |
| 9 | Limit switches | 2 | Upper and lower lift limits |
| 10 | USB-to-serial adapter | As required | Serial communication with hardware |

### 4.2 Arduino 1 (Master) Pin Configuration

Arduino 1 manages the arm servos, lift motor, and communication with Arduino 2.

| Component | Signal | Arduino 1 Pin |
|---|---|---|
| PCA9685 | SDA | A4 |
| PCA9685 | SCL | A5 |
| BTS7960 Lift | EN | 5V |
| BTS7960 Lift | RPWM | D5 |
| BTS7960 Lift | LPWM | D6 |
| Upper limit switch | OUT | D2 |
| Lower limit switch | OUT | D3 |
| Arduino 2 | SDA | A4 (shared I2C bus) |
| Arduino 2 | SCL | A5 (shared I2C bus) |

### 4.3 Arduino 2 (Slave) Pin Configuration

Arduino 2 controls the differential-drive motors and reads encoder feedback.

| Component | Signal | Arduino 2 Pin |
|---|---|---|
| BTS7960 Left Wheel | EN | D5 |
| BTS7960 Left Wheel | RPWM | D4 |
| BTS7960 Left Wheel | LPWM | D6 |
| BTS7960 Right Wheel | EN | D11 |
| BTS7960 Right Wheel | RPWM | D12 |
| BTS7960 Right Wheel | LPWM | D10 |
| Left Encoder | Channel A | D2 (INT0) |
| Left Encoder | Channel B | D7 |
| Right Encoder | Channel A | D3 (INT1) |
| Right Encoder | Channel B | D8 |
| Arduino 1 | SDA | A4 (shared I2C bus) |
| Arduino 1 | SCL | A5 (shared I2C bus) |

### 4.4 Communication Interfaces

| Connection | Interface | Configuration | Purpose |
|---|---|---|---|
| LD14 LiDAR → Raspberry Pi | USB serial / CP2102 | 115200 baud | Laser scan data |
| Camera → Raspberry Pi | Camera interface | Depends on camera hardware | Image acquisition |
| Raspberry Pi → Arduino 1 | USB serial / UART | 115200 baud | Motion and actuator commands |
| Arduino 1 → Arduino 2 | I2C | 100 kHz | Wheel-control commands and feedback |
| Arduino 1 → PCA9685 | I2C | Shared I2C bus | Servo position control |
| Arduino 1 → BTS7960 | PWM / GPIO | D5, D6 | Lift motor control |
| Arduino 2 → BTS7960 | PWM / GPIO | D4, D5, D6, D10, D11, D12 | Wheel motor control |
| Encoders → Arduino 2 | Digital input | D2, D3, D7, D8 | Wheel speed and odometry feedback |

**Electrical safety notes:**

- Connect the grounds of the Raspberry Pi, Arduinos, motor drivers, and power supplies appropriately.
- Do not connect a 5 V Arduino TX signal directly to a Raspberry Pi GPIO RX pin. Use a suitable level shifter or voltage divider when using direct GPIO UART.
- When using a USB-to-serial adapter, verify its voltage levels and wiring before connecting it.
- Do not power the motors directly from the Raspberry Pi.
- Verify the motor driver power supply and current ratings before operating the robot.

---

## 5. Software Requirements

### Hardware

- Raspberry Pi 4, 64-bit Ubuntu 24.04.
- Development computer with Ubuntu 24.04 for simulation.
- LD14 2D LiDAR.
- Camera compatible with the vision application.
- Two Arduino Uno boards.

### Software

| Software | Version / Package |
|---|---|
| Ubuntu | 24.04 LTS |
| ROS 2 | Jazzy |
| Gazebo | Harmonic |
| Python | 3.12 |
| Navigation | `ros-jazzy-navigation2` |
| Nav2 Bringup | `ros-jazzy-nav2-bringup` |
| SLAM | `ros-jazzy-slam-toolbox` |
| Robot description | `ros-jazzy-robot-state-publisher` |
| Serial communication | `python3-serial` |
| Keyboard control | `ros-jazzy-teleop-twist-keyboard` |

Install the main ROS 2 dependencies:

```bash
sudo apt update

sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-nav2-map-server \
  python3-serial
```

On a Raspberry Pi without a local graphical desktop, `ros-jazzy-ros-base` can be used instead of the full desktop installation. RViz can then run on a separate computer.

---

## 6. Installation and Build

### 6.1 Clone the Repository

```bash
cd ~

git clone https://github.com/ks1610/ag.git

cd ~/ag
```

### 6.2 Install Dependencies

```bash
source /opt/ros/jazzy/setup.bash

rosdep init 2>/dev/null || true
rosdep update

rosdep install \
  --from-paths src \
  --ignore-src \
  -r -y
```

### 6.3 Build the Workspace

Remove old build artifacts if they were generated on another computer:

```bash
cd ~/ag

rm -rf build install log

colcon build --symlink-install
```

Source the workspace:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ag/install/setup.bash
```

If the project uses the separate LiDAR driver workspace, source it as well:

```bash
source ~/ros2_ws/install/setup.bash
```

For convenience, add the setup commands to `~/.bashrc`:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
echo "source ~/ag/install/setup.bash" >> ~/.bashrc
```

Open a new terminal after modifying `~/.bashrc`.

### 6.4 Build After Updating Source Files

```bash
cd ~/ag

source /opt/ros/jazzy/setup.bash

colcon build \
  --packages-select fullrobotassem \
  --symlink-install

source ~/ag/install/setup.bash
```

---

## 7. Running the Simulation

All commands below should be executed in terminals where the ROS 2 and project workspaces have been sourced.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ag/install/setup.bash
```

### 7.1 Display the Robot Model

```bash
ros2 launch fullrobotassem display.launch.py
```

Displays the robot model and joint controls in RViz.

### 7.2 Start Gazebo

```bash
ros2 launch fullrobotassem gazebo.launch.py
```

### 7.3 Start Mapping

```bash
ros2 launch fullrobotassem mapping.launch.py
```

Use keyboard teleoperation in another terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 7.4 Autonomous Navigation in Simulation

```bash
ros2 launch fullrobotassem nav2_auto.launch.py
```

### 7.5 Maze Navigation

```bash
ros2 launch fullrobotassem maze_navigation.launch.py
```

### 7.6 Simulation Pick-and-Place

```bash
ros2 launch fullrobotassem pick_and_place.launch.py \
  pick_x:=2.875 \
  pick_y:=0.530 \
  pick_yaw:=2.795
```

To send a pick request:

```bash
python3 ~/ag/src/fullrobotassem/scripts/request_pick.py \
  --qr mmb-6769
```

Check the available launch arguments before running a launch file:

```bash
ros2 launch fullrobotassem gazebo.launch.py --show-args

ros2 launch fullrobotassem pick_and_place.launch.py --show-args
```

---

## 8. Running the Real Robot

The real-robot system uses a two-stage startup architecture.

**Important:** Navigation and hardware drivers are started once and kept running. The autonomous mission is started separately. Do not launch the navigation stack again when starting the pick-and-place mission.

### 8.1 Start Navigation and RViz

**Terminal 1 – Start the real robot system**

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ag/install/setup.bash

ros2 launch fullrobotassem navigation_real.launch.py \
  use_rviz:=true \
  auto_global_localize:=true
```

This launch starts the real-robot navigation system, including:

- LD14 LiDAR driver.
- Robot description and TF publishers.
- `robot_hardware/serial_bridge`.
- Nav2 navigation stack.
- AMCL localization using the saved map.
- RViz visualization.
- Automatic global localization initialization.

Keep this terminal running.

**Wait until localization is stable before starting the mission.** Allow the initial localization procedure to finish and verify that the robot has a valid pose in the map.

Useful checks in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ag/install/setup.bash
```

Check the navigation action:

```bash
ros2 action list | grep navigate_to_pose
```

Check the Nav2 lifecycle state:

```bash
ros2 lifecycle get /bt_navigator
```

Check the AMCL pose:

```bash
ros2 topic echo /amcl_pose --once
```

Check the map-to-robot transform:

```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

### 8.2 Start Autonomous Pick-and-Place

**Terminal 2 – Start the mission**

Only execute this command after Terminal 1 has started successfully and localization is ready.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ag/install/setup.bash

ros2 launch fullrobotassem auto_pick_place.launch.py
```

The mission executes the following sequence:

| Step | Operation | Description |
|---:|---|---|
| 1 | Position 1 | Navigate to the first predefined map coordinate |
| 2 | Forward movement | Move forward by 0.5 m |
| 3 | Pick | Execute the box pickup operation |
| 4 | Position 2 | Navigate to the second predefined map coordinate |
| 5 | Release | Execute the box release operation |
| 6 | Complete | Finish the mission |

Default mission parameters:

| Parameter | Default value |
|---|---:|
| Position 1 X | 0.1529 m |
| Position 1 Y | -0.4181 m |
| Position 1 Yaw | -0.1788 rad |
| Position 2 X | -0.3700 m |
| Position 2 Y | -1.2189 m |
| Position 2 Yaw | 0.0146 rad |
| Forward distance | 0.5 m |
| Forward speed | 0.08 m/s |
| Align yaw | `true` |

The launch file accepts parameter overrides. For example:

```bash
ros2 launch fullrobotassem auto_pick_place.launch.py \
  pos1_x:=0.1529 \
  pos1_y:=-0.4181 \
  pos1_yaw:=-0.1788 \
  pos2_x:=-0.3700 \
  pos2_y:=-1.2189 \
  pos2_yaw:=0.0146 \
  forward_distance:=0.5 \
  drive_speed:=0.08
```

**Architecture note:** `auto_pick_place.launch.py` starts the mission node only. It does not start another LiDAR driver, serial bridge, Nav2 stack, or RViz instance. Navigation remains active after the mission process exits.

### 8.3 Manual Keyboard Control

For manual movement, run:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keyboard layout:

```text
        u    i    o
        j    k    l
        m    ,    .
```

| Key | Function |
|---|---|
| `i` | Move forward |
| `,` | Move backward |
| `j` | Rotate left |
| `l` | Rotate right |
| `k` | Stop |
| `u` / `o` | Forward with rotation |
| `m` / `.` | Backward with rotation |
| `q` / `z` | Increase / decrease overall speed |
| `w` / `x` | Increase / decrease linear speed |
| `e` / `c` | Increase / decrease angular speed |
| `Ctrl+C` | Exit teleoperation |

Do not run keyboard teleoperation and autonomous navigation simultaneously unless a controller-selection or velocity-multiplexing mechanism has been configured.

### 8.4 Mapping and Saving a Map

To start real-robot mapping:

```bash
cd ~/ag

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ag/install/setup.bash

ros2 launch fullrobotassem mapping_all.launch.py
```

After completing the mapping session, save the map:

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/ag/maps/my_map \
  --ros-args -p save_map_timeout:=10.0
```

The resulting map files are:

```text
maps/
├── my_map.pgm
└── my_map.yaml
```

---

## 9. Important ROS 2 Topics

The following topics are important when monitoring the real robot.

| Topic | Message Type | Purpose |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR scan data |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Occupancy grid map |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Estimated robot pose |
| `/odom` | `nav_msgs/msg/Odometry` | Wheel odometry |
| `/tf` | `tf2_msgs/msg/TFMessage` | Coordinate transforms |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Final velocity command to the hardware bridge |
| `/cmd_vel_smoothed` | `geometry_msgs/msg/Twist` | Smoothed velocity command |
| `/joint_states` | `sensor_msgs/msg/JointState` | Robot joint states |
| `/gripper/command` | Hardware command topic | Gripper command |
| `/navigate_to_pose` | Nav2 action | Autonomous navigation goal |

The real-robot velocity path is:

```text
Nav2 Controller
      |
      v
/cmd_vel_smoothed
      |
      v
Collision Monitor
      |
      v
/cmd_vel
      |
      v
serial_bridge
      |
      v
Arduino 1
      |
      v
Arduino 2
      |
      v
Wheel Motor Drivers
```

Monitor velocity commands:

```bash
ros2 topic echo /cmd_vel
```

Monitor odometry:

```bash
ros2 topic echo /odom
```

Monitor LiDAR data:

```bash
ros2 topic hz /scan
```

Check active nodes:

```bash
ros2 node list
```

Check navigation-related nodes:

```bash
ros2 node list | grep -E \
'bt_navigator|controller_server|amcl|serial_bridge|rviz2|pick_place_mission'
```

---

## 10. Troubleshooting

| Problem | Possible cause | Suggested solution |
|---|---|---|
| `Package 'fullrobotassem' not found` | Workspace not sourced or package not built | Source `~/ag/install/setup.bash` and rebuild |
| LiDAR serial connection failed | Wrong serial port or missing permission | Check `/dev/ttyUSB*`, `/dev/serial/by-id/`, and `dialout` |
| No `/scan` messages | LiDAR driver not running | Start the LD14 driver and check its serial port |
| RViz does not show the map | Map server or localization not ready | Check `/map` and Nav2 lifecycle states |
| `map` to `base_footprint` TF unavailable | Localization or TF publisher not active | Check AMCL, odometry, and TF publishers |
| Robot does not move | Serial bridge or Arduino communication issue | Check `/cmd_vel`, serial port, and Arduino power |
| Robot moves in the wrong direction | Motor polarity or direction inversion | Verify motor wiring and bridge direction parameters |
| Mission starts but cannot navigate | Nav2 or AMCL is not ready | Wait for localization and verify `/navigate_to_pose` |
| Mission reports failure near the goal | Navigation result and physical goal tolerance differ | Check robot pose, goal tolerance, and mission logs |
| Duplicate navigation nodes | Navigation launch started more than once | Keep `navigation_real.launch.py` in Terminal 1 and run only `auto_pick_place.launch.py` in Terminal 2 |

### Recommended Startup Checklist

Before running the autonomous mission:

- [ ] Raspberry Pi 4 is powered and connected to the robot hardware.
- [ ] LiDAR is connected and publishing `/scan`.
- [ ] Arduino 1 and Arduino 2 are powered and communicating.
- [ ] `serial_bridge` is running.
- [ ] `/odom` is publishing.
- [ ] Nav2 is active.
- [ ] AMCL has estimated the robot pose.
- [ ] RViz displays the map and robot at the correct location.
- [ ] No other teleoperation node is commanding the robot.
- [ ] The mission coordinates have been checked against the current map.

---

## Project Repository

GitHub: https://github.com/ks1610/ag

**Main platform:** Raspberry Pi 4 + ROS 2 Jazzy  
**Simulation:** Gazebo Harmonic  
**Navigation:** Nav2 + AMCL  
**Perception:** YOLOv8 + Camera  
**Low-level control:** Arduino 1 + Arduino 2  
**Mobile base:** Differential-drive wheels with encoder feedback
