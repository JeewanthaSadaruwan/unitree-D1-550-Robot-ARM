# Unitree D1-550 Robot ARM

<div align="center">

![Unitree D1-550 Robot Arm](arm.jpg)

*Unitree D1-550 6-DOF Robotic Arm - Complete Control & Simulation Framework*

[![ROS2](https://img.shields.io/badge/ROS2-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![C++](https://img.shields.io/badge/C++-17-orange.svg)](https://en.cppreference.com/)
[![Python](https://img.shields.io/badge/Python-3.8+-green.svg)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

</div>

## 📋 Table of Contents

- [Overview](#overview)
- [Robot Specifications](#robot-specifications)
- [Project Structure](#project-structure)
- [Features](#features)
- [Quick Start](#quick-start)
- [Components](#components)
- [Hardware Setup](#hardware-setup)
- [Simulation](#simulation)
- [Real Robot Control](#real-robot-control)
- [Camera Integration](#camera-integration)
- [Documentation](#documentation)
- [Troubleshooting](#troubleshooting)
- [Contributing](#contributing)

## 🤖 Overview

This repository provides a complete software framework for controlling and simulating the **Unitree D1-550** 6-axis robotic arm. The project includes:

- **ROS2 Integration**: Full URDF models and launch files for RViz visualization
- **Pick & Place Operations**: Trajectory planning and execution for manipulation tasks
- **Real-time Control**: DDS-based communication with hardware via Unitree SDK
- **Camera Vision**: USB camera integration for visual feedback
- **Simulation Environment**: Test and develop without physical hardware

<div align="center">

![Robot with Dog](armwithdog.jpeg)

*The D1-550 arm in action*

</div>

## 🔧 Robot Specifications

The Unitree D1-550 is a 6-DOF (Degrees of Freedom) collaborative robotic arm designed for precision manipulation tasks.

### Official Resources

**📚 Unitree Documentation Center**: [宇树科技 文档中心](https://support.unitree.com/home/en/developer/D1Arm_services)

**Available Downloads:**
- **Gripper Version**: [Download](https://oss-global-cdn.unitree.com/static/90b2525be5d84531ab9814f48b2f86a7.zip) - With controllable 2-finger gripper
- **Grip-free Version**: [Download](https://oss-global-cdn.unitree.com/static/02c95ece8e354143b874a3c963241467.zip) - Fixed end effector for simulation
- **STEP Model**: [Simplified Model](https://support.unitree.com/home/en/developer/D1Arm_services) - CAD files
- **D1-550 STEP**: [D1-550 STEP](https://support.unitree.com/home/en/developer/D1Arm_services) - Complete mechanical design
- **D1-550 URDF**: [D1-550 URDF](https://support.unitree.com/home/en/developer/D1Arm_services) - Robot description files
- **Open Source Files**: [D1-550 gripper open source files](https://support.unitree.com/home/en/developer/D1Arm_services) - Gripper design files

### Joint Configuration

![Joint Angles](D1-Ang.jpg)

*Motor rotation angles and ranges for each joint*

**Joint Details:**
- **Joint 1 (Base)**: ±180° - Base rotation
- **Joint 2 (Shoulder)**: ±135° - Shoulder pitch
- **Joint 3 (Elbow)**: ±150° - Elbow pitch
- **Joint 4 (Wrist Roll)**: ±180° - Wrist rotation
- **Joint 5 (Wrist Pitch)**: ±135° - Wrist pitch
- **Joint 6 (Wrist Yaw)**: ±180° - End effector rotation

**Additional Features:**
- **Gripper**: 2-finger parallel gripper with position control
- **Reach**: ~550mm working radius
- **Payload**: Up to 3kg
- **Repeatability**: ±0.05mm
- **Communication**: CycloneDDS protocol

## 📁 Project Structure

```
unitree-D1-550-Robot-ARM/
├── 📷 camera/                      # Camera integration scripts
│   ├── identify_camera.py          # Detect connected cameras
│   ├── test_camera.py              # Camera testing utility
│   └── README.md                   # Camera documentation
│
├── 🤖 d1_550_description/          # ROS2 robot description
│   ├── urdf/                       # Robot models (URDF/Xacro)
│   ├── meshes/                     # 3D mesh files
│   ├── launch/                     # ROS2 launch files
│   ├── config/                     # Joint configurations
│   └── README.md                   # ROS2 setup guide
│
├── 🔌 d1_sdk/                      # Unitree SDK integration
│   ├── src/examples/               # SDK example programs
│   │   ├── arm_zero_control.cpp    # Reset to zero position
│   │   ├── joint_angle_control.cpp # Single joint control
│   │   ├── multiple_joint_angle_control.cpp
│   │   └── get_arm_joint_angle.cpp # Read current positions
│   ├── setup_network.sh            # Network configuration
│   └── run_with_dds.sh            # DDS environment setup
│
└── 🎯 pick_and_place/              # Manipulation applications
    ├── simulation/                 # RViz simulation
    │   ├── pick_place_simulation.py
    │   ├── inverse_kinematics_demo.py
    │   ├── demo_movement.py
    │   └── run_simulation.sh       # Quick launch script
    │
    └── implementation/             # Real hardware control
        ├── pick_and_place.cpp      # Main implementation
        ├── pap_with_trajectory_planning.cpp
        ├── test_single_move.cpp
        └── build/                  # Compiled executables
```

## ✨ Features

### 🎮 Simulation Environment
- **RViz2 Integration**: Real-time 3D visualization
- **Joint State Publisher GUI**: Interactive joint control sliders
- **TF Frame Visualization**: Coordinate frame debugging
- **Environment Markers**: Virtual objects for pick-and-place

### 🎯 Motion Control
- **Forward Kinematics**: Direct joint angle control
- **Inverse Kinematics**: Target position reaching
- **Trajectory Planning**: Smooth interpolated motion (cubic ease-in-out)
- **Multi-joint Coordination**: Synchronized movement
- **Collision Avoidance**: Safe path planning

### 🤝 Hardware Interface
- **DDS Communication**: Low-latency real-time control
- **Joint Angle Reading**: Current position feedback
- **Servo Enable/Disable**: Safety control
- **Zero Position Calibration**: Homing functionality
- **Damping Control**: Compliance settings

### 📷 Vision System
- **USB Camera Support**: OpenCV integration
- **Auto-detection**: Find available cameras
- **Live Preview**: Real-time video feed
- **Snapshot Capture**: Image acquisition

## 🚀 Quick Start

### Prerequisites

**System Requirements:**
- Ubuntu 22.04 LTS
- ROS2 Humble
- Python 3.8+
- C++17 compiler (GCC 9+)

**Install Dependencies:**

```bash
# ROS2 Humble (if not already installed)
sudo apt update
sudo apt install ros-humble-desktop

# Additional ROS2 packages
sudo apt install ros-humble-joint-state-publisher-gui \
                 ros-humble-xacro \
                 ros-humble-robot-state-publisher

# Python packages
pip install opencv-python numpy

# Build tools
sudo apt install cmake build-essential
```

### 1️⃣ Simulation (Start Here!)

Perfect for testing algorithms without hardware:

```bash
# Launch RViz with robot model
cd pick_and_place/simulation/
./run_simulation.sh
```

This opens RViz with:
- Full robot visualization
- Joint control sliders
- Coordinate frames
- Environment markers

**Run Pick & Place Demo:**

```bash
# In a new terminal
cd pick_and_place/simulation/
python3 pick_place_simulation.py
```

### 2️⃣ Real Robot Control

Connect to the physical D1-550 arm:

```bash
# Setup network (first time only)
cd d1_sdk/
./setup_network.sh

# Build control programs
cd ../pick_and_place/implementation/
mkdir -p build && cd build
cmake ..
make

# Run pick and place
./pick_and_place
```

### 3️⃣ Camera Testing

```bash
cd camera/
python3 test_camera.py

# Press 's' to save snapshots
# Press 'q' to quit
```

## 🧩 Components

### D1 SDK Examples

Located in `d1_sdk/src/examples/`:

| Program | Description |
|---------|-------------|
| `arm_zero_control` | Reset all joints to zero position |
| `joint_angle_control` | Control single joint to target angle |
| `multiple_joint_angle_control` | Control all joints simultaneously |
| `get_arm_joint_angle` | Read current joint positions |
| `joint_enable_control` | Enable/disable servo motors |

**Example Usage:**

```bash
cd d1_sdk/src/examples/
# Compile
g++ -o arm_zero_control arm_zero_control.cpp -I../../include -L../../lib -ld1_sdk

# Run
./arm_zero_control
```

### Pick & Place Implementation

Two versions available:

1. **Simulation** (`pick_and_place/simulation/`):
   - ROS2-based visualization
   - Joint state publishing
   - No hardware required

2. **Hardware** (`pick_and_place/implementation/`):
   - Direct DDS communication
   - Real-time trajectory execution
   - Sensor feedback integration

## 🔌 Hardware Setup

### Network Configuration

The D1-550 communicates via Ethernet using CycloneDDS:

1. **Connect**: Ethernet cable from PC to robot controller
2. **Configure**: Static IP address
   ```bash
   cd d1_sdk/
   ./setup_network.sh
   # Follow prompts to set IP (typically 192.168.123.100)
   ```

3. **Test Connection**:
   ```bash
   ./run_with_dds.sh
   cd src/examples/build/
   ./get_arm_joint_angle
   ```

### Power On Sequence

1. Connect power supply (24V DC)
2. Turn on controller power switch
3. Wait for boot (LED indicator: solid green)
4. Enable motors via software
5. Perform zero calibration

## 🎮 Simulation

### RViz Controls

**Interactive Joint Control:**
- Launch with `./run_simulation.sh`
- Use GUI sliders to move each joint
- Monitor in real-time 3D visualization

**Python API:**

```python
import rclpy
from sensor_msgs.msg import JointState

# Publish joint commands
joint_state = JointState()
joint_state.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
joint_state.position = [0.0, -0.5, 1.0, 0.0, 0.5, 0.0]  # radians
```

### Demo Scripts

| Script | Functionality |
|--------|---------------|
| `pick_place_simulation.py` | Complete pick-and-place cycle |
| `demo_movement.py` | Predefined motion patterns |
| `inverse_kinematics_demo.py` | IK solver testing |
| `environment_publisher.py` | Virtual object placement |

## 🎛️ Real Robot Control

### Basic Motion Example

```cpp
#include "unitree/d1/d1_sdk.hpp"

int main() {
    // Initialize connection
    unitree::d1::ArmControl arm;
    arm.Connect();
    
    // Move to position
    std::vector<double> target_angles = {0.0, -0.5, 1.0, 0.0, 0.5, 0.0};
    arm.SetJointAngles(target_angles, 2.0);  // 2 seconds duration
    
    // Wait for completion
    arm.WaitForMotion();
    
    return 0;
}
```

### Safety Features

- **Emergency Stop**: Software e-stop command
- **Joint Limits**: Automatic position clamping
- **Velocity Limits**: Maximum speed constraints
- **Timeout Protection**: Auto-disable on communication loss

## 📷 Camera Integration

USB camera support for vision-guided manipulation:

**Available Scripts:**
- `identify_camera.py`: List all connected cameras
- `identify_usb_camera.py`: Detailed USB camera info
- `test_camera.py`: Live preview and capture

**Integration Example:**

```python
import cv2

# Open camera
cap = cv2.VideoCapture(0)

# Capture frame
ret, frame = cap.read()

# Process with your vision algorithm
# ... object detection, pose estimation, etc.

cap.release()
```

## 📚 Documentation

Each component has detailed documentation:

- [**Camera Setup**](camera/README.md) - Vision system configuration
- [**ROS2 Description**](d1_550_description/README.md) - URDF and launch files
- [**Pick & Place**](pick_and_place/README.md) - Manipulation workflows
- [**Implementation Guide**](pick_and_place/implementation/README.md) - Hardware control

## 🐛 Troubleshooting

### Common Issues

**Robot not responding:**
```bash
# Check network connection
ping 192.168.123.161  # Default robot IP

# Verify DDS environment
echo $CYCLONEDDS_URI
```

**RViz not showing robot:**
```bash
# Source ROS2 workspace
cd ~/ros2_ws
source install/setup.bash

# Rebuild if necessary
colcon build --packages-select d1_550_description --symlink-install
```

**Camera not detected:**
```bash
# List video devices
ls -l /dev/video*

# Check permissions
sudo usermod -a -G video $USER
# Log out and back in
```

### Getting Help

1. Check component-specific README files
2. Review error messages carefully
3. Ensure all dependencies are installed
4. Verify hardware connections

## 🤝 Contributing

Contributions welcome! Areas for improvement:

- Additional motion primitives
- Advanced vision algorithms
- MoveIt integration
- Force/torque control
- Multi-arm coordination

## 📄 License

This project is provided as-is for educational and research purposes.

## 🙏 Acknowledgments

- **Unitree Robotics** for the D1-550 platform and SDK
- **ROS2 Community** for the robotics framework
- **Open Source Contributors** for various libraries and tools

---

<div align="center">

**Built with ❤️ for robotics research and education**

*For questions and support, please open an issue on GitHub*

</div>