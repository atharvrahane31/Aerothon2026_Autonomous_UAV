# SHYENA — Autonomous UAV Mission System

### SAE India AeroTHON 2026 | Team Aviate | Micro Category

An autonomous Unmanned Aerial Vehicle (UAV) mission system developed for SAE India AeroTHON 2026. The project integrates computer vision, LiDAR-based navigation, dynamic path planning, and MAVLink communication to perform structured autonomous operations.

The system is designed around an ArduPilot-based UAV architecture, combining onboard sensing, vision-based target detection, geofence-aware navigation, and autonomous mission execution.

---

## Project Overview

**SHYENA** is an autonomous UAV developed to execute a multi-stage mission involving visual target identification, corridor navigation, area surveying, payload delivery, and return-to-home operations.

The software architecture is divided into independent modules for mission execution, computer vision, LiDAR navigation, and dynamic path planning. These modules communicate through a Python-based autonomy stack integrated with the flight controller using MAVLink.

### Key Capabilities

- **Autonomous Mission Execution:** Sequential execution of mission stages through MAVLink.
- **Computer Vision:** YOLO-based object detection and QR-code identification.
- **QR Code Verification:** Spatial Transformer Network (STN)-based QR perspective correction and verification.
- **Visual Alignment:** Banner detection and yaw correction using image processing.
- **LiDAR Navigation:** Corridor following, wall-distance monitoring, and obstacle avoidance.
- **Dynamic Path Planning:** Geofence-aware Boustrophedon survey path generation.
- **Payload Delivery:** Visual target centering and payload-drop mission stage.
- **Return-to-Home:** Automated return and landing sequence.

---

## System Architecture

The software follows a modular architecture:

| Module | Responsibility |
|---|---|
| Flight Controller | UAV stabilization, attitude control, and flight execution |
| MAVLink Communication | Command and telemetry exchange |
| Mission Executive | Coordinates and executes the autonomous mission |
| Vision Module | Object detection, QR verification, and visual alignment |
| LiDAR Navigator | Corridor navigation and obstacle avoidance |
| Dynamic Planner | Geofence-aware survey waypoint generation |
| STN Module | QR perspective correction and geometric transformation |
| Hardware Test Suite | Individual subsystem testing and verification |

### Software Architecture Flow

```text
                 Ground Control Station
                          |
                     MAVLink
                          |
                   Flight Controller
                          |
                    UAV Autonomy
                          |
                 Mission Executive
                          |
          +---------------+---------------+
          |               |               |
     Vision Module   LiDAR Navigator   Dynamic Planner
          |               |               |
     YOLO / STN       LiDAR Data      Survey Waypoints
          |               |               |
          +---------------+---------------+
                          |
                 Mission Execution
                          |
       Navigation / Survey / Payload / RTL
```

---

## Autonomous Mission Workflow

The mission executive coordinates the following operational stages:

1. **System Initialization:** Establishes MAVLink communication and initializes the autonomy modules.
2. **Telemetry and Geofence Setup:** Collects UAV telemetry and synchronizes geofence information.
3. **Autonomous Takeoff:** Initiates the takeoff sequence.
4. **QR Code Enrollment:** Detects and verifies the initial QR target.
5. **Entrance Alignment:** Uses visual banner detection to align the UAV with the entrance.
6. **Corridor Navigation:** Uses LiDAR measurements to maintain corridor navigation and respond to obstacles.
7. **Area Survey:** Generates and executes forward and reverse Boustrophedon survey paths.
8. **Target Identification:** Detects and centers the designated QR target.
9. **Payload Delivery:** Executes the payload-drop mission stage.
10. **Exit Alignment:** Uses visual detection to align with the exit banner.
11. **Return Navigation:** Navigates through the return corridor.
12. **Return and Landing:** Executes the return-to-home and landing sequence.

An emergency `q` command is provided in the mission executive for initiating RTL.

*Note: The above describes the implemented mission sequence and intended operational workflow. Individual stages require validation in the target simulation or hardware environment.*

---

## Repository Structure

```text
Aerothon2026_Autonomous_UAV/
│
├── connect.py
│
├── Mission/
│   ├── advanced_mission_executive.py
│   ├── advanced_vision_module.py
│   ├── bous_dynamic_planner.py
│   ├── lidar_navigator.py
│   └── stn_quad.py
│
├── Hardware_test/
│   ├── hardware_test.py
│   ├── TEST00.py
│   ├── TEST01.py
│   ├── TEST02.py
│   ├── TEST03.py
│   ├── TEST04.py
│   ├── TEST04_img.py
│   ├── TEST05.py
│   ├── TEST06.py
│   ├── TEST07.py
│   ├── TEST08.py
│   ├── TEST09.py
│   ├── TEST10.py
│   ├── TEST11.py
│   └── TEST12.py
│
├── .gitignore
└── README.md
```

### Core Module Description

| File | Description |
|---|---|
| `connect.py` | Establishes UDP-based MAVLink communication and telemetry forwarding. |
| `advanced_mission_executive.py` | Main mission controller responsible for coordinating autonomous mission stages. |
| `advanced_vision_module.py` | Handles video streaming, YOLO inference, QR verification, banner detection, and visual alignment. |
| `bous_dynamic_planner.py` | Generates geofence-aware Boustrophedon survey waypoints. |
| `lidar_navigator.py` | Implements LiDAR-based corridor navigation, wall following, and obstacle response. |
| `stn_quad.py` | Implements the QuadSTN network and perspective transformation utilities for QR processing. |
| `Hardware_test/` | Contains individual scripts for subsystem testing and hardware verification. |

---

## Technologies Used

| Category | Technologies |
|---|---|
| Programming Language | Python |
| Flight Control | ArduPilot |
| Communication Protocol | MAVLink |
| UAV Simulation | Gazebo Sim, ArduPilot SITL |
| Computer Vision | OpenCV |
| Object Detection | YOLO, Ultralytics |
| Deep Learning | PyTorch |
| QR Processing | Spatial Transformer Network (STN) |
| Navigation | LiDAR-based corridor navigation |
| Path Planning | Boustrophedon coverage planning |
| Video Streaming | FFmpeg, RTSP |
| GPU Inference | NVIDIA CUDA, TensorRT |

---

## Development Environment

The primary development and testing environment includes:

| Component | Configuration |
|---|---|
| Operating System | Ubuntu 22.04.5 LTS |
| Python | 3.10.12 |
| GPU | NVIDIA GeForce GTX 1650 (4 GB) |
| PyTorch | 2.7.1+cu118 |
| CUDA Runtime | 11.8 |
| TensorRT | 10.16.1.11 |
| Ultralytics | 8.4.51 |
| OpenCV | 5.0.0.93 |
| Gazebo Sim | 8.x |
| Flight Stack | ArduPilot SITL |

Versions above describe the development environment and are not necessarily interchangeable with other systems. In particular, TensorRT engine compatibility depends on the GPU and software environment.

---

## Installation and Setup

### 1. Clone the Repository

```bash
git clone https://github.com/atharvrahane31/Aerothon2026_Autonomous_UAV.git
cd Aerothon2026_Autonomous_UAV
```

### 2. Create a Python Virtual Environment

```bash
python3 -m venv venv
source venv/bin/activate
```

### 3. Install Python Dependencies

Install the required libraries according to your environment:

```bash
pip install pymavlink numpy opencv-python ultralytics torch
```

**Important:** GPU inference requires a compatible PyTorch CUDA installation. TensorRT and the required inference engine must also be configured separately. The above command is a basic starting point, not a complete reproduction of the original development environment.

### 4. Configure Simulation

The project uses ArduPilot SITL with Gazebo Sim for simulation and mission development.

The simulation environment requires:
- ArduPilot SITL
- Gazebo Sim
- ArduPilot Gazebo integration
- Compatible vehicle and world configuration files

An example Gazebo launch command used during development:

```bash
gz sim -v4 -r new_aero.sdf
```

An example ArduPilot SITL launch command:

```bash
sim_vehicle.py -v ArduCopter -f gazebo-iris \
--model JSON --map --console \
-A "--defaults /home/atharv/ardupilot_gazebo/config/gazebo-iris-gimbal.parm"
```

Replace local file paths and configuration files with the corresponding paths in your environment.

---

## Running the Mission

The mission executive uses local Python modules from the `Mission` directory. Run it from that directory to ensure the local imports resolve correctly.

```bash
cd Mission
python3 advanced_mission_executive.py
```

For hardware operation, `connect.py` provides the UDP communication and telemetry-forwarding component. Configure the relevant endpoints and start the communication bridge before launching the mission stack.

**Safety:** Do not run autonomous flight commands on a real UAV without proper hardware checks, a controlled test environment, an emergency recovery procedure, and authorization.

---

## Model Files

The project uses trained and optimized model files for computer vision:

- `qr_stn.pt` — PyTorch model for QR perspective correction and verification.
- `vaishnavi_yolov26.engine` — TensorRT inference engine for object detection.

These binary files are excluded from the normal Git repository because of their size and environment-specific compatibility requirements.

To reproduce the vision pipeline, the corresponding model files must be obtained separately and placed in the `Mission/` directory.

---

## Current Development Status

The project has progressed through software architecture development, simulation integration, and subsystem implementation.

| Component | Development Status |
|---|---|
| Mission Executive | Implemented |
| MAVLink Communication | Implemented |
| YOLO Vision Pipeline | Implemented |
| QR Verification using STN | Implemented |
| Visual Banner Alignment | Implemented |
| LiDAR Corridor Navigation | Implemented |
| Boustrophedon Path Planner | Implemented |
| Gazebo and ArduPilot SITL Integration | Developed |
| Complete Autonomous Mission | Under validation |
| Hardware Integration and Testing | Subject to further validation |

---

## Team

**Team Aviate**  
SAE India AeroTHON 2026

Developed as part of the Micro Category Unmanned Aerial Systems competition.

---

## Future Improvements

- Improve QR detection reliability under varying perspectives and lighting conditions.
- Improve obstacle avoidance and corridor navigation robustness.
- Validate the complete autonomous mission in simulation.
- Perform integrated hardware testing and flight validation.
- Improve mission monitoring, fault handling, and recovery mechanisms.
- Optimize computer vision inference for real-time operation.

---

## Acknowledgements

Developed for **SAE India AeroTHON 2026** as part of Team Aviate.

This repository documents the software architecture, implementation, and development of the SHYENA autonomous UAV mission system.
