# SHYENA – Autonomous UAV for Precision Payload Delivery

### SAE India AeroTHON 2026 | Team Aviate | Micro Category (<2 kg)

SHYENA is an autonomous Unmanned Aerial Vehicle (UAV) developed for SAE India AeroTHON 2026. The project focuses on autonomous navigation, computer vision, dynamic path planning, obstacle avoidance, and precision payload delivery.

The UAV was designed for both manual and autonomous flight operations. Its autonomous mission architecture follows an **offboard computing approach**, where a laptop processes visual and navigation data, plans the mission, and communicates with the flight controller through MAVLink.

The team successfully developed and tested the complete hardware and software system, completing the competition mission through autonomous navigation, QR-based target identification, precision payload release, and return to the takeoff point.

Beyond the competition, the underlying technology has potential applications in rapid delivery of medical supplies, emergency equipment, and essential payloads to disaster-prone, inaccessible, or infrastructure-limited areas.

---

## Project Highlights

- Successfully completed the autonomous competition mission.
- Designed and tested a UAV in the under-2-kg category.
- Integrated an offboard autonomous mission architecture with ArduPilot.
- Implemented YOLO-based object detection and QR identification.
- Developed QR perspective correction and verification using a Spatial Transformer Network (STN).
- Implemented LiDAR-based corridor navigation and obstacle avoidance.
- Developed dynamic Boustrophedon path planning for area coverage.
- Integrated visual alignment for precision QR-based payload delivery.
- Designed a custom servo-operated pulley mechanism for payload release.
- Integrated simulation and hardware operation into the final mission software.
- Validated mission execution through simulation-first testing followed by hardware testing.

---

## 1. Competition Mission

The mission was based on an autonomous payload-delivery problem statement. The UAV was required to identify a designated QR code, navigate through a structured environment, avoid restricted regions, deliver its payload at the correct location, and safely return to the takeoff point.

### Mission Sequence

**1. Autonomous Takeoff**

The UAV initiates the takeoff sequence and begins the autonomous mission.

**2. Initial QR Scanning**

The vision system scans and identifies the initial QR code required for mission progression.

**3. Corridor Navigation**

The UAV navigates through the designated corridor using its navigation and sensing systems.

**4. Target Search and Red-Zone Avoidance**

The UAV searches for the matched QR code while detecting and avoiding the restricted red zone.

**5. Precision QR Alignment**

After identifying the correct target, the vision system estimates its position and guides the UAV towards accurate alignment.

**6. Payload Delivery**

Once the UAV is correctly aligned with the matched QR target, the custom servo-operated pulley mechanism releases the payload.

**7. Return Corridor Navigation**

After successful payload delivery, the UAV navigates back through the return corridor, accounting for obstacles along the route.

**8. Return to Takeoff Point**

The UAV completes the return journey and reaches the takeoff point.

### Mission Achievement

**The complete autonomous mission was successfully accomplished during SAE India AeroTHON 2026.**

The UAV successfully identified the matched QR target, achieved the required alignment, released the payload using the custom mechanism, and completed the return journey.

---

## 2. Hardware Architecture

The UAV was developed in the micro-category weight class, with a total weight below 2 kg.

The architecture uses an offboard computing approach, separating flight stabilization and control from computationally intensive autonomy tasks.

### Hardware Components

| Component | Hardware | Function |
|---|---|---|
| Flight Controller | Cube Orange+ (Pixhawk) | Flight stabilization, control, and sensor integration |
| Ground Control / Controller | SIYI MK32 | Manual control, telemetry monitoring, and ground control |
| Camera | SIYI A8 Mini | Aerial video capture for visual processing |
| Offboard Computer | Laptop | Image processing, mission planning, navigation, and autonomy |
| Gimbal Control | SIYI Python SDK | Camera gimbal control and orientation management |
| Payload Release | Custom servo-operated pulley mechanism | Controlled payload release at the target |

### Offboard Computing Architecture

The laptop acts as the central processing unit for the autonomous mission.

It receives camera and telemetry data, processes visual information, executes navigation and path-planning algorithms, and sends appropriate flight commands to the Cube Orange+ flight controller through MAVLink.

The SIYI MK32 provides manual control and ground control station functionality.

**Architecture Overview**

```text
                 SIYI MK32
              Controller / GCS
                     |
                     |
              Cube Orange+
              Flight Controller
                     |
                  MAVLink
                     |
              Offboard Laptop
                     |
        +------------+-------------+
        |            |             |
    Computer      Navigation    Path Planning
      Vision        Stack          Stack
        |            |             |
    SIYI A8 Mini   LiDAR Data   Geofence / Survey
      Camera                    Waypoints
        |            |             |
        +------------+-------------+
                     |
              Mission Executive
                     |
        +------------+-------------+
        |                          |
    Flight Commands          Payload Release
                                   |
                            Custom Servo
                            Pulley Mechanism
```

---

## 3. Software Architecture and Implementation

The autonomy software was developed in Python and organized into independent modules responsible for mission execution, computer vision, navigation, and path planning.

The final mission software integrates both simulation and hardware connectivity. The operating mode can be selected through a simulation/hardware configuration switch, allowing the same mission architecture to be tested in simulation before being deployed on the physical UAV.

### 3.1 Autonomous Mission Executive

The mission executive is the central controller of the autonomous system.

It coordinates the different software modules and manages the sequence of mission operations.

Major responsibilities include:

- MAVLink communication and telemetry management.
- Mission initialization and execution.
- Geofence synchronization and validation.
- Coordination between vision and navigation modules.
- Autonomous takeoff and mission progression.
- QR-based target identification and delivery.
- Return navigation and landing.

### 3.2 Computer Vision and Image Processing

The vision system processes the live camera feed to identify mission-specific visual targets and provide alignment information.

**YOLO-based Object Detection**

- Detects relevant visual objects and mission markers.
- Supports target identification during autonomous navigation.
- Provides visual information to the mission executive.

**QR Code Detection and Verification**

- Identifies QR codes from the camera feed.
- Uses a custom Spatial Transformer Network (STN) to correct perspective distortion.
- Improves QR verification under different viewing angles.
- Supports matching the designated delivery target.

**Visual Alignment**

- Uses image processing to estimate the UAV's alignment relative to visual targets.
- Implements banner detection and yaw-error estimation.
- Supports accurate approach and alignment before payload release.

**Restricted-Zone Detection**

- Uses visual information to identify the red restricted zone.
- Integrates detection results into the mission's navigation and avoidance logic.

### 3.3 OpenCV and FFmpeg Camera Integration

The SIYI A8 Mini camera provides the video feed required for real-time visual processing.

To make the camera stream compatible with the OpenCV processing pipeline, OpenCV was built with **FFmpeg support**.

The camera feed was received through RTSP, allowing OpenCV to access and process the video stream for real-time computer vision operations.

This integration enabled the vision pipeline to use the live camera feed for YOLO inference, QR detection, target identification, and visual alignment.

A threaded video-streaming implementation was also used to manage continuous frame acquisition and processing.

### 3.4 LiDAR-Based Navigation

The LiDAR navigation module is responsible for corridor navigation and obstacle response.

Its major functions include:

- Processing LiDAR measurements across multiple directional sectors.
- Maintaining corridor positioning using wall-distance information.
- Detecting obstacles in the UAV's path.
- Implementing obstacle response and navigation adjustments.
- Identifying corridor exit conditions using wall-loss detection.

### 3.5 Dynamic Path Planning

A geofence-aware Boustrophedon planner was developed for systematic area coverage.

The planner:

- Converts geographic coordinates into local navigation coordinates.
- Generates survey waypoints within the defined geofence.
- Applies an inward safety margin to the geofence boundary.
- Generates forward and reverse survey paths.
- Supports structured area coverage.

### 3.6 MAVLink Communication and Gimbal Control

MAVLink is used for communication between the offboard autonomy software and the Cube Orange+ flight controller.

The communication architecture supports telemetry reception and flight-command transmission.

The SIYI Python SDK was integrated for camera gimbal control, allowing the vision system to work with the required camera orientation.

UDP communication parameters were configured according to the selected simulation or hardware testing setup.

---

## 4. Simulation and Hardware Validation

A simulation-first development approach was followed throughout the project.

Before conducting hardware tests, mission operations and software changes were tested using **ArduPilot Software-In-The-Loop (SITL)**.

This helped validate mission logic and navigation behaviour before transferring the changes to the physical UAV.

### Simulation Testing

- Used ArduPilot SITL for software-in-the-loop testing.
- Tested autonomous mission logic before hardware deployment.
- Validated MAVLink communication and mission progression.
- Tested vision and navigation integration.
- Configured UDP communication ports according to the simulation setup.

### Hardware Testing

After simulation testing, the corresponding software changes were deployed and tested on the physical UAV.

- Integrated the Cube Orange+ flight controller with the offboard laptop.
- Established MAVLink communication with the hardware.
- Integrated the SIYI A8 Mini camera feed with OpenCV.
- Tested gimbal control using the SIYI Python SDK.
- Tested vision, navigation, and mission-execution modules.
- Verified the custom servo-operated payload release mechanism.
- Conducted individual subsystem tests before integrated mission execution.

The `Hardware_test/` directory contains multiple test scripts used to verify individual hardware components and subsystems before proceeding to the final autonomous mission.

The repository contains the final integrated mission code rather than all raw experimental and intermediate testing scripts.

### Competition Validation

The final system was successfully tested in the competition environment, where the UAV completed the autonomous payload-delivery mission.

This demonstrated the integration of computer vision, navigation, path planning, flight control, and payload-release mechanisms into a functional autonomous UAV system.

---

## 5. Repository Structure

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
│   ├── stn_quad.py
│   └── [Model files - distributed separately]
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
├── assets/
│   ├── hardware/
│   ├── simulation/
│   └── competition/
│
├── .gitignore
└── README.md
```

### Core Python Files

| File | Description |
|---|---|
| `connect.py` | UDP-based MAVLink communication bridge and telemetry forwarding. |
| `advanced_mission_executive.py` | Main autonomous mission controller. |
| `advanced_vision_module.py` | Camera streaming, YOLO inference, QR verification, banner detection, and visual alignment. |
| `bous_dynamic_planner.py` | Geofence-aware Boustrophedon path planning. |
| `lidar_navigator.py` | LiDAR-based corridor navigation and obstacle response. |
| `stn_quad.py` | QuadSTN model and perspective transformation utilities. |
| `Hardware_test/` | Individual hardware and subsystem testing scripts. |

---

## 6. Technology Stack

| Category | Technologies |
|---|---|
| Programming Language | Python |
| Flight Controller | Cube Orange+ / ArduPilot |
| Communication | MAVLink, UDP |
| Ground Control | SIYI MK32 |
| Camera | SIYI A8 Mini |
| Simulation | ArduPilot SITL, Gazebo Sim |
| Computer Vision | OpenCV |
| Video Processing | FFmpeg, RTSP |
| Object Detection | YOLO, Ultralytics |
| Deep Learning | PyTorch |
| GPU Inference | NVIDIA CUDA, TensorRT |
| QR Processing | Spatial Transformer Network |
| Navigation | LiDAR-based corridor navigation |
| Path Planning | Boustrophedon coverage planning |
| Gimbal Control | SIYI Python SDK |
| Payload Mechanism | Custom servo-operated pulley |

---

## 7. Potential Real-World Applications

Although SHYENA was developed and validated for SAE India AeroTHON 2026, its underlying autonomous delivery architecture has applications beyond competition environments.

### Medical Supply Delivery

Autonomous transportation of essential medical supplies such as:
- First-aid kits.
- Emergency medicines.
- Medical samples.
- Small emergency equipment.

### Disaster Relief Operations

In disaster-prone or infrastructure-damaged areas, autonomous UAVs could support the delivery of essential supplies where conventional transportation is difficult or delayed.

### Remote and Inaccessible Locations

The system's combination of autonomous navigation, visual target identification, and precision payload release could be adapted for delivery operations in locations with limited accessibility.

**Potential direction:** Further development and validation would be required for real-world medical and disaster-response deployment, including payload, reliability, regulatory, and operational safety requirements.

---

## 8. Project Photographs and Demonstration

Photographs from hardware testing, development, and the final competition can be added below.

### Hardware Development and Testing

![SHYENA hardware testing](assets/hardware/hardware_testing.jpg)

### Simulation and Development

![SHYENA simulation](assets/simulation/simulation.jpg)

### Final Competition

![SHYENA at SAE AeroTHON 2026](assets/competition/final_competition.jpg)

*Replace the example image paths with the actual photographs added to the repository.*

---

## 9. Team and Contribution

**Team:** Aviate  
**Competition:** SAE India AeroTHON 2026  
**Category:** Micro UAV (<2 kg)

### Autonomous Mission Development

My primary responsibility was leading the autonomous mission development.

My contributions included:

- Designing and integrating the offboard autonomous mission architecture.
- Developing the mission execution and MAVLink communication stack.
- Integrating the camera feed with OpenCV using FFmpeg support.
- Implementing YOLO-based object detection and QR identification.
- Developing STN-based QR perspective correction and verification.
- Implementing visual alignment and restricted-zone detection.
- Developing LiDAR-based corridor navigation and obstacle response.
- Implementing dynamic Boustrophedon path planning.
- Integrating SIYI gimbal control through its Python SDK.
- Integrating simulation and hardware connectivity into the final mission software.
- Testing mission updates in ArduPilot SITL before deploying them on the physical UAV.
- Integrating and validating the autonomous payload-delivery sequence.

The autonomous mission stack was developed as part of the collaborative work of Team Aviate.

---

## 10. Acknowledgement

Developed as part of **Team Aviate** for SAE India AeroTHON 2026.

The project represents the integration of UAV systems, embedded flight control, computer vision, autonomous navigation, and offboard computing to achieve a successful autonomous payload-delivery mission.
