# Omni Robot: 4-wheel Mecanum mobile robot

**MTE 431 Mobile Robots**, E-JUST, Dept. of Mechatronics and Robotics Engineering. Fall 2026, Dr. Haitham El-Hussieny.

An omnidirectional mobile robot with 4 Mecanum wheels, controlled from ROS 2 (Python) over a serial link to a
microcontroller. It is also the **base platform for our multi-robot graduation project** (multi-robot navigation, then RL),
so every part is designed to run several robots at once.

> **Deadline: 30 December 2026**, with an oral demonstration.

---

## 1. What the brief requires (graded)

1. Full kinematic analysis of the chosen wheel configuration.
2. URDF of the robot for simulation and control in ROS 2.
3. A control system that sends motor commands to the microcontroller over serial.
4. Control logic in **ROS 2 + Python** using **pyserial**, with a **`geometry_msgs/Twist`** as the input on the computer side.
5. Deliverables: a working robot, a report (kinematics, design choices, software and challenges, testing and calibration),
   a ROS 2 package with the URDF and control scripts, and a demo (forward, backward, rotation, etc.).
6. Optional sensors (encoders, IMU) earn **+5 bonus**.

Grading: kinematic analysis, mechanical robustness, control reliability, documentation, oral demo.

### Where we depart from the brief (approved by the instructor)

The brief says *laptop → USB cable → Arduino Uno*. We use **Raspberry Pi (on the robot) → UART → STM32F401**, with the
joystick on a laptop over Wi-Fi.

- **Why:** an Uno can't handle 4 quadrature encoders + 4 motors + an IMU (pins and interrupts), and a tethered laptop
  can't scale to several robots.
- **How we still meet the brief:** the Pi plays the role of the "PC": a ROS 2 Python node takes a `Twist` and talks to the
  microcontroller with pyserial. The serial protocol doesn't depend on the board, so switching to USB (`/dev/ttyACM0`) or
  an Uno needs no Python changes.
---

## 2. Hardware

| Part | Role |
|---|---|
| Laptop (Ubuntu 24.04, ROS 2 Jazzy) | Joystick (`joy` + `teleop_twist_joy`), RViz. SLAM and Nav2 run here first |
| Raspberry Pi (Ubuntu 24.04, ROS 2 Jazzy) | On-robot computer: bridge node, `twist_mux`, later the LiDAR driver |
| STM32F401 (Black Pill) | Real-time layer: PID per wheel (~200 Hz), quadrature encoders, watchdog, IMU later |
| 4× DC gear motors with encoders + drivers (e.g. TB6612, 3.3 V logic OK) | Actuation |
| 4× Mecanum wheels (X roller layout) | Omnidirectional motion |
| Battery; **separate 5 V / 5 A buck converter for the Pi**, common ground | Power (motor current spikes otherwise brown out the Pi) |
| Physical e-stop switch on the battery line | Safety |
| Later: IMU (BNO055 suggested) on STM32 I2C; 2D LiDAR (RPLIDAR A1/C1 or LD19) on Pi USB | Stage 2–3 sensors |

### STM32 peripheral plan (to confirm against the Black Pill pinout)

| Function | Peripheral |
|---|---|
| Encoders FL, FR, RL, RR | TIM1, TIM2 (32-bit), TIM3, TIM4 in encoder mode (TIM5 spare) |
| Motor PWM ×4 (~20 kHz) | TIM9 CH1/CH2, TIM10, TIM11; direction pins on GPIO |
| Link to the Pi | USART6, DMA RX and TX, 115200 baud |
| IMU (stage 2) | I2C1 |

5 V encoder signals need 5 V-tolerant (FT) pins or level shifting (the STM32 is 3.3 V).

---

## 3. System architecture

```mermaid
flowchart TB
    subgraph LAPTOP["Laptop: ROS 2 Jazzy"]
        GP([Gamepad]) --> JOY[joy_node]
        JOY --> TTJ[teleop_twist_joy<br/>deadman button]
        RVIZ[RViz]
        NAV["Nav2 / SLAM<br/>(later stages)"]
    end

    subgraph PI["Raspberry Pi on the robot: ROS 2 Jazzy"]
        MUX["twist_mux<br/>joystick 100 · nav 10 · e-stop lock 255"]
        BR["omni_base_bridge (Python)<br/>Mecanum inverse kinematics<br/>scale to wheel limit · pyserial"]
        ODOM["odometry<br/>forward kinematics → odom + TF"]
        LIDAR["LiDAR driver<br/>(stage 3)"]
    end

    subgraph STM["STM32F401: real time"]
        PID["PID per wheel ~200 Hz"]
        ENC["4× quadrature encoders"]
        WD["command watchdog 200 ms"]
        IMU["IMU (stage 2)"]
    end

    MOT["4× motor drivers + DC motors<br/>Mecanum wheels"]

    TTJ -- "robot1/cmd_vel_joy (Wi-Fi, DDS)" --> MUX
    NAV -- "robot1/cmd_vel_nav" --> MUX
    MUX -- "robot1/cmd_vel (Twist)" --> BR
    BR -- "UART 115200 · CMD_WHEEL_VEL 50 Hz" --> PID
    PID --> MOT
    ENC -- "FEEDBACK 100 Hz" --> ODOM
    ODOM -- "robot1/odom, TF odom→base_link" --> RVIZ
    LIDAR -.-> NAV
```

### Data path

```
Gamepad → Laptop: joy_node → teleop_twist_joy → robot1/cmd_vel_joy
            │ Wi-Fi (same ROS_DOMAIN_ID and RMW; dedicated router preferred;
            │        Fast DDS discovery server if multicast is blocked)
            ▼
Pi:  twist_mux (joystick priority 100, nav 10, e-stop lock 255) → robot1/cmd_vel
     → omni_base_bridge: Mecanum IK → scale to wheel limit → pyserial
            │ UART 115200, framed packets + CRC16
            ▼
STM32: PID per wheel, encoders → FEEDBACK packets back to the Pi
            ▼
Pi bridge: encoder ticks → forward kinematics → robot1/odom + TF odom → base_link
```

### Conventions

- **Frames (REP 105):** `map → odom → base_link → {wheels, imu_link, laser_link}`
- **Units and axes (REP 103):** SI units; x forward, y left, z up.
- **Multi-robot from day one:** everything runs in a namespace (`robot1/`), topic names are relative, and frame names are
  parameters, so adding a second robot is only a launch argument.
- **No micro-ROS:** a plain serial protocol + pyserial is simpler and meets the brief.
- Both machines use the same `ROS_DOMAIN_ID` (e.g. 31) and the same RMW implementation.

### Safety layers

Never remove or weaken one of these without a hardware test.

1. **Deadman button** in `teleop_twist_joy`: the robot only moves while it is held.
2. **Bridge timeout:** the bridge sends zero wheel speeds if `cmd_vel` is older than 0.5 s.
3. **STM32 watchdog:** motors go to zero if no **CRC-valid** command arrives for 200 ms.
4. **Physical e-stop** on the battery line.
5. **Joystick has top priority** over autonomy in `twist_mux`.

---

## 4. Pi ⇄ STM32 serial protocol (v1)

Frame: `AA 55 | TYPE | LEN | PAYLOAD (little endian) | CRC16-CCITT-FALSE (LE) over TYPE+LEN+PAYLOAD`

| Type | Name | Direction | Payload |
|---|---|---|---|
| 0x01 | HELLO | Pi → STM | u8 version |
| 0x02 | HELLO_ACK | STM → Pi | u8 version |
| 0x10 | CMD_WHEEL_VEL | Pi → STM | 4× f32 rad/s (FL, FR, RL, RR) |
| 0x11 | CMD_STOP | Pi → STM | none |
| 0x20 | FEEDBACK | STM → Pi | u32 t_ms, 4× i32 ticks, 4× f32 measured rad/s |
| 0x21 | IMU | STM → Pi | stage 2, TBD |
| 0x7F | STATUS | STM → Pi | u8 flags (bit 0: stopped, bit 1: command timeout), u16 crc_errors |

Rules:
- **The STM32 stays silent until HELLO.** Otherwise UART traffic interrupts U-Boot while the Pi boots Ubuntu.
- If no valid frame arrives for 1 s, the STM32 goes silent again and needs a new HELLO (the Pi may be rebooting).
- HELLO stops the motors. The STM32 always answers with its own version, but drives only if the versions match.
- After CMD_STOP, speed commands are ignored until a new HELLO. After a 200 ms command timeout, the next valid speed
  command drives again.
- STATUS is sent once a second.
- Commands at 50 Hz (zeros included); feedback at 100 Hz.
- Frames with a bad CRC are dropped and counted, and never reset the watchdog.
- The Python and C implementations must stay **byte-identical**. Any change bumps the version and updates both together.

Pi UART setup: disable the serial console (remove `console=serial0,...` from `/boot/firmware/cmdline.txt`), set
`enable_uart=1`, and on a Pi 4 add `dtoverlay=disable-bt` to get the PL011 UART. Use short twisted wires and a common ground.

---

## 5. Kinematics (Mecanum, X roller layout)

Wheel order FL, FR, RL, RR. `r` = wheel radius, `lx` = half the wheelbase, `ly` = half the track, `k = lx + ly`.

**Inverse** (body twist → wheel speeds):
```
ω_FL = (vx − vy − k·ωz) / r        ω_FR = (vx + vy + k·ωz) / r
ω_RL = (vx + vy − k·ωz) / r        ω_RR = (vx − vy + k·ωz) / r
```

**Forward** (wheel speeds → body twist, used for odometry):
```
vx = r/4      · ( ω_FL + ω_FR + ω_RL + ω_RR)
vy = r/4      · (−ω_FL + ω_FR + ω_RL − ω_RR)
ωz = r/(4k)   · (−ω_FL + ω_FR − ω_RL + ω_RR)
```

- When a command exceeds the wheel speed limit, all four wheel speeds are scaled by the same factor, so the direction of
  motion is kept.
- If the robot strafes the wrong way and barely rotates, the rollers are in the O layout. Fix the hardware: swap the left
  and right wheels at the front, and do the same at the back. Don't try to fix it in software: in the O layout the
  rotation term becomes `lx − ly` instead of `lx + ly`, so the robot has little or no turning power.

Rollers in the X layout, **seen from above**. The slashes are the rollers on top of each wheel, and they point toward the
robot's centre:

```
          front (x)
      FL             FR
     [\\]-----------[//]
       |             |
(y)    |      +      |
left   |             |
     [//]-----------[\\]
      RL             RR
```

The rollers touching the ground slant the opposite way, so always check from above.

---

## 6. Roadmap

| # | Stage | Pass test | Target |
|---|---|---|---|
| 1 | **Joystick teleoperation** | Smooth motion in all directions; the watchdogs stop the robot on Wi-Fi or joystick loss | **Course, by ~20 Dec** |
| 2 | **Odometry:** encoders + IMU + EKF (`robot_localization`) | A 2 m square driven by joystick closes within a few cm and degrees | **Course, +5 bonus** |
| 3 | Mapping by joystick (`slam_toolbox` + LiDAR) | A clean, closed, saved map | Course stretch / grad project |
| 4 | Autonomous navigation (Nav2, holonomic controller MPPI or DWB; goals and waypoints from RViz) | Reaches goals; joystick override works | Grad project |
| 5 | Full autonomy (SLAM + Nav2 together, then frontier exploration) | Maps an unknown area on its own | Grad project |
| 6 | Multi-robot | 2+ robots coordinating or sharing a map | Grad project |

Alongside every stage:
- a URDF + Gazebo simulation with LiDAR and IMU, so software is developed before the hardware is ready;
- the joystick stays the top-priority override;
- namespaces everywhere;
- SLAM and Nav2 run on the laptop first and move to the Pi later.

**Priority rule:** the graded course requirements (stages 1–2, kinematics, URDF, report) come before anything else.
Don't let SLAM work put the demo at risk.

## 7. Planned repository layout

```
ros/omni_base/         ament_python: kinematics, serial protocol, bridge node, tests
ros/omni_description/  URDF (xacro), display launch
ros/omni_bringup/      launch files (Pi base, laptop teleop), YAML config
firmware/stm32/        STM32 application, protocol implementation, host tests
docs/                  architecture, serial protocol spec, design decisions (ADRs)
```

The repo is cloned into a ROS 2 workspace: `<ws>/src/omni-robot`, then `colcon build` from `<ws>`.

## 8. Team and workflow

| Member | Role |
|---|---|
| _TBD_ | Embedded / firmware |
| _TBD_ | ROS 2 software |
| _TBD_ | Mechanical / electrical |
| _TBD_ | Simulation, report |

- Branches: `<type>/<issue#>-<name>` (e.g. `feat/12-encoder-driver`); commits follow Conventional Commits.
- Work goes through pull requests into `main`, with a review.
- Record a `ros2 bag` in hardware tests. Tag a release when a stage passes (`v0.1-teleop`, `v0.2-odometry`, ...).
