# Athena Documentation

This repository contains the documentation for the Athena project, covering its setup, codebase, and development workflow. It provides a high-level overview of the system, the components it uses, and the development and deployment process.

![Branching model](images/athena-smaller.jpg)

For more detailed documentation, see the Notion workspace. The data and scripts used to create the figures in this document are in the repository [athena-data-analysis](https://github.com/Autonomous-System-ZHAW/athena-data-analysis).

## Contents

- [Vehicle Parameters](#vehicle-parameters)
- [Branching Model](#branching-model)
- [High-Level Stack Overview](#high-level-stack-overview)
- [Software Stack Overview](#software-stack-overview)
- [Simulation Stack Overview](#simulation-stack-overview)
- [Hardware Overview](#hardware-overview)


## Vehicle Parameters

### Geometry

| Parameter   | Symbol | Value | Unit |
|:------------|:------:|------:|:-----|
| Wheelbase   | $L$    | 0.26  | m    |
| Track width | $b$    | 0.17  | m    |

### Steering

| Parameter                  | Right  | Center | Left  | Unit |
|:---------------------------|-------:|-------:|------:|:-----|
| Servo value                | 0.27   | 0.50   | 0.73  | –    |
| Mechanical steering angle  | −0.26  | 0      | 0.26  | rad  |
| Software limit (clipped)   | −0.25  | 0      | 0.25  | rad  |

Steering-to-servo gain: **0.86** (same for both sides)

$$
\text{servo} = 0.5 + 0.86 \cdot \delta, \qquad |\delta| \le 0.25\ \text{rad}
$$

> **Note:** The software limit of ±0.25 rad keeps the steering slightly below the mechanical limit of ±0.26 rad.

### Drive

| Parameter                        |   Value | Unit            | Note |
|:---------------------------------|--------:|:----------------|:-----|
| Speed-to-ERPM gain               |  3791.0 | ERPM/(m/s)      | Configured value; measured ratio is ~3930 (open point), see Fig. 5 |
| Speed-to-ERPM offset             |     0.0 | ERPM            | |
| Minimum velocity                 |    0.37 | m/s             | VESC open-loop limit `foc_openloop_rpm` = 1400 ERPM; 1400 / 3791 = 0.37 m/s |
| Servo gain (VESC config)         |    0.86 | servo units/rad | Command → servo: s = 0.86 · δ_cmd |
| Max. steering angle              |    0.25 | rad             | Clipping in the VESC config |
| Steering gain, left (measured)   |   0.728 | servo units/rad | Servo → wheel angle, fit from servo test, see Fig. 1 |
| Steering gain, right (measured)  |   0.755 | servo units/rad | Servo → wheel angle, fit from servo test (0.757), see Fig. 1 |
| Steering backlash, left          |   0.020 | servo units     | Fit on servo test gives 0.026; tuned to 0.020 for the sim, see Fig. 1 |
| Steering backlash, right         |   0.023 | servo units     | Measured, see Fig. 1 |
| Servo rest position              | −0.0045 | servo units     | From driving straight (cmd 0): real car curves right with κ ≈ −0.022 1/m → δ ≈ −0.006 rad → −0.006 · 0.755 (measured right gain, not the config gain 0.86) = −0.0045. Static servo test at servo 0.5 gives −0.0107 (−0.0142 rad), see Fig. 1 |
| Steering dead time (sim)         |    0.04 | s               | Added in the sim on top of Isaac's own delay, see Fig. 4 |
| Speed dead time (sim)            |    0.05 | s               | Added in the sim on top of Isaac's own delay, see Fig. 4 |

s = servo command − 0.5 (deflection from centre), δ = steering angle of the wheel. The config gain 0.86 converts a *commanded* angle into a servo value; the measured gains 0.728 / 0.755 relate a servo deflection to the *actual* wheel angle. Values that describe the wheel (backlash, rest position) are therefore converted with the measured gains.

#### Back EMF and minimum velocity

When the motor spins, its magnets move past the stator coils and induce a voltage in them: the back electromotive force (back EMF). It works against the supply voltage and grows linearly with motor speed. Without Hall sensors, the VESC's sensorless FOC uses this voltage to estimate the rotor position. At low speed the back EMF is too small to measure reliably, so below `foc_openloop_rpm` = 1400 ERPM the VESC drives the motor open loop, without knowing the rotor position. With the gain of 3791 ERPM/(m/s) this corresponds to about 0.37 m/s.

#### Steering characteristic

The VESC converts the commanded steering angle into a servo value with a single gain (0.86). The measured characteristic of the wheel is different: each side has its own gain, and around the centre there is backlash where the servo moves but the wheel does not. The sim models this with the measured values. The angle test (validation) and the sim with the steering model lie on the same characteristic; the dashed line shows what the VESC configuration assumes.

![Fig. 1: Steering characteristic](images/fig1_steering_characteristic.png)

#### Ackermann steering in the sim

The steering model in the sim actuator node outputs the steering angle δ of a virtual centre wheel. From it, the node computes the angles of the two front wheels with Ackermann geometry and sends them directly to the wheel joints (Fig. 2): both front wheels point at the same turning centre on the rear axle line, so the inner wheel steers more than the outer wheel.

R = L / tan δ,  δ_left = atan(L / (R − b/2)),  δ_right = atan(L / (R + b/2)),  with L = 0.258 m and b = 0.17 m (values in the actuator node).

The Isaac Ackermann Controller is bypassed for steering, because it sets the wheel angles to 0 for very small steering angles. It therefore cannot reproduce the rest position (δ ≈ −0.006 rad), and the sim would drive straight while the real car pulls right (Fig. 3).

![Fig. 2: Ackermann geometry](images/fig5_ackermann_geometry.png)

#### Validation: driven curvature

Constant steering commands at ~1 m/s, 3 runs each, curvature κ from Vicon (real) and the sim pose (sim, steering model with Ackermann geometry, see Fig. 2). The sim matches the real car within about 0.6° steering angle; it mostly steers 3–5 % less. When driving straight (cmd 0), the real car pulls right with κ ≈ −0.022 1/m; the sim reproduces this through the rest position (κ ≈ −0.020 1/m).

| cmd [rad] | κ real [1/m] | κ sim [1/m] | Difference as steering angle |
|----------:|-------------:|------------:|-----------------------------:|
|     −0.25 |       −1.008 |      −1.014 |                       ≈ 0.1° |
|     −0.20 |       −0.811 |      −0.775 |                       ≈ 0.5° |
|     −0.15 |       −0.568 |      −0.541 |                       ≈ 0.4° |
|     −0.10 |       −0.308 |      −0.321 |                       ≈ 0.2° |
|      0.00 |       −0.022 |      −0.020 |                      ≈ 0.03° |
|     +0.10 |       +0.359 |      +0.325 |                       ≈ 0.5° |
|     +0.15 |       +0.572 |      +0.551 |                       ≈ 0.3° |
|     +0.20 |       +0.831 |      +0.790 |                       ≈ 0.6° |
|     +0.25 |       +1.068 |      +1.035 |                       ≈ 0.5° |

Steering angle δ = atan(L · κ) with wheelbase L = 0.26 m.

![Fig. 3: Straight driving (cmd 0): the real car pulls right; the sim reproduces this only with the rest position](images/fig4_straight_driving.png)

#### Dead times

#### Not yet finished!
The real car responds about 85 ms after a step command, for steering and for speed (median of the step tests). Isaac alone responds faster (steering 47 ms, speed 9 ms). The actuator model adds 0.04 s to steering and 0.05 s to speed; with it, the sim reaches 86 ms for steering and 61 ms for speed. Steering matches; speed still responds about 25 ms earlier than the real car (open point).

![Fig. 4: Dead times](fig2_dead_times.png)

#### Speed-to-ERPM gain

The configured gain follows from the drivetrain:

| Step | Value | Source |
|:--|--:|:--|
| Wheel circumference | π · 0.065 m = 0.2042 m | wheel diameter 65 mm |
| Wheel speed at 1 m/s | 60 / 0.2042 = 293.8 rpm | |
| Gear ratio | 38/13 · 64/29 = 6.451 | two gear stages |
| Motor speed at 1 m/s | 293.8 · 6.451 = 1895 rpm | |
| Electrical speed (2 pole pairs) | 1895 · 2 = 3791 ERPM | 3791 configured |


Measured driving straight at steady 0.6 and 0.9 m/s (speed step tests, VESC ERPM vs. Vicon in the steady 0.65 s before each step, 6 windows), the gain is 3778 ± 33 ERPM/(m/s). This confirms the configured 3791 (−0.4 %).

| Run | Step at | Speed level [m/s] | Gain [ERPM/(m/s)] |
|:--|--:|--:|--:|
| speed 01 | 5.5 s | 0.9 | 3787 |
| speed 01 | 7.5 s | 0.6 | 3799 |
| speed 02 | 5.5 s | 0.9 | 3775 |
| speed 02 | 7.5 s | 0.6 | 3779 |
| speed 03 | 5.5 s | 0.9 | 3718 |
| speed 03 | 7.5 s | 0.6 | 3813 |
| **mean ± std** | | | **3778 ± 33** |

Windows directly after starting (step at 3.5 s) are excluded because the speed is still overshooting there.


$$
\text{ERPM} = 3791.0 \cdot v
$$

**Example:** Command a speed of 1 m/s:

```bash
ros2 topic pub -r 20 /commands/motor/speed std_msgs/msg/Float64 "{data: 3791.0}"
```

### Frequency

| Component | Topic / Source | Rate | Note |
|:----------|:---------------|-----:|:-----|
| Lidar | `/scan` | 10 Hz | |
| VESC state polling | `/sensors/core` | tbd | Set in driver |
| VESC IMU | `/sensors/imu` | tbd | Set in driver |
| Odometry | `/odom` | tbd | Follows `/sensors/core` |
| Drive commands | `/ackermann_cmd` | tbd | Rate of the controller / planner |
| Steering command | `/commands/servo/position` | tbd | To be measured |
| Motor command | `/commands/motor/speed` | tbd | To be measured |
| Vicon tracking | Vicon system | tbd | - |
| Simulation physics step | Simulator | tbd | - |


## Branching Model

The branching model is straightforward and consists of three types of branches:

- **main**: contains the code that is currently deployed.
- **dev**: the integration branch, where features are tested and evaluated before being merged into `main`.
- **feature branches**: where individual features are developed and tested before being merged into `dev`.

The diagram below illustrates this workflow:

![Branching model](images/branching-model.png)


# High-Level Stack Overview

The stack consists of two main repositories:

- **athena-race-stack** runs on the real car
- **athena-simulation-isaac-sim** is used to develop new algorithms and test them in simulation

Neither is a ROS package itself. Both define their environment (containers, setup scripts) and pull the required packages via `vcs import`. The shared autonomy packages are listed in a common `athena.repos` (hosted in `athena_autonomous_racing`); each main repo adds its own platform-specific `.repos` file (e.g. drivers for the car, simulation bridge for Isaac Sim).

### Launch structure

- **athena_autonomous_racing** is platform-agnostic. It launches only the autonomy
  modules (localization, perception, planning, control), each via the module's own
  launch file and default parameters.
- **Platform bringup packages** (`athena_car_bringup`, `athena_sim_bringup`) start the
  platform-specific parts (hardware drivers or simulation interface), include the
  autonomy launch file and pass a platform-specific parameter override file.

This works because both platforms follow the same interface contract: identical
topic names, message types and TF frames, regardless of whether data comes from
real sensors or the simulation.

### Development vs. deployment on the car

- **Development:** The workspace is mounted from the host into the container.
  Code and parameter changes persist and can be committed and pushed directly.
- **Deployment:** The image contains all packages at pinned versions
  (frozen via `vcs export --exact`). Nothing is changed at runtime, so every race
  run is reproducible.


![Branching model](images/high-level-stack-overview.png)

# Software Stack Overview

## Interfaces
### VESC Controller Interface


#### vesc_driver_node (package `vesc_driver`)

| Topic | Message Type | Direction | Description |
|---|---|---|---|
| `/commands/motor/speed` | `std_msgs/Float64` | sub | Target motor speed in ERPM (limited to ±23250) |
| `/commands/servo/position` | `std_msgs/Float64` | sub | Target servo position, 0..1 (limited to 0.27–0.73) |
| `/commands/motor/current` | `std_msgs/Float64` | sub | Target motor current in A (0–100) |
| `/commands/motor/brake` | `std_msgs/Float64` | sub | Brake current |
| `/commands/motor/duty_cycle` | `std_msgs/Float64` | sub | Duty cycle (limited to 0 in config, i.e. disabled) |
| `/commands/motor/position` | `std_msgs/Float64` | sub | Motor position (limited to 0 in config, i.e. disabled) |
| `/sensors/core` | `vesc_msgs/VescStateStamped` | pub | VESC telemetry: speed, current, voltage, temperature, tachometer, etc. |
| `/sensors/servo_position_command` | `std_msgs/Float64` | pub | Last commanded servo position (the VESC gives no real servo feedback) |
| `/sensors/imu` | `vesc_msgs/VescImuStamped` | pub | VESC IMU (roll/pitch/yaw, acceleration, angular velocity) |
| `/sensors/imu/raw` | `sensor_msgs/Imu` | pub | Same IMU data as a standard ROS message |

#### ackermann_to_vesc_node (package `vesc_ackermann`)

| Topic | Message Type | Direction | Description |
|---|---|---|---|
| `/ackermann_cmd` | `ackermann_msgs/AckermannDriveStamped` | sub | Drive command: speed in m/s, steering angle in rad |
| `/commands/motor/speed` | `std_msgs/Float64` | pub | Computed target speed in ERPM |
| `/commands/servo/position` | `std_msgs/Float64` | pub | Computed servo position 0..1 |

#### vesc_to_odom_node (package `vesc_ackermann`)

| Topic | Message Type | Direction | Description |
|---|---|---|---|
| `/sensors/core` | `vesc_msgs/VescStateStamped` | sub | Motor speed for velocity estimation |
| `/sensors/servo_position_command` | `std_msgs/Float64` | sub | Servo position for yaw rate (only if `use_servo_cmd_to_calc_angular_velocity: true`) |
| `/odom` | `nav_msgs/Odometry` | pub | Odometry, frame `odom` → `base_link` |
| `/tf` | `tf2_msgs/TFMessage` | pub | Transform `odom` → `base_link` (only if `publish_tf: true`) |

**Notes:**
- Left and right steering use separate gains (`steering_angle_to_servo_gain_left/right`), both currently set to 0.86.

## Components
Todo: Add a diagram of the software stack and describe the components.


# Simulation Stack Overview

Todo: Add a diagram of the simulation stack and describe the components.

# Hardware Overview 

![Hardware overview](images/hardware-layout-background.png)

### Radio-controlled (RC) Car aka Chassis

The vehicle platform selected for this project is the Absima ATC 3.4 V2, which includes a radio control system and is delivered in a ready-to-race (RTR) configuration. The vehicle is equipped with two motors: a brushless motor for propulsion and a servo motor for steering.
The brushless motor has a 3,300 KV rating and a 540-size design. It provides propulsion to all four wheels, making the vehicle an all-wheel-drive platform.
The vehicle uses mechanically implemented Ackermann steering and features an open differential on both the front and rear axles. There is no center differential between the front and rear axles. As a result, the wheels on each axle can rotate at different speeds, while the front and rear axles remain mechanically connected.
For operation, the vehicle requires a 7.4 V lithium-polymer (LiPo) battery with a capacity of 4,000 mAh. The battery consists of two cells connected in series (2S). To enable continuous operation without interrupting the development and testing process, a second battery was purchased so that one battery can be used while the other is being charged.

### Raspberry Pi
The Raspberry Pi 5 is the main onboard computer used for autonomous driving operations in this project. It is a compact single-board computer that provides the processing power required to run the vehicle's software and process sensor data.
The Raspberry Pi 5 has an average power consumption of approximately 12 W, 16 GB of RAM, and a processor clock speed of up to 2.4 GHz.
For interfacing with other hardware components, it provides a 40-pin GPIO header, including 26 GPIO pins, as well as four USB ports.

### LiDAR
The STL-19P LiDAR sensor from LDROBOT, also available as the D500 from Waveshare, is used for distance measurement and environmental perception on the vehicle.
The sensor has a maximum detection range of 12 meters and operates at a scanning frequency of 6–13 Hz. Its ranging frequency is 5,000 Hz. It uses Time-of-Flight (ToF) technology to determine distances by measuring the time required for a laser pulse to travel to an object and return to the sensor.
Communication with the LiDAR is handled via a Universal Asynchronous Receiver/Transmitter (UART) interface. An additional adapter allows the sensor to be connected directly to the Raspberry Pi via USB, providing a simple plug-and-play setup.

### 25W DC-DC Step-Down Converter
To provide a reliable mobile power supply for the Raspberry Pi, the vehicle is equipped with a 7.4 V lithium-polymer (LiPo) battery with a capacity of 4,000 mAh.
Since the Raspberry Pi requires a stable 5 V input voltage, a DC-DC step-down converter is used to reduce the battery voltage to the required level. The converter regulates the output voltage and provides a consistent power supply to the Raspberry Pi, helping to prevent voltage fluctuations that could affect the stability of the system.

### VESC Controller
To control the vehicle's actuators, such as the brushless motor and the steering servo, a VESC controller is used. The vehicle is equipped with a modified version of the VESC® 6 MKVI Speed Controller from Trampa. The VESC is powered directly by the 7.4 V lithium-polymer (LiPo) battery.
The brushless motor is connected directly to the VESC through the three motor phase wires (A=yellow, B=blue, and C=red). The steering servo is connected to the VESC via the PPM interface.
The Raspberry Pi communicates with the VESC via Micro-USB and sends the required control commands. The VESC then processes these commands and controls the connected actuators accordingly. This allows the Raspberry Pi to control the vehicle without directly handling the low-level motor control.

### Camera (optional)
For the camera system, either a Raspberry Pi Camera Module 3 or an FPV camera from an old racing drone can be used. At the current stage of the project, neither camera has been integrated into the system yet.
