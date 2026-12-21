# DC Motor Mathematical Modelling & Robotic Arm Simulation

A ROS 2 and Gazebo-based robotic arm simulation integrating a DC motor mathematical model, PI speed control, anti-windup, joint-limit protection, and a real-time web dashboard.

## Project Overview

This project demonstrates the integration of DC motor mathematical modelling with a simulated robotic arm.

A custom Python-based motor model calculates armature current, back EMF, electromagnetic torque, and friction. The resulting motor effort is applied to the shoulder pitch joint through a ROS 2 effort controller.

Gazebo simulates the robotic arm's physical joint dynamics, while a web dashboard provides real-time monitoring, target-speed control, and experimental data recording.

## Project Objectives

- Develop a mathematical model of a DC motor.
- Simulate the electrical behaviour of the motor.
- Implement a PI speed controller.
- Apply voltage saturation and anti-windup protection.
- Implement mechanical joint-limit protection.
- Integrate the motor model with a robotic arm in Gazebo.
- Monitor motor behaviour through a live dashboard.
- Record experimental telemetry for analysis.

## System Architecture

The system consists of six main components:

1. **DC Motor Model:** Calculates armature current, back EMF, motor torque, and friction.
2. **PI Speed Controller:** Regulates motor speed using proportional and integral control.
3. **Anti-Windup Mechanism:** Prevents excessive integral accumulation during saturation and joint-limit conditions.
4. **Gazebo Simulation:** Simulates the robotic arm and its joint dynamics.
5. **ROS 2 Controllers:** Handle joint-state feedback, effort commands, and position commands.
6. **Web Dashboard:** Displays telemetry and supports target-speed adjustment and CSV recording.

## Mathematical Modelling

### 1. Electrical Model

The armature voltage equation is:

\[
V = L\frac{di}{dt} + Ri + K_e\omega
\]

Rearranging:

\[
\frac{di}{dt} = \frac{V-Ri-K_e\omega}{L}
\]

Where:

- \(V\) = Applied armature voltage (V)
- \(L\) = Armature inductance (H)
- \(R\) = Armature resistance (Ω)
- \(i\) = Armature current (A)
- \(K_e\) = Back EMF constant (V·s/rad)
- \(\omega\) = Angular velocity (rad/s)

The current is numerically updated using the simulation time difference.

### 2. Back EMF

The back electromotive force is:

\[
E_b = K_e\omega
\]

### 3. Electromagnetic Torque

The motor torque is:

\[
T_e = K_t i
\]

Where \(K_t\) is the motor torque constant.

### 4. Friction and Net Torque

Viscous friction:

\[
T_v = b\omega
\]

Coulomb friction is approximated using:

\[
T_c^{*} = T_c\tanh\left(\frac{\omega}{0.05}\right)
\]

The resulting net torque is:

\[
T_{net}=T_e-T_v-T_c^{*}-T_L
\]

Where \(T_L\) represents the external load torque.

The calculated effort is limited before being applied to the shoulder joint. Gazebo handles the resulting physical joint dynamics using the inertial properties defined in the URDF.

### 5. PI Speed Controller

The speed error is:

\[
e(t)=\omega_{ref}-\omega_{actual}
\]

The controller output is:

\[
V_{raw}=K_p e(t)+K_i\int e(t)\,dt
\]

The applied voltage is constrained to:

\[
-12 \leq V \leq 12
\]

### 6. Anti-Windup

The controller incorporates anti-windup logic to prevent excessive integral accumulation when:

- The applied voltage reaches its saturation limit.
- The shoulder joint reaches its mechanical limits.
- The commanded effort cannot move the joint further in the requested direction.

The integral term is bounded to maintain stable controller behaviour.

### 7. Joint-Limit Protection

The shoulder pitch joint has the following angular limits:

\[
-1.5708 \leq \theta \leq +1.5708\text{ rad}
\]

A soft-limit margin of 0.07 rad is used to prevent the controller from continuously driving the joint towards its hard limits.

The controller monitors upper and lower limit conditions and prevents effort from pushing further into a limit.

## Motor Parameters

| Parameter | Value |
|---|---:|
| Armature resistance (R) | 2 Ω |
| Armature inductance (L) | 0.05 H |
| Torque constant (Kt) | 0.1 Nm/A |
| Back EMF constant (Ke) | 0.1 V·s/rad |
| Viscous friction (b) | 0.02 Nm·s/rad |
| Coulomb friction (Tc) | 0.01 Nm |
| Maximum voltage | ±12 V |
| Maximum applied effort | ±10 Nm |
| PI proportional gain (Kp) | 3.0 |
| PI integral gain (Ki) | 6.0 |
| Shoulder joint limits | ±1.5708 rad |
| Soft-limit margin | 0.07 rad |

## Simulation Configuration

| Component | Configuration |
|---|---|
| Operating system | Ubuntu 24.04 |
| ROS 2 | Jazzy |
| Simulator | Gazebo Harmonic |
| Gazebo physics step | 0.001 s |
| Motor model timer | 0.005 s (200 Hz) |
| Controller manager update rate | 100 Hz |
| Dashboard port | 8090 |
| Gravity | 0 m/s² |

The Gazebo world uses zero gravity to isolate the motor-control experiment.

## Dashboard

The project includes a web dashboard connected to ROS 2 through HTTP and Server-Sent Events (SSE).

Dashboard capabilities include:

- Live motor telemetry.
- Target-speed adjustment.
- Motor voltage and current monitoring.
- Back EMF and torque monitoring.
- Joint position and velocity monitoring.
- Joint-limit status.
- Applied effort monitoring.
- CSV experiment recording and downloading.

The dashboard is served on port `8090`.

## Project Structure

```text
dc_motor_robotic_arm/
│
├── config/
│   └── controllers.yaml
│
├── dc_motor_arm/
│   ├── __init__.py
│   ├── dc_motor_model.py
│   ├── keyboard_arm_control.py
│   └── dashboard_node.py
│
├── launch/
│   └── arm_sim.launch.py
│
├── results/
│   ├── exp1_no_load_20261204_104426.csv
│   ├── exp1_no_load_20261208_063255.csv
│   └── verify_phase2_20261204_015107.csv
│
├── urdf/
│   └── robotic_arm.urdf
│
├── worlds/
│   └── motor_lab.sdf
│
├── web/
│   ├── index.html
│   ├── style.css
│   └── app.js
│
├── resource/
├── test/
├── package.xml
├── setup.cfg
├── setup.py
├── .gitignore
└── README.md
```

## Installation and Execution

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- ROS-Gazebo integration packages
- `gz_ros2_control`
- ROS 2 controller packages

### 1. Create a ROS 2 workspace

```bash
mkdir -p ~/dc_motor_ws/src
```

### 2. Clone the repository

```bash
cd ~/dc_motor_ws/src

git clone https://github.com/Robo-Synaptic-Vaish/dc_motor_robotic_arm.git
```

### 3. Build the package

```bash
cd ~/dc_motor_ws

source /opt/ros/jazzy/setup.bash

colcon build --packages-select dc_motor_arm

source install/setup.bash
```

### 4. Launch the Gazebo simulation

```bash
ros2 launch dc_motor_arm arm_sim.launch.py
```

### 5. Start the dashboard

Open a separate terminal:

```bash
source /opt/ros/jazzy/setup.bash

source ~/dc_motor_ws/install/setup.bash

ros2 run dc_motor_arm dashboard_node
```

Open the dashboard in your browser:

```text
http://localhost:8090
```

### 6. Start keyboard control

Open another terminal:

```bash
source /opt/ros/jazzy/setup.bash

source ~/dc_motor_ws/install/setup.bash

ros2 run dc_motor_arm keyboard_arm_control
```

## Experimental Results

The `results/` directory contains recorded CSV telemetry from the simulation.

Included recordings:

- No-load motor experiments.
- Additional no-load recording.
- Phase 2 verification experiment.

These recordings can be used to inspect motor response, controller behaviour, and joint-limit protection.

## Screenshots

### Gazebo Robotic Arm Simulation

![Gazebo robotic arm simulation](screenshots/gazebo_simulation.png)

### Live Motor Dashboard

![Live motor dashboard](screenshots/motor_dashboard.png)

### Motor Speed Control

![Motor speed control](screenshots/motor_control.png)

### Upper Joint Limit Protection

![Upper joint limit](screenshots/upper_joint_limit.png)

### Lower Joint Limit Protection

![Lower joint limit](screenshots/lower_joint_limit.png)

## Technologies Used

- Python
- ROS 2 Jazzy
- Gazebo Harmonic
- URDF and SDF
- HTML
- CSS
- JavaScript
- Git and GitHub

## Author

**Vaishnavi Singh**

## License

License information will be added in a subsequent update.