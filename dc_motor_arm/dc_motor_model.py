import json
import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String


class DCMotorModel(Node):
    """DC motor electrical/mechanical model with PI speed control for shoulder_pitch_joint."""

    def __init__(self):
        super().__init__('dc_motor_model')

        # Ensure ROS simulation time is enabled
        if not self.get_parameter('use_sim_time').value:
            self.set_parameters([
                Parameter('use_sim_time', Parameter.Type.BOOL, True)
            ])

        # Configurable parameters
        self.declare_parameter('target_speed', 0.0)
        self.declare_parameter('kp', 3.0)
        self.declare_parameter('ki', 6.0)
        self.declare_parameter('enable_load_disturbance', True)

        self.target_speed = float(self.get_parameter('target_speed').value)
        self.kp = float(self.get_parameter('kp').value)
        self.ki = float(self.get_parameter('ki').value)
        self.enable_load_disturbance = bool(
            self.get_parameter('enable_load_disturbance').value
        )

        # DC motor parameters from the project report
        self.R = 2.0          # Armature resistance (ohms)
        self.L = 0.05         # Armature inductance (henry)
        self.Kt = 0.1         # Torque constant (Nm/A)
        self.Ke = 0.1         # Back EMF constant (V.s/rad)

        # Mechanical friction parameters (Gazebo models Jt = 0.029 kg.m^2)
        self.b = 0.02         # Viscous friction (Nm.s/rad)
        self.Tc = 0.01        # Coulomb friction (Nm)

        # Limits
        self.max_voltage = 12.0
        self.max_effort = 10.0
        self.lower_limit = -1.5708
        self.upper_limit = 1.5708
        self.soft_limit_margin = 0.07  # Stop advancing near ±1.50 rad

        # Motor state
        self.voltage = 0.0
        self.current = 0.0
        self.load_torque = 0.0
        self.integral_error = 0.0

        # Joint feedback
        self.position = 0.0
        self.velocity = 0.0
        self.joint_feedback_received = False

        # Simulation timing
        self.timer_period = 0.005  # 200 Hz
        self.start_sim_time = None
        self.last_sim_time = None

        # Subscribers
        self.joint_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )
        self.target_speed_sub = self.create_subscription(
            Float64,
            '/motor/target_speed',
            self.target_speed_callback,
            10
        )

        # Publishers
        self.effort_pub = self.create_publisher(
            Float64MultiArray,
            '/shoulder_effort_controller/commands',
            10
        )
        self.telemetry_pub = self.create_publisher(
            String,
            '/motor/telemetry',
            10
        )

        self.timer = self.create_timer(self.timer_period, self.update_motor)
        self.get_logger().info(
            'DC Motor Model initialized for shoulder_pitch_joint (use_sim_time=True).'
        )

    def target_speed_callback(self, msg: Float64):
        self.target_speed = max(-5.0, min(5.0, float(msg.data)))

    def joint_callback(self, msg: JointState):
        if not msg.name:
            return

        try:
            joint_index = msg.name.index('shoulder_pitch_joint')
        except ValueError:
            return

        if joint_index < len(msg.position):
            self.position = msg.position[joint_index]
        if joint_index < len(msg.velocity):
            self.velocity = msg.velocity[joint_index]

        self.joint_feedback_received = True

    def update_motor(self):
        if not self.joint_feedback_received:
            return

        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return

        if self.start_sim_time is None:
            self.start_sim_time = now
            self.last_sim_time = now
            return

        dt = (now - self.last_sim_time).nanoseconds * 1e-9
        if dt <= 0.0:
            # Gazebo paused or sim clock did not advance
            return

        dt = min(dt, 0.05)
        self.last_sim_time = now

        sim_time = now.nanoseconds * 1e-9
        elapsed_time = (now - self.start_sim_time).nanoseconds * 1e-9

        # 1. Unconditional joint-limit detection (independent of target_speed)
        at_upper = self.position >= (self.upper_limit - self.soft_limit_margin)
        at_lower = self.position <= (self.lower_limit + self.soft_limit_margin)
        at_limit = at_upper or at_lower

        # Enforce soft-limit speed clamping and unwind stalled integral
        effective_target = self.target_speed
        if at_upper and effective_target >= 0.0:
            effective_target = 0.0
            self.integral_error = min(0.0, self.integral_error)
        elif at_lower and effective_target <= 0.0:
            effective_target = 0.0
            self.integral_error = max(0.0, self.integral_error)

        # 2. PI speed controller with anti-windup and ±12 V saturation
        speed_error = effective_target - self.velocity
        raw_voltage = self.kp * speed_error + self.ki * self.integral_error

        allow_integrate = False
        if abs(raw_voltage) < self.max_voltage:
            allow_integrate = True
        elif (raw_voltage > self.max_voltage and speed_error < 0.0) or (
            raw_voltage < -self.max_voltage and speed_error > 0.0
        ):
            allow_integrate = True

        # Prevent integral windup into mechanical limits
        if at_upper and speed_error > 0.0:
            allow_integrate = False
        if at_lower and speed_error < 0.0:
            allow_integrate = False

        if allow_integrate:
            self.integral_error += speed_error * dt

        max_int = self.max_voltage / max(self.ki, 1e-6)
        self.integral_error = max(-max_int, min(max_int, self.integral_error))

        self.voltage = max(
            -self.max_voltage,
            min(self.max_voltage, self.kp * speed_error + self.ki * self.integral_error)
        )

        # 3. Back EMF: e_b = Ke * omega
        back_emf = self.Ke * self.velocity

        # 4. Electrical equation: L * di/dt = V - R*i - Ke*omega
        di_dt = (self.voltage - self.R * self.current - back_emf) / self.L
        self.current += di_dt * dt

        # 5. External load disturbance (0.2 Nm opposing positive motion at t >= 5.0 s)
        disturbance_active = self.enable_load_disturbance and (elapsed_time >= 5.0)
        self.load_torque = 0.2 if disturbance_active else 0.0

        # 6. Electromagnetic torque: Te = Kt * i
        motor_torque = self.Kt * self.current

        # 7. Viscous + Coulomb friction
        viscous_friction = self.b * self.velocity
        coulomb_friction = self.Tc * math.tanh(self.velocity / 0.05)

        # 8. Underlying physical net torque from motor model
        net_torque = (
            motor_torque
            - viscous_friction
            - coulomb_friction
            - self.load_torque
        )

        # 9. Applied joint effort (saturated ±10 Nm and prevented from pushing into limits)
        applied_effort = max(-self.max_effort, min(self.max_effort, net_torque))
        if at_upper and applied_effort > 0.0:
            applied_effort = 0.0
        elif at_lower and applied_effort < 0.0:
            applied_effort = 0.0

        command = Float64MultiArray()
        command.data = [applied_effort]
        self.effort_pub.publish(command)

        # 10. Publish structured JSON telemetry (exposing both net_torque and applied_effort)
        telemetry = String()
        telemetry.data = json.dumps({
            'sim_time': round(sim_time, 4),
            'elapsed_time': round(elapsed_time, 4),
            'joint': 'shoulder_pitch_joint',
            'position': round(self.position, 6),
            'velocity': round(self.velocity, 6),
            'target_speed': round(effective_target, 6),
            'speed_error': round(speed_error, 6),
            'voltage': round(self.voltage, 4),
            'current': round(self.current, 4),
            'back_emf': round(back_emf, 4),
            'motor_torque': round(motor_torque, 4),
            'load_torque': round(self.load_torque, 4),
            'net_torque': round(net_torque, 4),
            'applied_effort': round(applied_effort, 4),
            'disturbance_active': disturbance_active,
            'at_limit': at_limit,
            'at_upper_limit': at_upper,
            'at_lower_limit': at_lower,
        })
        self.telemetry_pub.publish(telemetry)


def main(args=None):
    rclpy.init(args=args)
    motor_node = DCMotorModel()

    try:
        rclpy.spin(motor_node)
    except KeyboardInterrupt:
        pass
    finally:
        motor_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
