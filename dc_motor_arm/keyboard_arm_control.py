import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class KeyboardArmControl(Node):
    """Non-blocking keyboard teleop for position-controlled arm joints."""

    def __init__(self):
        super().__init__('keyboard_arm_control')

        self.joint_names = [
            'base_yaw_joint',
            'elbow_pitch_joint',
            'wrist_pitch_joint',
            'gripper_left_joint',
            'gripper_right_joint'
        ]

        self.limits = [
            (-3.14159, 3.14159),
            (-2.2, 2.2),
            (-2.0, 2.0),
            (0.0, 0.03),
            (0.0, 0.03)
        ]

        self.targets = [0.0] * 5
        self.measured = [0.0] * 5
        self.received = set()
        self.ready = False

        self.angle_step = 0.08
        self.gripper_step = 0.005

        self.sub = self.create_subscription(
            JointState, '/joint_states', self.joint_callback, 10
        )

        self.pub = self.create_publisher(
            Float64MultiArray,
            '/arm_position_controller/commands',
            10
        )

    def joint_callback(self, msg: JointState):
        for name, position in zip(msg.name, msg.position):
            if name in self.joint_names:
                index = self.joint_names.index(name)
                self.measured[index] = position
                if not self.ready:
                    self.targets[index] = position
                self.received.add(name)

        if not self.ready and len(self.received) == len(self.joint_names):
            self.ready = True
            self.get_logger().info('Initial joint states received. Keyboard ready.')

    def clamp_targets(self):
        for i, (low, high) in enumerate(self.limits):
            self.targets[i] = max(low, min(high, self.targets[i]))

    def publish_targets(self):
        msg = Float64MultiArray()
        msg.data = self.targets.copy()
        self.pub.publish(msg)

    def handle_key(self, key: str):
        if key == 'a':
            self.targets[0] -= self.angle_step
        elif key == 'd':
            self.targets[0] += self.angle_step
        elif key == 'w':
            self.targets[1] += self.angle_step
        elif key == 's':
            self.targets[1] -= self.angle_step
        elif key == 'q':
            self.targets[2] += self.angle_step
        elif key == 'e':
            self.targets[2] -= self.angle_step
        elif key == 'r':
            self.targets[3] += self.gripper_step
            self.targets[4] += self.gripper_step
        elif key == 'f':
            self.targets[3] -= self.gripper_step
            self.targets[4] -= self.gripper_step
        elif key == ' ':
            self.targets = self.measured.copy()
            self.clamp_targets()
            self.publish_targets()
            self.get_logger().info('Holding current measured positions.')
            return

        self.clamp_targets()
        self.publish_targets()

        self.get_logger().info(
            'Targets: base={:.2f}, elbow={:.2f}, wrist={:.2f}, gripper={:.3f}m'.format(
                self.targets[0], self.targets[1], self.targets[2], self.targets[3]
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardArmControl()

    old_settings = termios.tcgetattr(sys.stdin)

    print('\n=== ROBOTIC ARM KEYBOARD CONTROL ===')
    print('A/D   : Base yaw left/right')
    print('W/S   : Elbow pitch up/down')
    print('Q/E   : Wrist pitch up/down')
    print('R/F   : Open/close gripper')
    print('SPACE : Hold current measured positions')
    print('ESC   : Exit')
    print('\nWaiting for joint feedback...')

    try:
        tty.setraw(sys.stdin.fileno())

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)

            if not node.ready:
                continue

            readable, _, _ = select.select([sys.stdin], [], [], 0.0)
            if not readable:
                continue

            key = sys.stdin.read(1)

            if key == '\x1b':
                # Distinguish standalone ESC from ANSI escape sequences (e.g. arrow keys)
                more, _, _ = select.select([sys.stdin], [], [], 0.01)
                if more:
                    termios.tcflush(sys.stdin, termios.TCIFLUSH)
                    continue
                break

            key = key.lower()

            if key in 'adwsqerf ':
                node.handle_key(key)
                # Discard any queued auto-repeat keypresses
                termios.tcflush(sys.stdin, termios.TCIFLUSH)

    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()
        print('\nKeyboard controller stopped.')


if __name__ == '__main__':
    main()
