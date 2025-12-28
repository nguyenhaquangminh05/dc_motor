import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import math

# --- CẤU HÌNH ROBOT (ĐO VÀ SỬA) ---
WHEEL_DIST   = 0.20   # mét: khoảng cách 2 bánh
WHEEL_RADIUS = 0.032  # mét: bán kính bánh (vd bánh 64mm => R=0.032)

MAX_RPM = 200.0       # clamp an toàn, khớp với firmware của bạn (MAX_CMD_RPM)

PORT = '/dev/ttyUSB0'
BAUD = 115200

def clamp(x, lo, hi):
    return max(lo, min(hi, x))

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        try:
            self.ser = serial.Serial(PORT, BAUD, timeout=1)
            self.get_logger().info('✅ Connected to ESP32!')
        except Exception as e:
            self.get_logger().error(f'❌ Failed to connect: {e}')
            raise

        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.listener_callback, 10
        )
        self.get_logger().info('Waiting for /cmd_vel...')

    def listener_callback(self, msg: Twist):
        v = msg.linear.x       # m/s
        w = msg.angular.z      # rad/s

        # wheel linear velocity (m/s)
        v_left  = v - (w * WHEEL_DIST / 2.0)
        v_right = v + (w * WHEEL_DIST / 2.0)

        # m/s -> rad/s (wheel)
        wl = v_left  / WHEEL_RADIUS
        wr = v_right / WHEEL_RADIUS

        # rad/s -> rpm
        rpm_left  = wl * 60.0 / (2.0 * math.pi)
        rpm_right = wr * 60.0 / (2.0 * math.pi)

        # clamp an toàn
        rpm_left  = clamp(rpm_left,  -MAX_RPM, MAX_RPM)
        rpm_right = clamp(rpm_right, -MAX_RPM, MAX_RPM)

        # gửi xuống ESP32 ở mode PID speed
        command = f"r {rpm_left:.2f} {rpm_right:.2f}\n"

        try:
            self.ser.write(command.encode('utf-8'))
            # self.get_logger().info(f"Sent: {command.strip()}")
        except Exception as e:
            self.get_logger().warn(f"Serial Error: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
