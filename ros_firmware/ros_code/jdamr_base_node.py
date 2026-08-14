import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster
import serial
import struct
import math
class JDAMRBaseNode(Node):
    def __init__(self):
        super().__init__('jdamr_base_node')
        
        self.declare_parameter('port', '/dev/serial0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_radius', 0.033)  # 33mm
        self.declare_parameter('wheel_track', 0.160)   # 160mm
        self.declare_parameter('encoder_ppr', 4096)
        
        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value
        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_track').value
        self.ppr = self.get_parameter('encoder_ppr').value
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
            self.get_logger().info(f"Connected to ESP32 on {self.port}")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port {self.port}: {e}")
            self.ser = None
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.batt_pub = self.create_publisher(Float32, '/battery_voltage', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_l_enc = None
        self.prev_r_enc = None
        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(0.02, self.update_loop)
    def cmd_vel_callback(self, msg):
        if not self.ser or not self.ser.is_open:
            return
        vx = msg.linear.x
        wz = msg.angular.z
        if abs(vx) < 0.01 and abs(wz) < 0.01:
            cmd = [0xF5, 0xF5, 0x51, 0x05, 0x00] # 정지
        elif vx > 0:
            speed_raw = min(255, int(abs(vx) * 500))
            cmd = [0xF5, 0xF5, 0x51, 0x01, max(40, speed_raw)] # 전진
        elif vx < 0:
            speed_raw = min(255, int(abs(vx) * 500))
            cmd = [0xF5, 0xF5, 0x51, 0x02, max(40, speed_raw)] # 후진
        elif wz > 0:
            speed_raw = min(255, int(abs(wz) * 150))
            cmd = [0xF5, 0xF5, 0x51, 0x03, max(40, speed_raw)] # 좌회전
        else:
            speed_raw = min(255, int(abs(wz) * 150))
            cmd = [0xF5, 0xF5, 0x51, 0x04, max(40, speed_raw)] # 우회전
        try:
            self.ser.write(bytes(cmd))
        except Exception as e:
            self.get_logger().error(f"Failed to write serial command: {e}")
    def update_loop(self):
        if not self.ser or not self.ser.is_open:
            return
        # 헤더 동기화 보장 (0xF5 0xF5)
        while self.ser.in_waiting >= 29:
            b1 = self.ser.read(1)
            if b1 == b'\xf5':
                b2 = self.ser.read(1)
                if b2 == b'\xf5':
                    payload = self.ser.read(27)
                    if len(payload) == 27:
                        packet = b'\xf5\xf5' + payload
                        data = struct.unpack('>hhhhhhhhhhhhhB', packet[2:29])
                        lf_enc, rf_enc = data[9:11]
                        v_mV = data[11]
                        batt_msg = Float32()
                        batt_msg.data = v_mV / 1000.0
                        self.batt_pub.publish(batt_msg)
                        current_time = self.get_clock().now()
                        dt = (current_time - self.last_time).nanoseconds / 1e9
                        if self.prev_l_enc is not None and self.prev_r_enc is not None and dt > 0:
                            dl_counts = lf_enc - self.prev_l_enc
                            dr_counts = rf_enc - self.prev_r_enc
                            if dl_counts > 30000: dl_counts -= 65536
                            elif dl_counts < -30000: dl_counts += 65536
                            if dr_counts > 30000: dr_counts -= 65536
                            elif dr_counts < -30000: dr_counts += 65536
                            d_left = (2.0 * math.pi * self.r * dl_counts) / self.ppr
                            d_right = (2.0 * math.pi * self.r * dr_counts) / self.ppr
                            d_center = (d_left + d_right) / 2.0
                            d_theta = (d_right - d_left) / self.L
                            self.x += d_center * math.cos(self.theta + d_theta / 2.0)
                            self.y += d_center * math.sin(self.theta + d_theta / 2.0)
                            self.theta += d_theta
                            self.publish_odometry(current_time, d_center / dt, d_theta / dt)
                        self.prev_l_enc = lf_enc
                        self.prev_r_enc = rf_enc
                        self.last_time = current_time
                        break
    def publish_odometry(self, current_time, vx, wz):
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)
def main(args=None):
    rclpy.init(args=args)
    node = JDAMRBaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    main()