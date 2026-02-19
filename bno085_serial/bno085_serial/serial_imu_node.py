import re
import serial
import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from builtin_interfaces.msg import Duration


# ---------------- Quaternion helpers ----------------

def quat_mul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    )

def quat_inv(q):
    w, x, y, z = q
    return (w, -x, -y, -z)

def quat_rotate_vec(q, v):
    # Rotate vector v by quaternion q
    vq = (0.0, v[0], v[1], v[2])
    qi = quat_inv(q)
    rq = quat_mul(quat_mul(q, vq), qi)
    return (rq[1], rq[2], rq[3])


# ---------------- Regex for serial lines ----------------

IMUQ_RE = re.compile(
    r"IMUQ,.*t_ms=(\d+),w=([-0-9.]+),x=([-0-9.]+),y=([-0-9.]+),z=([-0-9.]+),acc=(\d+)"
)

IMUA_RE = re.compile(
    r"IMUA,.*t_ms=(\d+),x=([-0-9.]+),y=([-0-9.]+),z=([-0-9.]+),acc=(\d+)"
)


# ---------------- ROS Node ----------------

class SerialImuNode(Node):

    def __init__(self):
        super().__init__("bno085_serial_imu")

        # Parameters
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("frame_id", "imu_link")

        port = self.get_parameter("port").value
        baud = int(self.get_parameter("baud").value)
        self.frame_id = self.get_parameter("frame_id").value

        # Publishers
        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.marker_pub = self.create_publisher(
            Marker, "/imu/linear_accel_marker", 10
        )

        # Serial
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.2)
        self.get_logger().info(f"Reading IMUQ/IMUA from {port} @ {baud}")

        # Mounting quaternion (your working solution)
        # q_corrected = q_raw ⊗ inv(q_mount)
        self.q_mount = (0.0, 0.70710678, -0.70710678, 0.0)

        # State
        self.last_q = (1.0, 0.0, 0.0, 0.0)
        self.last_accel = (0.0, 0.0, 0.0)

        # Timers
        self.create_timer(0.005, self.poll_serial)     # serial polling
        self.create_timer(0.05, self.publish_marker)   # 20 Hz marker


    # ---------- Serial polling ----------

    def poll_serial(self):
        try:
            line = self.ser.readline()
            if not line:
                return

            s = line.decode("utf-8", errors="ignore").strip()

            # Orientation
            m = IMUQ_RE.search(s)
            if m:
                w = float(m.group(2))
                x = float(m.group(3))
                y = float(m.group(4))
                z = float(m.group(5))

                q_raw = (w, x, y, z)
                self.last_q = quat_mul(q_raw, quat_inv(self.q_mount))
                return

            # Linear acceleration
            m = IMUA_RE.search(s)
            if m:
                ax = float(m.group(2))
                ay = float(m.group(3))
                az = float(m.group(4))

                # Rotate accel into imu_link using mounting only
                self.last_accel = quat_rotate_vec(
                    quat_inv(self.q_mount),
                    (ax, ay, az)
                )

                # Publish IMU message
                msg = Imu()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = self.frame_id

                msg.orientation.w = self.last_q[0]
                msg.orientation.x = self.last_q[1]
                msg.orientation.y = self.last_q[2]
                msg.orientation.z = self.last_q[3]

                msg.linear_acceleration.x = self.last_accel[0]
                msg.linear_acceleration.y = self.last_accel[1]
                msg.linear_acceleration.z = self.last_accel[2]

                msg.angular_velocity_covariance[0] = -1.0
                msg.linear_acceleration_covariance[0] = 0.01
                msg.linear_acceleration_covariance[4] = 0.01
                msg.linear_acceleration_covariance[8] = 0.01

                self.imu_pub.publish(msg)

        except Exception as e:
            self.get_logger().error(f"Serial poll error: {e}")


    # ---------- Marker publishing ----------

    def publish_marker(self):
        ax, ay, az = self.last_accel

        m = Marker()
        m.header.frame_id = self.frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "imu_linear_accel"
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD

        # Keep visible until replaced
        m.lifetime = Duration(sec=0, nanosec=0)

        gain = 2.0  # visualization scale
        p0 = Point(x=0.0, y=0.0, z=0.0)
        p1 = Point(x=gain*ax, y=gain*ay, z=gain*az)
        m.points = [p0, p1]

        m.scale.x = 0.02
        m.scale.y = 0.04
        m.scale.z = 0.05

        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0

        self.marker_pub.publish(m)


# ---------------- main ----------------

def main():
    rclpy.init()
    node = SerialImuNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()

