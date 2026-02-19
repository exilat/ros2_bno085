import threading

import paho.mqtt.client as mqtt

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, TransformStamped
from builtin_interfaces.msg import Duration
from tf2_ros import TransformBroadcaster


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
    vq = (0.0, v[0], v[1], v[2])
    qi = quat_inv(q)
    rq = quat_mul(quat_mul(q, vq), qi)
    return (rq[1], rq[2], rq[3])


# ---------------- ROS Node ----------------

class MqttImuNode(Node):

    def __init__(self):
        super().__init__("mqtt_imu_bridge")

        # Parameters
        self.declare_parameter("broker_host", "10.91.82.207")
        self.declare_parameter("broker_port", 1883)
        self.declare_parameter("mqtt_topic", "sensor/bno085")

        self.broker_host = self.get_parameter("broker_host").value
        self.broker_port = int(self.get_parameter("broker_port").value)
        self.mqtt_topic = self.get_parameter("mqtt_topic").value

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Auto-discovered sensors: BLE address -> per-sensor state dict
        self.sensors = {}
        self._sensors_lock = threading.Lock()

        # Marker timer (20 Hz)
        self.create_timer(0.05, self.publish_marker)

        # MQTT client (runs in its own thread)
        self.mqtt_client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION1,
            client_id="ros2-mqtt-imu-bridge",
        )
        self.mqtt_client.on_connect = self._on_connect
        self.mqtt_client.on_message = self._on_message
        self.mqtt_client.reconnect_delay_set(min_delay=1, max_delay=30)

        self.get_logger().info(
            f"Connecting to MQTT broker {self.broker_host}:{self.broker_port} "
            f"topic={self.mqtt_topic} (auto-discover sensors)"
        )

        self.mqtt_client.connect_async(self.broker_host, self.broker_port)
        self.mqtt_client.loop_start()

    # ---------- Sensor auto-discovery ----------

    def _get_or_create_sensor(self, address):
        with self._sensors_lock:
            if address in self.sensors:
                return self.sensors[address]

            idx = len(self.sensors)
            frame_id = f"imu_{idx}"
            offset_y = idx * 1.0

            sensor = {
                "frame_id": frame_id,
                "offset_y": offset_y,
                "imu_pub": self.create_publisher(Imu, f"/imu/sensor_{idx}/data", 10),
                "marker_pub": self.create_publisher(
                    Marker, f"/imu/sensor_{idx}/linear_accel_marker", 10
                ),
                "last_q": (1.0, 0.0, 0.0, 0.0),
                "last_accel": (0.0, 0.0, 0.0),
            }

            self.sensors[address] = sensor
            self.get_logger().info(
                f"New sensor discovered: {address} → {frame_id} (offset_y={offset_y})"
            )
            return sensor

    # ---------- MQTT callbacks ----------

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.get_logger().info("MQTT connected, subscribing to %s" % self.mqtt_topic)
            client.subscribe(self.mqtt_topic, qos=1)
        else:
            self.get_logger().error("MQTT connect failed with rc=%d" % rc)

    def _on_message(self, client, userdata, msg):
        try:
            payload = msg.payload.decode("utf-8", errors="ignore")
            lines = payload.strip().split("\n")

            for line in lines:
                if not line.startswith("BNO085,"):
                    continue

                fields = line.split(",")

                # Detect European decimal format (commas as decimal separators)
                # Standard: ~20 fields, European: ~35 fields (each float spans 2)
                if len(fields) > 25:
                    # Header: BNO085, address, timestamp (3 fields, unchanged)
                    # Floats: 15 values × 2 subfields = 30 fields
                    # Trailer: status, system_millis (2 integer fields, unchanged)
                    header = fields[:3]
                    float_parts = fields[3:33]
                    trailer = fields[33:]
                    reconstructed = []
                    for i in range(0, len(float_parts), 2):
                        reconstructed.append(float_parts[i] + "." + float_parts[i + 1])
                    fields = header + reconstructed + trailer

                if len(fields) < 19:
                    continue

                address = fields[1]
                sensor = self._get_or_create_sensor(address)

                # Parse Game Rotation Vector (quaternion)
                rv_i = float(fields[3])
                rv_j = float(fields[4])
                rv_k = float(fields[5])
                rv_real = float(fields[6])

                # Parse Linear Acceleration
                la_x = float(fields[11])
                la_y = float(fields[12])
                la_z = float(fields[13])

                # BNO085 Game Rotation Vector: (i, j, k, real) -> ROS (w, x, y, z)
                sensor["last_q"] = (rv_real, rv_i, rv_j, rv_k)
                sensor["last_accel"] = (la_x, la_y, la_z)

                # Publish Imu message
                now = self.get_clock().now().to_msg()

                imu_msg = Imu()
                imu_msg.header.stamp = now
                imu_msg.header.frame_id = sensor["frame_id"]

                imu_msg.orientation.w = sensor["last_q"][0]
                imu_msg.orientation.x = sensor["last_q"][1]
                imu_msg.orientation.y = sensor["last_q"][2]
                imu_msg.orientation.z = sensor["last_q"][3]

                imu_msg.linear_acceleration.x = la_x
                imu_msg.linear_acceleration.y = la_y
                imu_msg.linear_acceleration.z = la_z

                imu_msg.angular_velocity_covariance[0] = -1.0
                imu_msg.linear_acceleration_covariance[0] = 0.01
                imu_msg.linear_acceleration_covariance[4] = 0.01
                imu_msg.linear_acceleration_covariance[8] = 0.01

                sensor["imu_pub"].publish(imu_msg)

                # Broadcast TF: world -> imu_N
                t = TransformStamped()
                t.header.stamp = now
                t.header.frame_id = "world"
                t.child_frame_id = sensor["frame_id"]
                t.transform.translation.x = 0.0
                t.transform.translation.y = sensor["offset_y"]
                t.transform.translation.z = 0.0
                t.transform.rotation.w = sensor["last_q"][0]
                t.transform.rotation.x = sensor["last_q"][1]
                t.transform.rotation.y = sensor["last_q"][2]
                t.transform.rotation.z = sensor["last_q"][3]
                self.tf_broadcaster.sendTransform(t)

        except Exception as e:
            self.get_logger().error("Error parsing MQTT message: %s" % str(e))

    # ---------- Marker publishing ----------

    def publish_marker(self):
        with self._sensors_lock:
            sensors_snapshot = list(self.sensors.values())

        for idx, sensor in enumerate(sensors_snapshot):
            ax, ay, az = sensor["last_accel"]

            m = Marker()
            m.header.frame_id = sensor["frame_id"]
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "imu_linear_accel"
            m.id = idx
            m.type = Marker.ARROW
            m.action = Marker.ADD

            m.lifetime = Duration(sec=0, nanosec=0)

            gain = 2.0
            p0 = Point(x=0.0, y=0.0, z=0.0)
            p1 = Point(x=gain * ax, y=gain * ay, z=gain * az)
            m.points = [p0, p1]

            m.scale.x = 0.02
            m.scale.y = 0.04
            m.scale.z = 0.05

            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 1.0
            m.color.a = 1.0

            sensor["marker_pub"].publish(m)

    # ---------- Cleanup ----------

    def destroy_node(self):
        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()
        super().destroy_node()


# ---------------- main ----------------

def main():
    rclpy.init()
    node = MqttImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
