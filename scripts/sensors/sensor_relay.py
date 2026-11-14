#!/usr/bin/env python3
"""Host side of the robot sensor streams: subscribes to each robot's REAL
simulated sensors in Gazebo and hands encoded messages to that robot's
forwarder (in its network namespace) through a Unix datagram socket.

    python3 scripts/sensors/sensor_relay.py --world sar_open_field --robots alpha,bravo

Per robot:
  lidar      every scan (10 Hz): 360 ranges as float16, zlib-compressed
  thermal    every thermal frame (10 Hz): 8-bit grayscale JPEG, quality 75
  telemetry  10 Hz JSON: pose, speed, heading, IMU accel/gyro, and GPS
             (lat/lon) from the world's geographic origin
Gazebo already renders these sensors; this only encodes and forwards them.
Socket per robot: /tmp/sar_sensors/<robot>.sock (bound by the forwarder).
"""
import argparse
import io
import json
import math
import os
import socket
import sys
import threading
import time
import zlib

sys.path.insert(0, "/usr/lib/python3/dist-packages")
import numpy as np                                     # noqa: E402
from PIL import Image as PILImage                      # noqa: E402
from gz.transport13 import Node                        # noqa: E402
from gz.msgs10.laserscan_pb2 import LaserScan          # noqa: E402
from gz.msgs10.image_pb2 import Image                  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry            # noqa: E402
from gz.msgs10.imu_pb2 import IMU                      # noqa: E402

SOCK_DIR = "/tmp/sar_sensors"
# Geographic origin of the worlds (spherical_coordinates in sar_open_field.sdf)
LAT0, LON0 = -33.9575, 18.4607


def enu_to_latlon(x, y):
    lat = LAT0 + y / 111320.0
    lon = LON0 + x / (111320.0 * math.cos(math.radians(LAT0)))
    return lat, lon


class RobotRelay:
    def __init__(self, robot, world, node, telem_hz=10.0):
        self.robot, self.sock_path = robot, os.path.join(SOCK_DIR, f"{robot}.sock")
        self.s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 << 20)
        self.odom = None
        self.imu = None
        self.sent = {"lidar": 0, "thermal": 0, "telemetry": 0}
        base = f"/world/{world}/model/sar_ground_{robot}/link"
        node.subscribe(LaserScan, f"{base}/sar_lidar_link/sensor/lidar/scan", self.on_lidar)
        node.subscribe(Image, f"{base}/sar_thermal_link/sensor/thermal/image", self.on_thermal)
        node.subscribe(Odometry, f"/model/sar_ground_{robot}/odometry", self.on_odom)
        node.subscribe(IMU, f"{base}/imu_link/sensor/tb3_imu/imu", self.on_imu)
        self.period = 1.0 / telem_hz
        threading.Thread(target=self.telemetry_loop, daemon=True).start()

    def push(self, stream, payload):
        try:
            self.s.sendto(bytes([stream]) + payload, self.sock_path)
            self.sent[{1: "telemetry", 2: "lidar", 3: "thermal"}[stream]] += 1
        except OSError:
            pass                     # forwarder not up yet / restarting

    def on_lidar(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        r[~np.isfinite(r)] = 0.0
        self.push(2, zlib.compress(r.astype(np.float16).tobytes(), 6))

    def on_thermal(self, msg):
        w, h = msg.width, msg.height
        data = np.frombuffer(msg.data, dtype=np.uint8)
        if data.size == w * h * 2:                      # 16-bit thermal
            img = (np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w) >> 8).astype(np.uint8)
        elif data.size >= w * h:
            img = data[: w * h].reshape(h, w)
        else:
            return
        buf = io.BytesIO()
        PILImage.fromarray(img, mode="L").save(buf, format="JPEG", quality=75)
        self.push(3, buf.getvalue())

    def on_odom(self, msg):
        self.odom = msg

    def on_imu(self, msg):
        self.imu = msg

    def telemetry_loop(self):
        while True:
            time.sleep(self.period)
            o = self.odom
            if o is None:
                continue
            p, q = o.pose.position, o.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            lat, lon = enu_to_latlon(p.x, p.y)
            rec = {"robot": self.robot, "t": round(time.time(), 3),
                   "x": round(p.x, 2), "y": round(p.y, 2), "lat": round(lat, 7),
                   "lon": round(lon, 7), "heading_deg": round(math.degrees(yaw) % 360, 1),
                   "speed_ms": round(math.hypot(o.twist.linear.x, o.twist.linear.y), 2)}
            if self.imu is not None:
                a, g = self.imu.linear_acceleration, self.imu.angular_velocity
                rec["acc"] = [round(a.x, 2), round(a.y, 2), round(a.z, 2)]
                rec["gyro"] = [round(g.x, 3), round(g.y, 3), round(g.z, 3)]
            self.push(1, json.dumps(rec, separators=(",", ":")).encode())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default=os.environ.get("SAR_WORLD", "sar_open_field"))
    ap.add_argument("--robots", default=os.environ.get("SAR_ROBOTS", "alpha,bravo,charlie,delta"))
    a = ap.parse_args()
    os.makedirs(SOCK_DIR, exist_ok=True)
    node = Node()
    relays = [RobotRelay(r, a.world, node) for r in a.robots.split(",")]
    print(f"[relay] {len(relays)} robot(s) in {a.world}: lidar, thermal, telemetry", flush=True)
    while True:
        time.sleep(10)
        print("[relay] sent " + "  ".join(f"{r.robot}:{r.sent}" for r in relays), flush=True)


if __name__ == "__main__":
    main()
