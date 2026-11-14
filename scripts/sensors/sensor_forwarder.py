#!/usr/bin/env python3
"""Robot side of the sensor streams: runs INSIDE the robot's network
namespace, so its packets cross the 5G uplink. Receives encoded messages from
sensor_relay.py on a Unix datagram socket (works across namespaces), splits
them into packets (sensor_wire.py) and sends them to the ground collector.

    sudo ip netns exec robot_alpha python3 sensor_forwarder.py \
        --robot alpha --dst 10.0.0.200 --port 5501 --src-ip 10.45.0.2
"""
import argparse
import os
import socket
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sensor_wire import fragments  # noqa: E402

SOCK_DIR = "/tmp/sar_sensors"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", required=True)
    ap.add_argument("--dst", required=True)
    ap.add_argument("--port", type=int, required=True)
    ap.add_argument("--src-ip", default=None)
    a = ap.parse_args()
    os.makedirs(SOCK_DIR, exist_ok=True)
    path = os.path.join(SOCK_DIR, f"{a.robot}.sock")
    try:
        os.unlink(path)
    except OSError:
        pass
    rx = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    rx.bind(path)
    os.chmod(path, 0o777)                 # the relay runs as the normal user
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if a.src_ip:
        tx.bind((a.src_ip, 0))
    msg_id = {1: 0, 2: 0, 3: 0}
    print(f"[fwd] {a.robot}: {path} -> {a.dst}:{a.port}", flush=True)
    while True:
        data = rx.recv(1 << 20)
        if len(data) < 2:
            continue
        stream, payload = data[0], data[1:]
        msg_id[stream] = msg_id.get(stream, 0) + 1
        ts = time.time()
        for pkt in fragments(stream, msg_id[stream], payload, ts):
            try:
                tx.sendto(pkt, (a.dst, a.port))
            except OSError:
                pass


if __name__ == "__main__":
    main()
