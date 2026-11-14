#!/usr/bin/env python3
"""Command-and-control (C2) probe at a fixed rate, per robot (new experiments).

Ground side (stack root namespace) sends small C2 messages to each robot's UE
IP at RATE_HZ over the real 5G downlink; a responder inside the robot's
network namespace echoes them back over the uplink. Per message: delivered
if the echo returns within DEADLINE_S, and its round-trip time.

Why 100 Hz: the duty-ready rule asks C2 delivery >= 99.9 % over a rolling
10 s window (nearest 3GPP analogue: UAV C2 in TS 22.125 / TR 36.777). A
window must hold >= 1000 messages to resolve 0.1 %. 64-byte messages at
100 Hz are ~51 kb/s per robot, a realistic C2 load.

    # in each robot netns (started by the mission runner, as root):
    python3 c2_probe.py respond <robot>
    # ground side: see C2Prober (imported by mission_runner.py)
"""
import socket
import struct
import sys
import threading
import time
from collections import deque

PORT = 6001
RATE_HZ = 100.0
DEADLINE_S = 1.0
MSG = struct.Struct("!IdI")          # seq, send time, robot index
PAD = 64 - MSG.size
WINDOW_S = 10.0


RX_FILE = "/tmp/c2_rx_{robot}.json"


def respond(robot):
    """Echo every C2 message back to its sender (bound to all addresses, so
    it survives a UE re-attach that recreates the TUN), and record its
    arrival: /tmp/c2_rx_<robot>.json (seq -> arrival time, last 20 s,
    rewritten twice a second) lets the ground side count commands that
    REACHED the robot even when the uplink echo is lost or late."""
    import json
    import os
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", PORT))
    s.settimeout(0.2)
    rx, last_dump = {}, 0.0
    path = RX_FILE.format(robot=robot)
    while True:
        now = time.time()
        if now - last_dump >= 0.5:
            for q in [q for q, t in rx.items() if now - t > 20.0]:
                del rx[q]
            tmp = path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(rx, f)
            os.replace(tmp, path)
            last_dump = now
        try:
            data, addr = s.recvfrom(2048)
            if len(data) >= MSG.size:
                rx[MSG.unpack_from(data)[0]] = time.time()
            # append the arrival time: sender and robot share the host clock,
            # so one-way downlink (command reaches robot) and uplink (ack)
            # delays are both exact
            s.sendto(data + struct.pack("!d", time.time()), addr)
        except socket.timeout:
            continue
        except OSError:
            time.sleep(0.05)


class C2Prober:
    """One sender + receiver thread per robot; rolling-window statistics."""

    def __init__(self, robots, ue_ip):
        self.robots = list(robots)
        self.ue_ip = dict(ue_ip)
        self.lock = threading.Lock()
        # per robot: deque of (send_t, rtt_s or None); seq -> index map
        self.sent = {r: {} for r in self.robots}          # seq -> send_t (pending)
        self.all_sent = {r: deque() for r in self.robots}  # (seq, send_t), last ~25 s
        self.done = {r: deque() for r in self.robots}     # (send_t, rtt or None)
        self.running = threading.Event()

    def start(self):
        self.running.set()
        for i, r in enumerate(self.robots):
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.settimeout(0.2)
            threading.Thread(target=self._tx, args=(r, i, s), daemon=True).start()
            threading.Thread(target=self._rx, args=(r, s), daemon=True).start()

    def stop(self):
        self.running.clear()

    def _tx(self, r, i, s):
        seq, period = 0, 1.0 / RATE_HZ
        nxt = time.time()
        while self.running.is_set():
            now = time.time()
            if now < nxt:
                time.sleep(min(period, nxt - now))
                continue
            nxt += period
            if nxt < now - 1.0:                         # fell behind (stall): resync, don't burst
                nxt = now + period
            seq += 1
            with self.lock:
                self.sent[r][seq] = now
                self.all_sent[r].append((seq, now))
                while self.all_sent[r] and now - self.all_sent[r][0][1] > 25.0:
                    self.all_sent[r].popleft()
            try:
                s.sendto(MSG.pack(seq, now, i) + bytes(PAD), (self.ue_ip[r], PORT))
            except OSError:
                pass                                     # no route (UE down): counts as lost
            self._expire(r, now)

    def _rx(self, r, s):
        while self.running.is_set():
            try:
                data, _ = s.recvfrom(2048)
            except (socket.timeout, OSError):
                continue
            t = time.time()
            if len(data) < MSG.size:
                continue
            seq, t0, _ = MSG.unpack_from(data)
            t_rx = struct.unpack_from("!d", data, len(data) - 8)[0] if len(data) >= 64 + 8 else None
            with self.lock:
                if self.sent[r].pop(seq, None) is not None and t - t0 <= DEADLINE_S:
                    dl = (t_rx - t0) if t_rx else None
                    ul = (t - t_rx) if t_rx else None
                    self.done[r].append((t0, t - t0, dl, ul))

    def _expire(self, r, now):
        with self.lock:
            old = [q for q, t0 in self.sent[r].items() if now - t0 > DEADLINE_S]
            for q in old:
                self.done[r].append((self.sent[r].pop(q), None, None, None))
            while self.done[r] and now - self.done[r][0][0] > WINDOW_S + DEADLINE_S + 5:
                self.done[r].popleft()

    def stats(self, r, now=None, window_s=WINDOW_S):
        """Messages SENT in [now - DEADLINE - window, now - DEADLINE] (all
        decided): delivery %, RTT percentiles (ms) of the delivered ones."""
        now = now or time.time()
        hi, lo = now - DEADLINE_S, now - DEADLINE_S - window_s
        with self.lock:
            sample = [x for x in self.done[r] if lo <= x[0] < hi]
        # downlink, from the robot-side receipt file: delivered = reached the
        # robot within DEADLINE_S, whatever happened to the echo
        import json
        try:
            rxd = json.load(open(RX_FILE.format(robot=r)))
        except (OSError, ValueError):
            rxd = {}
        with self.lock:
            sent_w = [(q, t0) for q, t0 in self.all_sent[r] if lo <= t0 < hi]
        dl_lat = [(rxd[str(q)] - t0) * 1e3 for q, t0 in sent_w
                  if str(q) in rxd and rxd[str(q)] - t0 <= DEADLINE_S]
        dl_lat.sort()
        n = len(sample)
        rtts = sorted(x[1] * 1e3 for x in sample if x[1] is not None)
        dls = sorted(x[2] * 1e3 for x in sample if x[2] is not None)
        uls = sorted(x[3] * 1e3 for x in sample if x[3] is not None)
        if n == 0:
            return {"n": 0, "deliv_pct": None, "p50": None, "p95": None, "p99": None,
                    "dl_p95": None, "ul_p95": None, "dl_deliv_pct": None, "dl_p99": None}

        def pct(v, q):
            return round(v[min(len(v) - 1, int(q * len(v)))], 1) if v else None
        return {"n": n, "deliv_pct": round(100.0 * len(rtts) / n, 3),
                "p50": pct(rtts, 0.50), "p95": pct(rtts, 0.95), "p99": pct(rtts, 0.99),
                "dl_p95": pct(dl_lat, 0.95), "dl_p99": pct(dl_lat, 0.99), "ul_p95": pct(uls, 0.95),
                "dl_deliv_pct": round(100.0 * len(dl_lat) / len(sent_w), 3) if sent_w else None}


if __name__ == "__main__":
    if sys.argv[1:2] == ["respond"]:
        respond(sys.argv[2] if len(sys.argv) > 2 else "robot")
    else:
        print(__doc__)
