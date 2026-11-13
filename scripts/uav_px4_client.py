"""Client side of scripts/uav_px4.py for processes that use Gazebo python.

auto_patrol.py imports gz.* (protobuf <= 3.20), and the classic MAVSDK needs
protobuf 7.x, so the two cannot share a process. This client runs
`uav_px4.py serve` as a child and speaks JSON lines with it. It imports no
MAVSDK. API matches what the patrol needs from Px4Uav.
"""
import json
import os
import subprocess
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))


class Px4UavClient:
    def __init__(self, telemetry_csv=None, log=print):
        cmd = [sys.executable, "-u", os.path.join(HERE, "uav_px4.py"), "serve"]
        if telemetry_csv:
            cmd += ["--telemetry-csv", telemetry_csv]
        self.log = log
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True, bufsize=1)
        threading.Thread(target=self._pump_stderr, daemon=True).start()
        self.lock = threading.Lock()
        ready = self.p.stdout.readline()
        if not ready or not json.loads(ready).get("ready"):
            raise RuntimeError(f"uav_px4 server failed to start (exit {self.p.poll()})")

    def _pump_stderr(self):
        for line in self.p.stderr:
            self.log(line.rstrip())

    def _req(self, **req):
        with self.lock:
            self.p.stdin.write(json.dumps(req) + "\n")
            self.p.stdin.flush()
            line = self.p.stdout.readline()
        if not line:
            raise RuntimeError(f"uav_px4 server died (exit {self.p.poll()})")
        rep = json.loads(line)
        if not rep.get("ok"):
            raise RuntimeError(f"uav_px4 {req.get('cmd')}: {rep.get('error')}")
        return rep

    def engage(self):
        self._req(cmd="engage")

    def goto(self, x, y, z, timeout=300.0):
        return self._req(cmd="goto", x=x, y=y, z=z, timeout=timeout)["pos"]

    def position(self):
        return self._req(cmd="pos")["pos"]

    def battery(self):
        return self._req(cmd="battery")

    def close(self):
        try:
            self._req(cmd="quit")
        except Exception:
            pass
        self.p.terminate()
