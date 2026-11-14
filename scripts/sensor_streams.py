"""Robot sensor streams over 5G (SAR_SENSORS=on): LiDAR, thermal and real
telemetry from each robot's simulated sensors (scripts/sensors/).

One host-side relay (Gazebo -> encoded messages) for all robots; per robot a
forwarder inside its network namespace (sends over its 5G uplink) and a
collector on the ground side writing per-stream, per-second delivery and
latency to logs/sensors_<run_id>_<robot>.csv. Same lifecycle as VideoStreams.
"""
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SENS = HERE / "sensors"
sys.path.insert(0, str(SENS))
from sensor_wire import BASE_PORT  # noqa: E402


class SensorStreams:
    def __init__(self, robots, spec, run_id, log_dir, sudo_pass="", world="sar_open_field"):
        self.robots, self.spec, self.run_id = list(robots), spec, run_id
        self.log_dir, self.sudo, self.world = Path(log_dir), sudo_pass, world
        self.procs = []

    def _popen(self, cmd, log, sudo=False):
        if sudo:
            cmd = ["sudo", "-S", "-p", ""] + cmd
        p = subprocess.Popen(cmd, stdin=subprocess.PIPE if sudo else subprocess.DEVNULL,
                             stdout=open(log, "wb"), stderr=subprocess.STDOUT,
                             start_new_session=True)
        if sudo:
            try:
                p.stdin.write((self.sudo + "\n").encode()); p.stdin.flush()
            except Exception:
                pass
        self.procs.append(p)
        return p

    def start(self):
        for k, r in enumerate(self.robots):
            sp = self.spec[r]
            port = BASE_PORT + k
            self._popen([sys.executable, str(SENS / "sensor_collector.py"), "--bind", sp["test_ip"],
                         "--port", str(port), "--robot", r,
                         "--csv", str(self.log_dir / f"sensors_{self.run_id}_{r}.csv")],
                        f"/tmp/sensor_coll_{r}.log")
            self._popen(["ip", "netns", "exec", sp["ns"], sys.executable,
                         str(SENS / "sensor_forwarder.py"), "--robot", r, "--dst", sp["test_ip"],
                         "--port", str(port), "--src-ip", sp["ue_ip"]],
                        f"/tmp/sensor_fwd_{r}.log", sudo=True)
        self._popen([sys.executable, str(SENS / "sensor_relay.py"), "--world", self.world,
                     "--robots", ",".join(self.robots)], "/tmp/sensor_relay.log")

    def stop(self):
        for p in self.procs:
            try:
                os.killpg(p.pid, 15)
            except Exception:
                pass
        # forwarders run as root under sudo: their group is root's
        if self.sudo:
            subprocess.run(["sudo", "-S", "-p", "", "pkill", "-f", "sensors/sensor_forwarder.py"],
                           input=(self.sudo + "\n").encode(), capture_output=True)
