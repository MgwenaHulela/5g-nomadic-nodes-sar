#!/usr/bin/env python3
"""PX4 flight for the UAV gNB (SAR_UAV=px4): the real x500 under PX4 SITL
replaces the teleported static model.

Used two ways:
  * start_full_stack.sh:  python3 scripts/uav_px4.py takeoff --alt 40
    (configures PX4, takes off, leaves it holding over home, exits)
  * auto_patrol.py:       uav = Px4Uav(...); uav.goto(x, y, z) instead of
    gz set_pose teleports, from a thread-safe, blocking API.

Coordinates: callers use Gazebo world ENU (x east, y north, z up, metres).
PX4 works in local NED from where it booted (home = the spawn point):
north = y - hy, east = x - hx, down = -(z - hz).

MAVLink: PX4 gets a dedicated link on UDP 14600 (PX4) <-> 14601 (ground),
started by start_full_stack.sh. scripts/f1_delay.sh delays this port pair
with F1, so commands and telemetry cross the same simulated UAV-to-ground
midhaul as the CU/DU traffic.

Battery (realistic, user's choice 13 Nov): PX4's simulated battery drains
linearly while armed over SAR_PX4_ENDURANCE_MIN and refills when disarmed
(battery_simulator.cpp), which is a battery swap. Below SAR_PX4_SWAP_PCT the
drone flies home, lands, waits SAR_PX4_SWAP_S on the ground (the swap), takes
off again and resumes its last target. goto() blocks across a swap. PX4's own
low/critical battery failsafes stay as a backstop.

Every second a row goes to the telemetry CSV: ENU position and velocity,
battery, flight mode, armed/in-air, target and distance to it, swap state.
"""
import argparse
import asyncio
import csv
import json
import math
import os
import sys
import threading
import time
import warnings
from datetime import datetime, timezone

# The classic MAVSDK API (mavsdk<4) and the protobuf it needs live in a
# private folder (pip install --target .px4_pylib "mavsdk<4"): on the normal
# path that protobuf (7.x) breaks Gazebo's python bindings (need <= 3.20),
# which killed the channel bridge on 14 Nov. So never import this module
# from a process that uses gz.* — auto_patrol talks to it through
# scripts/uav_px4_client.py, which runs `uav_px4.py serve` as a child.
_PYLIB = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".px4_pylib")
if os.path.isdir(_PYLIB):
    sys.path.insert(0, _PYLIB)
warnings.filterwarnings("ignore", category=FutureWarning)
from mavsdk import System                                  # noqa: E402
from mavsdk.offboard import OffboardError, PositionNedYaw  # noqa: E402

MAV_URL = os.environ.get("SAR_PX4_MAV_URL", "udpin://0.0.0.0:14601")
ENDURANCE_MIN = float(os.environ.get("SAR_PX4_ENDURANCE_MIN", "120"))  # user choice 14 Nov: ~2 h (hybrid/large SAR drone; a stock x500 battery cannot)
SWAP_PCT = float(os.environ.get("SAR_PX4_SWAP_PCT", "25"))             # reserve to fly home
SWAP_S = float(os.environ.get("SAR_PX4_SWAP_S", "180"))                # [assumption]
# PX4's local frame starts where it booted: the launch pad. On flat worlds
# the pad is at home (0, 0, 0). On a real-terrain site the launcher puts a
# level pad on the nearest flat spot to home (a team does not launch from a
# 50-degree slope) and writes it to /tmp/sar_px4/launch.json; SAR_PX4_HOME_Z
# alone (pad at home) is still honoured. Positions passed in are absolute
# site ENU; the hover point over home is ground(0, 0) + altitude.
LAUNCH_JSON = "/tmp/sar_px4/launch.json"


def _home_ground():
    # The launcher records the ground under home with the pad: a process that
    # lacks SAR_WORLD must not fall back to 0 m on a mountain (a test on
    # Platteklip did, 14 Nov, and flew the drone into the slope).
    try:
        return float(json.load(open(LAUNCH_JSON))["home_ground_z"])
    except (OSError, ValueError, KeyError):
        pass
    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from site_ground import ground_z
        return ground_z(0.0, 0.0)
    except Exception:
        return 0.0


def _launch_pad():
    try:
        j = json.load(open(LAUNCH_JSON))
        return (float(j["x"]), float(j["y"]), float(j["z"]))
    except (OSError, ValueError, KeyError):
        pass
    if "SAR_PX4_HOME_Z" in os.environ:
        return (0.0, 0.0, float(os.environ["SAR_PX4_HOME_Z"]))
    return (0.0, 0.0, _home_ground())


HOME_ENU = _launch_pad()          # PX4 origin = the pad (battery swaps land here)
HOME_GROUND_Z = _home_ground()    # ground under the hover point at home
TOL_M, SETTLE_MS = 1.5, 0.5


def px4_params():
    """Parameters set at configure(); returned so run_setup can record them."""
    return {
        "SIM_BAT_DRAIN": ENDURANCE_MIN * 60.0,   # s from full to empty while armed
        "SIM_BAT_MIN_PCT": 0.0,                  # SITL default 50 % would never run low
        "NAV_DLL_ACT": 0,                        # no action on GCS link loss: the
                                                 # mission keeps flying on a delayed link
    }


class Px4Uav:
    def __init__(self, url=MAV_URL, home=HOME_ENU, telemetry_csv=None, log=print):
        self.home = home
        self.log = log
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        import socket
        with socket.socket() as _s:          # own mavsdk_server port: the default 50051 is shared, and a
            _s.bind(("127.0.0.1", 0))      # leftover server from bring-up hijacked a run (15 Nov)
            _port = _s.getsockname()[1]
        self.drone = System(port=_port)
        self._recovering = False
        self._off_since = None
        self.recoveries = 0
        self.state = "init"           # init | flying | swap_return | swap_ground | swap_takeoff
        self.target = None            # ENU target of the last goto
        self.flying_ok = None         # asyncio.Event, set while not swapping
        self.telem = {}
        self.swaps = 0
        self._csv = None
        self._call(self._connect(url), 120)
        if telemetry_csv:
            new = not os.path.exists(telemetry_csv)
            self._csv_f = open(telemetry_csv, "a", newline="")
            self._csv = csv.writer(self._csv_f)
            if new:
                self._csv.writerow(["timestamp", "x_m", "y_m", "z_m", "vx_ms", "vy_ms", "vz_ms",
                                    "speed_ms", "battery_pct", "flight_mode", "armed", "in_air",
                                    "target_x", "target_y", "target_z", "dist_to_target_m",
                                    "state", "swaps"])
        asyncio.run_coroutine_threadsafe(self._telemetry_task(), self.loop)

    # ── plumbing ──────────────────────────────────────────────────────────
    def _call(self, coro, timeout=None):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    def ned(self, x, y, z):
        hx, hy, hz = self.home
        return y - hy, x - hx, -(z - hz)

    def enu(self, n, e, d):
        hx, hy, hz = self.home
        return e + hx, n + hy, -d + hz

    async def _first(self, gen, t=5.0):
        async def one():
            async for v in gen:
                return v
        return await asyncio.wait_for(one(), t)

    async def _connect(self, url):
        await self.drone.connect(system_address=url)
        async for s in self.drone.core.connection_state():
            if s.is_connected:
                break
        async for h in self.drone.telemetry.health():
            if h.is_global_position_ok and h.is_home_position_ok and h.is_local_position_ok:
                break
        self.flying_ok = asyncio.Event()
        self.log(f"[px4] connected on {url}, estimator healthy")

    # ── telemetry ─────────────────────────────────────────────────────────
    async def _telemetry_task(self):
        async def follow(gen, key, f):
            async for v in gen:
                self.telem[key] = f(v)
        d = self.drone.telemetry
        for gen, key, f in ((d.position_velocity_ned(), "pv", lambda v: v),
                            (d.battery(), "bat", lambda v: v.remaining_percent),
                            (d.flight_mode(), "mode", str),
                            (d.armed(), "armed", bool),
                            (d.in_air(), "in_air", bool)):
            asyncio.ensure_future(follow(gen, key, f))
        while True:
            await asyncio.sleep(1.0)
            pv = self.telem.get("pv")
            if not pv:
                continue
            x, y, z = self.enu(pv.position.north_m, pv.position.east_m, pv.position.down_m)
            vx, vy, vz = pv.velocity.east_m_s, pv.velocity.north_m_s, -pv.velocity.down_m_s
            tgt = self.target
            dist = math.dist((x, y, z), tgt) if tgt else None
            self.telem["enu"] = (x, y, z)
            bat = self.telem.get("bat")
            # PX4 leaves offboard on a failsafe (offboard loss -> Return when the
            # midhaul drops). Once commands get through again, take back control.
            mode = str(self.telem.get("mode", ""))
            if self.state == "flying" and not self._recovering and mode and "OFFBOARD" not in mode:
                self._off_since = self._off_since or time.time()
                if time.time() - self._off_since > 3.0:
                    self._recovering = True
                    asyncio.ensure_future(self._recover(mode))
            else:
                self._off_since = None
            if self.state == "flying" and bat is not None and bat <= SWAP_PCT:
                self.state = "swap_return"         # claim it before the task starts
                asyncio.ensure_future(self._swap())
            if self._csv:
                t3 = [f"{v:.1f}" for v in tgt] if tgt else ["", "", ""]
                self._csv.writerow([datetime.now(timezone.utc).isoformat(),
                                    f"{x:.2f}", f"{y:.2f}", f"{z:.2f}",
                                    f"{vx:.2f}", f"{vy:.2f}", f"{vz:.2f}",
                                    f"{math.hypot(vx, vy):.2f}",
                                    f"{self.telem.get('bat', float('nan')):.1f}",
                                    self.telem.get("mode", ""), int(self.telem.get("armed", 0)),
                                    int(self.telem.get("in_air", 0)), *t3,
                                    "" if dist is None else f"{dist:.2f}",
                                    self.state, self.swaps])
                self._csv_f.flush()

    def position(self):
        """Latest ENU position from PX4's estimate (None before the first fix)."""
        return self.telem.get("enu")

    def battery_pct(self):
        return self.telem.get("bat")

    # ── flight ────────────────────────────────────────────────────────────
    async def _configure(self):
        for k, v in px4_params().items():
            if isinstance(v, int):
                await self.drone.param.set_param_int(k, v)
            else:
                await self.drone.param.set_param_float(k, float(v))
        self.log(f"[px4] params {px4_params()}")

    async def _engage(self):
        """Take over an airborne drone (PX4 holding after the launcher's
        takeoff): stream its current position, enter offboard."""
        pv = await self._first(self.drone.telemetry.position_velocity_ned())
        await self.drone.offboard.set_position_ned(
            PositionNedYaw(pv.position.north_m, pv.position.east_m, pv.position.down_m, 0))
        await self.drone.offboard.start()
        self.state = "flying"
        self.flying_ok.set()
        self.log("[px4] engaged: offboard from current position")

    async def _recover(self, mode):
        """Back to offboard after a failsafe; take off again if PX4 landed."""
        try:
            self.flying_ok.clear()
            self.recoveries += 1
            if not self.telem.get("in_air"):
                self.log(f"[px4] recovery #{self.recoveries}: landed in {mode}, taking off again")
                for _ in range(60):                     # PX4 auto-disarms after landing
                    if not self.telem.get("armed"):
                        break
                    await asyncio.sleep(1.0)
                await self._takeoff(40.0, release=False)
            else:
                self.log(f"[px4] recovery #{self.recoveries}: in {mode}, re-entering offboard")
                pv = await self._first(self.drone.telemetry.position_velocity_ned())
                await self.drone.offboard.set_position_ned(
                    PositionNedYaw(pv.position.north_m, pv.position.east_m, pv.position.down_m, 0))
                await asyncio.wait_for(self.drone.offboard.start(), 10.0)
            self.state = "flying"
            self.log(f"[px4] recovery #{self.recoveries} done")
        except Exception as e:                           # noqa: BLE001  (link still down: retry)
            self.log(f"[px4] recovery #{self.recoveries} failed: {e}")
            await asyncio.sleep(5.0)
        finally:
            if self.state == "flying":
                self.flying_ok.set()
            self._recovering = False

    async def _takeoff(self, alt, release=True):
        await self.drone.action.set_takeoff_altitude(float(alt))
        await self.drone.action.arm()
        await self.drone.action.takeoff()
        t = time.time()
        async for p in self.drone.telemetry.position():
            if p.relative_altitude_m > alt - 1.5:
                break
            if time.time() - t > 90:
                raise RuntimeError(f"takeoff stuck at {p.relative_altitude_m:.1f} m")
        pv = await self._first(self.drone.telemetry.position_velocity_ned())
        await self.drone.offboard.set_position_ned(
            PositionNedYaw(pv.position.north_m, pv.position.east_m, pv.position.down_m, 0))
        try:
            await self.drone.offboard.start()
        except OffboardError as e:
            raise RuntimeError(f"offboard start failed: {e}")
        if release:
            self.state = "flying"
            self.flying_ok.set()
        self.log(f"[px4] airborne at {alt:.0f} m in {time.time() - t:.0f} s, offboard")

    async def _fly(self, x, y, z, timeout):
        n, e, d = self.ned(x, y, z)
        await self.drone.offboard.set_position_ned(PositionNedYaw(n, e, d, 0))
        t = time.time()
        while time.time() - t < timeout:
            pv = self.telem.get("pv")
            if pv:
                err = math.dist((pv.position.north_m, pv.position.east_m, pv.position.down_m),
                                (n, e, d))
                v = math.hypot(pv.velocity.north_m_s, pv.velocity.east_m_s)
                if err < TOL_M and v < SETTLE_MS:
                    return True
            await asyncio.sleep(0.2)
        return False

    async def _goto(self, x, y, z, timeout):
        while True:
            await self.flying_ok.wait()
            self.target = (x, y, z)
            ok = await self._fly(x, y, z, timeout)
            if self.flying_ok.is_set():       # not interrupted by a battery swap
                return ok

    async def _swap(self):
        bat = self.telem.get("bat", 0.0)
        self.swaps += 1
        resume = self.target or self.position()
        self.log(f"[px4] battery {bat:.0f}% <= {SWAP_PCT:.0f}%: swap #{self.swaps} — flying home")
        self.flying_ok.clear()
        alt = self.position()[2] if self.position() else 40.0
        await self._fly(self.home[0], self.home[1], alt, 300)
        await self.drone.offboard.stop()
        await self.drone.action.land()
        async for a in self.drone.telemetry.armed():
            if not a:                          # PX4 auto-disarms after landing
                break
        self.state = "swap_ground"
        self.log(f"[px4] landed; battery swap {SWAP_S:.0f} s")
        await asyncio.sleep(SWAP_S)
        self.state = "swap_takeoff"
        # takeoff altitude is RELATIVE to the pad; resume[2] is absolute
        # (on a site, hundreds of metres): climb to the resume height above
        # the pad, not to its absolute value.
        await self._takeoff(max(10.0, resume[2] - self.home[2]) if resume else 40.0, release=False)
        if resume:
            await self._fly(*resume, 300)
        self.state = "flying"
        self.flying_ok.set()                   # goto() callers resume now
        self.log(f"[px4] swap #{self.swaps} done, battery {self.telem.get('bat', 0):.0f}%")

    # ── blocking API for threads ──────────────────────────────────────────
    def configure(self):
        self._call(self._configure(), 30)

    def engage(self):
        self._call(self._engage(), 30)

    def takeoff(self, alt=40.0):
        self._call(self._takeoff(alt), 150)

    def goto(self, x, y, z, timeout=300.0):
        """Fly to ENU (x, y, z); blocks (across battery swaps). Returns the
        ENU position actually reached (PX4's estimate)."""
        self._call(self._goto(x, y, z, timeout))
        return self.position()

    def land(self):
        async def _land():
            try:
                await self.drone.offboard.stop()
            except Exception:
                pass
            await self.drone.action.land()
        self._call(_land(), 30)


def serve(telemetry_csv):
    """JSON-lines server for uav_px4_client.py: one request per stdin line,
    one reply per stdout line. Log lines go to stderr."""
    out = sys.stdout
    sys.stdout = sys.stderr                     # keep stray prints off the protocol
    uav = Px4Uav(telemetry_csv=telemetry_csv,
                 log=lambda m: print(m, file=sys.stderr, flush=True))
    out.write(json.dumps({"ok": True, "ready": True}) + "\n"); out.flush()
    for line in sys.stdin:
        try:
            req = json.loads(line)
            cmd = req["cmd"]
            if cmd == "engage":
                uav.engage(); rep = {}
            elif cmd == "goto":
                rep = {"pos": uav.goto(req["x"], req["y"], req["z"],
                                       req.get("timeout", 300.0))}
            elif cmd == "pos":
                rep = {"pos": uav.position()}
            elif cmd == "battery":
                rep = {"battery": uav.battery_pct(), "swaps": uav.swaps, "state": uav.state}
            elif cmd == "quit":
                break
            else:
                raise ValueError(f"unknown cmd {cmd}")
            rep["ok"] = True
        except Exception as e:                  # report, keep serving
            rep = {"ok": False, "error": repr(e)}
        out.write(json.dumps(rep) + "\n"); out.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["takeoff", "status", "land", "serve"])
    ap.add_argument("--alt", type=float, default=40.0)
    ap.add_argument("--telemetry-csv", default=None)
    a = ap.parse_args()
    if a.cmd == "serve":
        serve(a.telemetry_csv)
        return
    uav = Px4Uav()
    if a.cmd == "takeoff":
        uav.configure()
        pad = uav.home
        # Climb above the pad to the hover height it will have over home, then
        # fly to the hover point over home (pad and home differ on sites).
        uav.takeoff(max(10.0, HOME_GROUND_Z + a.alt - pad[2]))
        if math.hypot(pad[0], pad[1]) > 0.5:
            print(f"[px4] launched from pad ({pad[0]:.1f}, {pad[1]:.1f}); flying to the hover point over home")
            uav.goto(0.0, 0.0, HOME_GROUND_Z + a.alt, 120)
        # Leave PX4 holding: offboard would time out once this process exits,
        # so hand back to PX4's own position hold.
        async def hold():
            await uav.drone.offboard.stop()
            await uav.drone.action.hold()
        uav._call(hold(), 20)
        print(f"[px4] holding over home at {a.alt:.0f} m, battery {uav.battery_pct()}")
    elif a.cmd == "status":
        time.sleep(2)
        print(f"[px4] pos {uav.position()} battery {uav.battery_pct()} {uav.telem.get('mode')}")
    else:
        uav.land()


if __name__ == "__main__":
    main()
