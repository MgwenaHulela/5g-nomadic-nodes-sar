#!/usr/bin/env python3
"""OAI UE resilience vs downlink loss and fading (14 Nov diagnosis).

Run INSIDE a stack whose full stack is up (any flat world, robots near home),
with the channel bridge STOPPED (this script drives the channel itself).
For one robot it sets DL (UE telnet) and UL (DU telnet) path loss and the
fading (riceanf: 0.166 = Rician K 7 dB LoS, 1.0 = Rayleigh NLoS), then:

  hold  : with the UE attached, hold each level HOLD_S; record whether the
          UE process survives and the C2 ping (to the UE IP) answers
  attach: kill and relaunch the UE at each level; record whether it gets a
          PDU session (TUN) within ATTACH_S

    python3 scripts/mission/ue_resilience_test.py delta > /tmp/resilience.txt
"""
import os
import socket
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import auto_patrol as ap                     # noqa: E402
ap.REATTACH_TIMEOUT_S = 120.0                # test: fail an attach after 2 min, not 6

ROB = sys.argv[1] if len(sys.argv) > 1 else "delta"
MODEL = f"sar_ground_{ROB}"
LEVELS = [int(x) for x in os.environ.get("RES_LEVELS", "15,20,25,30,35,40").split(",")]
HOLD_ONLY = os.environ.get("RES_HOLD_ONLY") == "1"   # skip the attach sweep
FADES = {"LoS_K7dB": 0.166, "NLoS_Rayleigh": 1.0}
FORGETF = {}                                  # per fade; default 0.9999 (slow fading)
if os.environ.get("RES_FADES"):               # name:riceanf:forgetf,...
    FADES, FORGETF = {}, {}
    for item in os.environ["RES_FADES"].split(","):
        n, rf_, ff_ = item.split(":")
        FADES[n], FORGETF[float(rf_)] = float(rf_), float(ff_)
HOLD_S, ATTACH_S = 45, 90
UE_PORT = {"alpha": 9092, "bravo": 9093, "charlie": 9094, "delta": 9095}[ROB]
UL_IDX = {"alpha": 1, "bravo": 2, "charlie": 3, "delta": 4}[ROB]


def telnet(port, cmds):
    try:
        s = socket.create_connection(("127.0.0.1", port), timeout=3)
        for c in cmds:
            s.sendall((c + "\n").encode())
            time.sleep(0.15)
        s.close()
        return True
    except OSError:
        return False


def set_channel(ploss, riceanf):
    ff = FORGETF.get(riceanf, 0.9999)
    ue = telnet(UE_PORT, [f"channelmod modify 0 ploss {-ploss:.2f}", f"channelmod modify 0 riceanf {riceanf}",
                          f"channelmod modify 0 forgetf {ff}"])
    du = telnet(9091, [f"channelmod modify {UL_IDX} ploss {-ploss:.2f}", f"channelmod modify {UL_IDX} riceanf {riceanf}",
                       f"channelmod modify {UL_IDX} forgetf {ff}"])
    return ue, du


def alive():
    return subprocess.run(["pgrep", "-f", ap.UE_CONF[MODEL]], capture_output=True).returncode == 0


def ensure_netns():
    """C2 is only honest when every TUN sits in its robot netns (else the UE
    IP is a local address and the ping is answered by loopback). Move them
    there and refuse to measure otherwise (15 Nov: first runs were loopback)."""
    ok, d = ap._rehome_tuns("resilience test", robots=list(ap.ROBOTS))
    bad = [r for r in ap.ROBOTS if not ap._tun_present(ap.ROBOT_SPEC[r]["tun"], ap.ROBOT_SPEC[r]["ns"])]
    if bad:
        sys.exit(f"ABORT: TUN not in its netns for {bad} ({d})")
    print(f"netns OK ({d})", flush=True)


def c2():
    return ap.run_c2(ap.UE_IP_OF[MODEL])[1]           # loss %


def main():
    ensure_netns()
    print(f"robot {ROB}: hold {HOLD_S}s / attach {ATTACH_S}s per level", flush=True)
    for fname, rf in FADES.items():
        set_channel(0, 0.0)                         # a lost UE re-syncs at 0 dB AWGN (15 Nov)
        t0 = time.time()
        while c2() >= 100 and time.time() - t0 < 90:
            time.sleep(1)
        if c2() >= 100:
            ok, d = ap.reattach_ue(MODEL)
            print(f"[{fname}] baseline re-attach: {ok} {d}", flush=True)
        for lv in LEVELS:
            set_channel(lv, rf)
            t0, losses, died = time.time(), [], None
            while time.time() - t0 < HOLD_S:
                if not alive():
                    died = round(time.time() - t0)
                    break
                losses.append(c2())
            print(f"[{fname}] HOLD  {lv:2d} dB: UE {'DIED after %ss' % died if died is not None else 'alive'}, "
                  f"C2 loss mean {sum(losses) / max(len(losses), 1):5.1f}% "
                  f"({sum(1 for x in losses if x < 100)}/{len(losses)} probes answered)", flush=True)
            if died is not None or (losses and min(losses) >= 100):
                break
        if HOLD_ONLY:
            continue
        base_args = list(ap.UE_ARGS)
        for lv in LEVELS:
            set_channel(lv, rf)                     # the gNB/DU side (UL) at the test level
            # the relaunched UE STARTS at the test level (config ploss_dB =
            # gain, as the bridge sends it), and a helper re-applies the
            # fading type through telnet as soon as the new UE's telnet is up
            ap.UE_ARGS = base_args + [f"--channelmod.modellist_ue_{ROB}.[0].ploss_dB", f"{-lv}"]
            stop = [False]

            def keep_fading():
                while not stop[0]:
                    telnet(UE_PORT, [f"channelmod modify 0 riceanf {rf}", "channelmod modify 0 forgetf 0.9999"])
                    time.sleep(1.0)
            import threading
            th = threading.Thread(target=keep_fading, daemon=True)
            th.start()
            t0 = time.time()
            ok, d = ap.reattach_ue(MODEL)
            stop[0] = True
            ap.UE_ARGS = base_args
            print(f"[{fname}] ATTACH {lv:2d} dB: {'attached' if ok else 'FAILED'} in {time.time() - t0:.0f}s ({d})",
                  flush=True)
            if not ok:
                break
        set_channel(10, rf)
    print("done", flush=True)


if __name__ == "__main__":
    main()
