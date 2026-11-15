#!/usr/bin/env python3
"""At what signal level does an OAI UE that lost the cell RE-ACQUIRE it by
itself, without a restart? (15 Nov diagnosis, follows ue_resilience_test.py;
same preconditions: stack up, bridge stopped; C2 is measured through the
robot netns, which ensure_netns() enforces.)

Finding that motivated the sweep (15 Nov 04:45): a UE that lost sync stayed
in a "synch Failed / re-sync" loop for hours at 15 dB Rician K 7 dB (where an
attached UE holds with 0.4 % loss), but re-synced at once at 0 dB, no fading.

Per case: knock the UE out (LOSS_DB, Rayleigh) until C2 is lost, restore
the test level with the test fading, watch C2 for WATCH_S without touching
the UE process. Between cases the UE is brought back at 0 dB, no fading.

    python3 -u scripts/mission/ue_recovery_test.py delta > logs/ue_recovery_delta.txt
"""
import sys
import time

sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import ue_resilience_test as T            # noqa: E402

LOSS_DB = 60
LEVELS = [25, 20, 15, 10, 5]
FADES = {"AWGN": 0.0, "LoS_K7dB": 0.166}
KNOCK_MAX_S, WATCH_S, HOME_S = 60, 120, 90


def c2_ok():
    return T.ap.run_c2(T.ap.UE_IP_OF[T.MODEL])[1] < 100


def wait_for(pred, limit):
    t0 = time.time()
    while time.time() - t0 < limit:
        if pred():
            return round(time.time() - t0)
        time.sleep(1)
    return None


def home():
    T.set_channel(0, 0.0)
    return wait_for(c2_ok, HOME_S)


def main():
    T.ensure_netns()
    print(f"robot {T.ROB}: knock out at {LOSS_DB} dB Rayleigh, restore, watch {WATCH_S}s", flush=True)
    if home() is None:
        sys.exit("ABORT: UE has no C2 even at 0 dB AWGN")
    for fname, rf in FADES.items():
        for lv in LEVELS:
            T.set_channel(LOSS_DB, 1.0)
            lost = wait_for(lambda: not c2_ok(), KNOCK_MAX_S)
            if lost is None:
                print(f"[{fname}] {lv:2d} dB: could not knock the UE out in {KNOCK_MAX_S}s, skipped", flush=True)
                continue
            time.sleep(10)                                   # make sure sync is really lost
            T.set_channel(lv, rf)
            back = wait_for(c2_ok, WATCH_S)
            print(f"[{fname}] restore {lv:2d} dB: "
                  f"{'C2 back %ss after restore, no restart' % back if back is not None else 'NO recovery in %ss' % WATCH_S}"
                  f"; UE {'alive' if T.alive() else 'GONE'}", flush=True)
            if back is None and home() is None:
                print("   UE did not come back even at 0 dB AWGN; stopping", flush=True)
                print("done", flush=True)
                return
    home()
    print("done", flush=True)


if __name__ == "__main__":
    main()
