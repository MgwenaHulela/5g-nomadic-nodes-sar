#!/usr/bin/env python3
"""Sync-acquisition assist for OAI UEs in the radio simulator (15 Nov 2026).

Why: measured on stack s1 (scripts/mission/ue_recovery_test.py, 15 Nov):
an attached OAI UE holds the link up to ~30 dB path loss (Rician K 7 dB),
but once it has lost sync it only re-acquires the cell at <= 5 dB (K 7 dB)
or <= 10 dB (no fading), i.e. at a reported SINR of 30-35 dB. A 3GPP UE
detects the SSB at around -6 dB SNR, so re-acquisition in the emulator is
20-25 dB harder than holding the link, an emulator artefact: robots that
lost sync in a mission stayed lost for the rest of the run.

What: while a UE is searching (its log shows "synch Failed" / cell search)
AND its mean modelled downlink loss is within the range an attached UE
holds (LIMIT_*_DB below, from the ue_resilience_test.py hold sweep),
both its links get a clean channel (ASSIST_DB, no fading) until the UE has
re-synced plus HOLD_S, then the modelled channel is restored. A UE that is
searching in a real coverage hole (not eligible) gets no help: its outage
lasts as long as the hole does. Every assist is logged
(logs/sync_assist_log.csv) and the state is published for the watchdog
(/tmp/sync_state.json).
"""
import csv
import json
import os
import time
from datetime import datetime

SEARCH_MARKS = (b"synch Failed", b"Starting cell search", b"Starting re-sync detection")
SYNC_MARKS = (b"SINR =", b"UL harq", b"State = NR_RRC_CONNECTED")
ASSIST_DB = float(os.environ.get("SAR_ASSIST_DB", "5"))
# Eligibility = the mean loss at which an ATTACHED UE holds the link,
# measured 15 Nov (ue_resilience2_delta.txt, honest netns C2): K 7 dB holds
# 0 % loss at 28 dB, loses the link at 31 dB. The same limit is used under
# NLoS: the measured Rayleigh "hold limit" (~10 dB) is itself the
# re-acquisition artefact (a deep fade drops sync, then re-sync needs
# ~30 dB SINR), whereas a 3GPP UE rides out sub-second fades (N310/T310).
LIMIT_LOS_DB = float(os.environ.get("SAR_ACQ_MAX_LOS_DB", "28"))
LIMIT_NLOS_DB = float(os.environ.get("SAR_ACQ_MAX_NLOS_DB", "28"))
HOLD_S = 5.0          # keep the clean channel this long after re-sync (RACH, RRC re-establishment)
MAX_ASSIST_S = 60.0   # give up one assist after this; may start again later
STATE_FILE = "/tmp/sync_state.json"


class SyncAssist:
    def __init__(self, robots, log_of, log_path):
        self.robots = robots
        self.log_of = log_of
        self.pos = {}
        self.searching = {r: False for r in robots}
        self.search_since = {r: None for r in robots}
        self.synced_at = {r: None for r in robots}
        self.assist_since = {r: None for r in robots}
        self.n_assist = {r: 0 for r in robots}
        self.eligible = {r: False for r in robots}
        new = not os.path.exists(log_path)
        self.w = csv.writer(open(log_path, "a", newline="", buffering=1))
        if new:
            self.w.writerow(["timestamp", "robot", "event", "dl_mean_ploss_db", "los",
                             "limit_db", "searching_s", "assist_s"])
        for r in robots:                          # start at the end of each log
            try:
                self.pos[r] = os.path.getsize(log_of[r])
            except OSError:
                self.pos[r] = 0

    def _scan(self, r, now):
        try:
            size = os.path.getsize(self.log_of[r])
            if size < self.pos[r]:                # log restarted (UE relaunched)
                self.pos[r] = 0
            with open(self.log_of[r], "rb") as f:
                f.seek(self.pos[r])
                chunk = f.read(size - self.pos[r])
            self.pos[r] = size
        except OSError:
            return
        if not chunk:
            return
        s = max(chunk.rfind(m) for m in SEARCH_MARKS)
        k = max(chunk.rfind(m) for m in SYNC_MARKS)
        if s > k:
            if not self.searching[r]:
                self.search_since[r] = now
            self.searching[r] = True
            self.synced_at[r] = None
        elif k > s:
            if self.searching[r]:
                self.synced_at[r] = now
            self.searching[r] = False

    def step(self, r, dl_mean_ploss, los, now):
        """Returns True while the robot's links must get the clean channel."""
        self._scan(r, now)
        limit = LIMIT_LOS_DB if los else LIMIT_NLOS_DB
        eligible = bool(dl_mean_ploss is not None and dl_mean_ploss <= limit)  # numpy bool_ broke json.dump (15 Nov)
        self.eligible[r] = eligible
        a = self.assist_since[r]
        srch = round(now - self.search_since[r], 1) if self.search_since[r] else ""
        if a is None:
            if self.searching[r] and eligible:
                self.assist_since[r] = now
                self.n_assist[r] += 1
                self.w.writerow([datetime.now().isoformat(), r, "assist_start", round(dl_mean_ploss, 2),
                                 int(los), limit, srch, ""])
                return True
            return False
        done = (not self.searching[r] and self.synced_at[r] is not None and now - self.synced_at[r] >= HOLD_S)
        if done or now - a >= MAX_ASSIST_S:
            self.w.writerow([datetime.now().isoformat(), r, "assist_end_synced" if done else "assist_end_timeout",
                             "" if dl_mean_ploss is None else round(dl_mean_ploss, 2), int(los), limit, srch,
                             round(now - a, 1)])
            self.assist_since[r] = None
            if done:
                self.search_since[r] = None
            return False
        return True

    def publish(self):
        now = time.time()
        st = {r: {"searching": self.searching[r],
                  "searching_s": (now - self.search_since[r]) if self.searching[r] and self.search_since[r] else 0.0,
                  "assist": self.assist_since[r] is not None, "eligible": self.eligible[r],
                  "n_assist": self.n_assist[r], "t": now} for r in self.robots}
        tmp = STATE_FILE + ".tmp"
        try:  # never let the state file kill the channel bridge
            with open(tmp, "w") as f:
                json.dump(st, f, default=lambda o: o.item() if hasattr(o, "item") else str(o))
            os.replace(tmp, STATE_FILE)
        except Exception as e:
            print(f"  [SYNC_ASSIST] publish failed: {e}", flush=True)
