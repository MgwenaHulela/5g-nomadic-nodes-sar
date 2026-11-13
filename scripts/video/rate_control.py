"""Delay-based rate control for a robot's video encoder (sender side).

The same rules as scripts/adaptive_uplink_cap.py (validated 2026-11-11/12),
moved from a kernel shaper into the encoder, where a real low-latency video
sender (RTP/RTCP, WebRTC-style, SCReAM) puts them: the receiver reports the
one-way delay of the video's own packets, and the sender changes the
encoder's target rate. When the link weakens, the picture gets coarser but
frames keep arriving, and the backlog stays out of the OAI UE.

  queue delay = feedback one-way delay - its minimum over the last 60 s
  congested   = queue delay > 150 ms, or no feedback for 1 s (counted only
                once feedback has started: start-up is not congestion)
                -> rate *= 0.7, leave slow start, hold 2 s
  clean       = queue delay < 50 ms     -> every 2 s raise the rate:
                x2 in slow start (until the first cut), else x1.08
  rate in [50 kbit/s (the cap's floor), highest rung]; below the lowest
  ladder rung the sender drops frames (lower frame rate) to match it, as
  real encoders do when the link cannot carry even their lowest quality

Only the x1.08 step differs from the cap (+50 kbit/s there): the cap spans
0.05-1.6 Mb/s, this spans up to 8 Mb/s, where +50 kbit/s would need minutes.
A multiplicative step of this order is what delay-based video controllers
use. Uses only what a real sender can know: its own packets' delay as
reported by the receiver. Never the simulator's path loss.
"""
from collections import deque

CUT, HOLD_S, UP_EVERY_S, UP_MULT = 0.7, 2.0, 2.0, 1.08
HIGH_MS, LOW_MS, BASE_WIN_S, SILENT_S = 150.0, 50.0, 60.0, 1.0


class DelayRateController:
    def __init__(self, lo_kbps, hi_kbps, start_kbps=None, now=0.0):
        self.lo, self.hi = lo_kbps, hi_kbps
        self.rate = start_kbps if start_kbps is not None else lo_kbps
        self.slow = True
        self.t_cut = -1e9
        self.t_up = now
        self.t_fb = None                   # last feedback WITH delay samples
        self.owd = deque()                 # (t, owd_ms) for the 60 s baseline
        self.recent = deque()              # (t, owd_ms) for the last second
        self.qdelay = None
        self.action = "start"

    def feedback(self, now, owd_ms):
        """Receiver report: median one-way delay of the last window, or None
        when the window carried no video packets."""
        if owd_ms is None:
            return
        self.t_fb = now
        self.owd.append((now, owd_ms))
        self.recent.append((now, owd_ms))
        while self.owd and now - self.owd[0][0] > BASE_WIN_S:
            self.owd.popleft()

    def step(self, now):
        """Call often (every frame is fine). Returns the target rate, kbit/s."""
        while self.recent and now - self.recent[0][0] > 1.0:
            self.recent.popleft()
        base = min(v for _, v in self.owd) if self.owd else None
        med = sorted(v for _, v in self.recent)[len(self.recent) // 2] if self.recent else None
        self.qdelay = (med - base) if (med is not None and base is not None) else None
        silent = self.t_fb is not None and now - self.t_fb > SILENT_S
        self.action = "hold"
        if (silent or (self.qdelay is not None and self.qdelay > HIGH_MS)) \
                and now - self.t_cut >= HOLD_S:
            self.rate = max(self.lo, self.rate * CUT)
            self.slow = False
            self.t_cut = self.t_up = now
            self.action = "cut_silent" if silent else "cut"
        elif (not silent and self.qdelay is not None and self.qdelay < LOW_MS
              and now - self.t_cut >= HOLD_S and now - self.t_up >= UP_EVERY_S):
            new = min(self.hi, self.rate * (2.0 if self.slow else UP_MULT))
            self.action = ("up_x2" if self.slow else "up") if new > self.rate else "at_max"
            self.rate = new
            self.t_up = now
        return self.rate
