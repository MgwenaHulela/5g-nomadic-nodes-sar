"""DU MAC statistics per robot, from OAI's nrMAC_stats.log (rewritten by the
DU about once a second, in its working directory; each stack has a private
copy since 14 Nov, see scripts/stack_ns/stack_init.sh).

The file names UEs by RNTI, which changes on every re-attach; each robot's
own UE log names its RNTI ("UE 0 RNTI d326 stats ..."), so the mapping is
re-read from the UE logs whenever an unknown RNTI appears.

Per robot it returns: in_sync, PH (dB), average RSRP (dBm), CQI, RI; DL and
UL BLER, MCS and HARQ retransmission share (per-second deltas of the
cumulative dlsch/ulsch rounds), UL PRBs and SNR, UL DTX and errors (deltas),
and the DU-side goodputs.
"""
import os
import re
import time

STATS = os.path.join(os.environ.get("OAI_DIR", os.path.expanduser("~/oai_sar")), "nrMAC_stats.log")

R_HEAD = re.compile(r"UE RNTI (\w{4}) CU-UE-ID (\d+) (\S+) PH ([-\d]+) dB PCMAX ([-\d]+) dBm, average RSRP ([-\d]+)")
R_CQI = re.compile(r"UE (\w{4}): CQI (\d+), RI (\d+)")
R_DL = re.compile(r"UE (\w{4}): dlsch_rounds (\d+)/(\d+)/(\d+)/(\d+), dlsch_errors (\d+), pucch0_DTX (\d+).*?BLER ([\d.]+) MCS \(\d+\) (\d+).*?goodput ([\d.]+)")
R_UL = re.compile(r"UE (\w{4}): ulsch_rounds (\d+)/(\d+)/(\d+)/(\d+), ulsch_errors (\d+), ulsch_DTX (\d+), BLER ([\d.]+) MCS \(\d+\) (\d+).*?NPRB (\d+)\s+SNR ([-\d.]+).*?goodput ([\d.]+)")
R_UE_RNTI = re.compile(rb"RNTI ([0-9a-f]{4})")


def _tail(path, n=300_000):
    try:
        with open(path, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - n))
            return f.read()
    except OSError:
        return b""


class MacStats:
    def __init__(self, robots, ue_logs):
        self.robots = list(robots)
        self.ue_logs = dict(ue_logs)
        self.rnti_of = {}                       # robot -> rnti
        self.prev = {}                          # rnti -> cumulative counters
        self.last_map = 0.0

    def _refresh_map(self):
        for r in self.robots:
            m = R_UE_RNTI.findall(_tail(self.ue_logs[r]))
            if m:
                self.rnti_of[r] = m[-1].decode()
        self.last_map = time.time()

    def read(self):
        """{robot: {...}} for robots whose RNTI is in the current file."""
        try:
            txt = open(STATS).read()
        except OSError:
            return {}
        ues = {}
        for m in R_HEAD.finditer(txt):
            ues[m.group(1)] = {"cu_ue_id": int(m.group(2)), "in_sync": int(m.group(3) == "in-sync"),
                               "ph_db": int(m.group(4)), "rsrp_dbm": int(m.group(6))}
        for m in R_CQI.finditer(txt):
            ues.setdefault(m.group(1), {}).update(cqi=int(m.group(2)), ri=int(m.group(3)))
        cum = {}
        for m in R_DL.finditer(txt):
            u = ues.setdefault(m.group(1), {})
            u.update(dl_bler=float(m.group(8)), dl_mcs=int(m.group(9)), dl_goodput_mbps=float(m.group(10)))
            cum.setdefault(m.group(1), {}).update(
                dl_r=[int(m.group(i)) for i in range(2, 6)], dl_err=int(m.group(6)), dl_dtx=int(m.group(7)))
        for m in R_UL.finditer(txt):
            u = ues.setdefault(m.group(1), {})
            u.update(ul_bler=float(m.group(8)), ul_mcs=int(m.group(9)), ul_nprb=int(m.group(10)),
                     ul_snr_db=float(m.group(11)), ul_goodput_mbps=float(m.group(12)))
            cum.setdefault(m.group(1), {}).update(
                ul_r=[int(m.group(i)) for i in range(2, 6)], ul_err=int(m.group(6)), ul_dtx=int(m.group(7)))
        # per-second deltas of the cumulative HARQ counters
        for rnti, c in cum.items():
            p = self.prev.get(rnti)
            u = ues[rnti]
            if p and "dl_r" in c and "dl_r" in p:
                d = [a - b for a, b in zip(c["dl_r"], p["dl_r"])]
                tot = sum(d)
                u["dl_retx_share"] = round((tot - d[0]) / tot, 4) if tot > 0 else None
                u["dl_err_d"] = c["dl_err"] - p["dl_err"]
            if p and "ul_r" in c and "ul_r" in p:
                d = [a - b for a, b in zip(c["ul_r"], p["ul_r"])]
                tot = sum(d)
                u["ul_retx_share"] = round((tot - d[0]) / tot, 4) if tot > 0 else None
                u["ul_err_d"] = c["ul_err"] - p["ul_err"]
                u["ul_dtx_d"] = c["ul_dtx"] - p["ul_dtx"]
        self.prev = cum
        if any(rn not in self.rnti_of.values() for rn in ues) and time.time() - self.last_map > 5:
            self._refresh_map()
        out = {}
        for r in self.robots:
            rn = self.rnti_of.get(r)
            if rn in ues:
                out[r] = dict(ues[rn], rnti=rn)
        return out


FIELDS = ["rnti", "in_sync", "ph_db", "rsrp_dbm", "cqi", "ri", "dl_bler", "dl_mcs", "dl_retx_share",
          "dl_err_d", "ul_bler", "ul_mcs", "ul_nprb", "ul_snr_db", "ul_retx_share", "ul_err_d",
          "ul_dtx_d", "dl_goodput_mbps", "ul_goodput_mbps"]
