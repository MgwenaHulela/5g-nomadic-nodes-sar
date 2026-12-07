# Cell capacity test (2026-11-14)

This test fills the paper's capacity TODO. It was run on the lab PC with the
open-field stack: the UAV hovered at (0, 0, 40 m), and there was no auto_patrol,
no uplink cap and no video. Each test was a TCP iperf3 uplink flow, sent from
each robot's own network namespace to that robot's server.

| Item | Location |
|---|---|
| Scripts | `scripts/capacity_test.py` (run), `scripts/capacity_analyse.py` (scoring) |
| Data | `logs/capacity_20261114_130934/` |

## How it was scored

All rates are taken at the receiver, from the iperf3 server logs
(`server/iperfsrv_*_5201.log`, copied from `/tmp` after the test). Each server
entry is matched to its client file by the data socket's port. Steady state
means intervals starting 12 s or more into the flow, because TCP takes about
10 s to ramp up over this link.

The clients' own summaries are not used. In 11 of the 21 saturation flows, the
end-of-test exchange missed the client's timeout ("client has terminated"),
and a missed summary reads as 0 Mb/s. The server logs show that every one of
those flows delivered data for the full 30 s.

## Saturation: 1, 2 and 4 robots sending at once, 3 repeats

| Robots sending | Total, mean Mb/s | Total, range | Per robot (mean) |
|---|---|---|---|
| 1 | 14.5 | 12.3–18.9 | 14.5 |
| 2 | 12.8 | 11.0–15.1 | 6.4 |
| 4 | 14.2 | 13.5–14.7 | 3.5 (range 3.3–4.6) |

Throughout every test:
- Every sending UE was scheduled at the top of the table: MCS 28, Qm 6
  (64-QAM), NPRB 106, SNR about 22 dB, BLER 0.
- The emulator's radio thread (`ru_thread`) used 94 % of one core, with any
  number of robots. The next busiest threads were L1_tx (11 %) and L1_rx (5 %).

**The cell's total uplink is about 14 Mb/s, set by the emulator, not the
radio.** It is shared about equally between the robots that are sending. This
replaces the 20 Oct figure of 18 Mb/s. That number was only in the notes, with
no surviving log.

## Path-loss sweep: alpha only

The UAV was moved away from alpha at 40 m altitude, and `channel_bridge.py`
raised alpha's uplink path loss. Each step is one 15-s flow.

| Horizontal distance | Path loss sent by the bridge | Mean Mb/s (whole flow) | Median UL MCS | BLER |
|---|---|---|---|---|
| 0 m | 0.0 dB | 9.3 | 22.5 | 0 |
| 40 m | 3.5 dB | 9.5 | 18 | 0 |
| 80 m | 14.4 dB | 13.5 | 22.5 | 0.02 |
| 120 m | 23.3 dB | 2.1 | 4 | 0.09 |
| 160 m | 28.0 dB | 1.3 | 2 | 0.09 |
| 200 m | 31.4 dB | 1.1 | 2 | 0.06 |
| 250 m | 33.3 dB | 0 (connected, nothing delivered) | 0 | 0.99 |
| 300 m | 35.6 dB | no connection | 0 | 1.0 |
| 350 m | 37.2 dB | no connection | – | – |

The 15-s flows include the TCP ramp-up, so the low-loss rows understate the
link. The shape is the result: the rate holds to about 14 dB, collapses
between 14 and 23 dB, and stalls at 33 dB. Beyond about 28 dB, one robot alone
could not carry a 1.5 Mb/s video feed.

Caveat: the SNR the gNB reports stays near 19–22 dB while the path loss rises,
yet the MCS and BLER track the loss. The paper therefore quotes the bridge's
path loss and the MCS, not the gNB's SNR figure.
