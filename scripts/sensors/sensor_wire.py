"""Wire format shared by the robot sensor streams (relay -> forwarder -> 5G ->
collector). Each sensor message (one LiDAR scan, one thermal frame, one
telemetry record) is split into packets of at most PKT_PAYLOAD bytes:

    magic(H)=0x5EA5  stream(B)  msg_id(I)  frag_idx(H)  frag_count(H)
    send_ts(d)  payload_len(H)  then payload_len bytes

A message counts as delivered only when all its fragments arrive, the same
rule the video collector applies to frames.
"""
import struct

MAGIC = 0x5EA5
HDR = struct.Struct("!HBIHHdH")
PKT_PAYLOAD = 1200
STREAMS = {1: "telemetry", 2: "lidar", 3: "thermal"}
STREAM_ID = {v: k for k, v in STREAMS.items()}
BASE_PORT = 5501            # robot i -> BASE_PORT + i (video uses 5401+)


def fragments(stream, msg_id, payload, ts):
    n = max(1, -(-len(payload) // PKT_PAYLOAD))
    for i in range(n):
        body = payload[i * PKT_PAYLOAD:(i + 1) * PKT_PAYLOAD]
        yield HDR.pack(MAGIC, stream, msg_id, i, n, ts, len(body)) + body
