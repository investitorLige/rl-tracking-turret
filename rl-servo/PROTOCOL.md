# Camera sender contract, version 1

One 48-byte packet per new detection result, roughly 5 Hz with variable timing.
All multibyte values are little-endian; floats are IEEE754 binary32. Serialize
fields explicitly, never send a compiler-dependent C struct layout.

| Offset | Bytes | Field |
| --- | --- | --- |
| 0 | 2 | ASCII `RS` |
| 2 | 1 | Protocol version, 1 |
| 3 | 1 | Visibility: exactly 0 or 1 |
| 4 | 4 | Sender session/boot ID, u32 |
| 8 | 4 | Sequence, u32, increments for every result including target loss |
| 12 | 4 | Selected target ID, u32 |
| 16 | 8 | Camera capture timestamp, monotonic u64 microseconds |
| 24 | 4 | Capture-to-send duration, u32 microseconds |
| 28 | 4 | Error X, finite f32 in [-1,1] |
| 32 | 4 | Error Y, finite f32 in [-1,1] |
| 36 | 4 | Detection confidence, finite f32 in [0,1] |
| 40 | 4 | Reserved, zero |
| 44 | 4 | IEEE CRC32 of bytes 0..43 |

CRC uses reflected polynomial 0xEDB88320, initial 0xFFFFFFFF and final bitwise
inversion. This is the same as the standard CRC32/ISO-HDLC convention.
`src/communication/protocol.rs` is the canonical encoder/decoder; tests roundtrip
and reject malformed packets. Length must be exactly 48, including the checksum.

```
error_x = clamp((bbox_center_x - width/2) / (width/2), -1, 1)
error_y = clamp((bbox_center_y - height/2) / (height/2), -1, 1)
```

Positive X means right; positive Y means down. Use the actual camera image's
orientation after any configured mirror/flip. Select one person consistently;
change target ID whenever identity changes or a lost person is newly acquired.
Do not label bounding-box array index as persistent identity. Keep the same
session until reboot or sender timebase reset, then choose a fresh session ID.
The receiver remembers four retired sessions to reject short-term replay after
reboot. Long-term session replay protection and authenticated encryption are
not implemented; source MAC filtering is configuration, not authentication.

Timestamp at capture, before inference; measure capture-to-send immediately
before ESP-NOW transmission, including inference/preprocessing/queue delay. Never
transmit a backlog. Capture-to-send duration above 500 ms is rejected by default.
Clock rates are assumed reasonably accurate for differentiating local sender
samples; no shared epoch is assumed. Capture timestamps must increase strictly
within a session. Sequence comparisons allow normal u32 wrap and assume fewer
than 2^31 skipped frames between accepted packets.

Send visibility=0 when no target is available, confidence=0 and finite errors
(preferably zero). Target ID may be zero on a loss report. Stop reusing the old
target ID when reacquiring an unrelated detection. An absent packet is not the
same thing as an explicit target-loss measurement. The receiver drops pending
transitions on session change or target identity change, resets derivatives on
loss/reacquisition, and never differentiates across those boundaries.

Sender and receiver must share `WIFI_CHANNEL`; configure `PEER_MAC` on the
receiver using the camera board's actual ESP-NOW Wi-Fi source MAC. The 48-byte
payload fits transport ESP-NOW v1 and v2. No camera capture, model invocation or
network sender is implemented in this receiver project.

## Camera status query

The stepper receiver's USB command `cam status` sends an 8-byte unicast
request with ASCII `CQ01` followed by a little-endian u32 request token.
The camera replies with a 32-byte unicast packet:

| Offset | Field |
| --- | --- |
| 0 | ASCII `CR01` |
| 4 | Echoed request token |
| 8 | Camera uptime in milliseconds |
| 12 | Sequence of the last attempted detection packet |
| 16 | Detection transmit attempts |
| 20 | Successful detection send callbacks |
| 24 | Failed detection send callbacks |
| 28 | Last transmitted target visibility (0 or 1) |

Integer fields are little-endian u32. Both devices filter by configured peer
MAC. The receiver waits up to two seconds for a matching reply after the
request send completes. Status packets use the same channel as detections
and do not enter the tracking controller.
