# Disposable VPS camera preview prototype

Opt-in JPEG + detection metadata uploads. ESP32 inference stays local; the VPS
draws boxes. The default detector build has no preview source or runtime hooks.
This prototype is deliberately separate from future servo/RL firmware.

Git metadata is absent/read-only in the agent workspace, so no branch could be
created here. If Git is available in your normal shell, use
`git switch -c prototype/vps-preview` before committing these changes. A saved
rollback.patch also restores the two firmware integration files without Git.

## Build without flashing

From the repository root:

```sh
./scripts/vps-preview.sh build
```

The helper reuses the ignored legacy/.stream.env and legacy/tls CA. Override
the environment-file location with JARVIS_PREVIEW_ENV. Relative CA paths are
resolved against legacy/, matching the old sender. Only the public CA goes into
the firmware; private TLS keys remain on the VPS/local certificate directory.
Generated firmware credentials stay in ignored `generated/config.hpp` with mode
0600. These credentials are compiled into the prototype binary; keep generated
headers and binaries private.

The prototype uses a separate cam-detector/build-vps-preview directory and
separate generated/sdkconfig. JARVIS_VPS_PREVIEW=ON enables its sources/hooks;
TLS 1.3 is enabled only in the prototype SDK configuration. Top-level component
versions stay pinned by the detector's existing dependencies.lock.

Settings are the existing JARVIS_WIFI_SSID, JARVIS_WIFI_PASSWORD,
JARVIS_SERVER_IP, JARVIS_SERVER_PORT, JARVIS_STREAM_API_KEY,
JARVIS_TLS_SERVER_NAME, JARVIS_TLS_CA_CERT and JARVIS_NTP_SERVER_IP.
JARVIS_PREVIEW_PORT optionally overrides the old port, e.g. for a separate test
listener on 9001. Use the matching receiver port and firewall rule if changing it.
The TLS server certificate must match the configured server name/address.
Clock synchronization precedes certificate validation. No certificate-check or
API-key bypass is provided.

Only when ready to deploy to the camera board:

```sh
./scripts/vps-preview.sh flash --port /dev/ttyACM0
```

That explicitly overwrites its firmware and opens the serial monitor (Ctrl+]
to exit). No prototype firmware has been flashed by the agent.

## VPS receiver

The original legacy/tools/stream_receiver.py is unchanged. This receiver reuses
its TLS listener, JVA1 HMAC authentication, resource-limited connection handling
and JVS1 framing, but accepts a new video-only HELLO and DETECTIONS record.
The old receiver alone cannot accept this prototype stream. The current v2
firmware also requires the updated receiver.py: it sends a save acknowledgement
only after each JPEG, annotation and metadata file is written. Replace receiver.py
on the VPS and restart it before flashing v2. Certificates and API key stay the same.

Copy these three files into the same directory on the VPS:

- prototypes/vps-preview/receiver.py
- prototypes/vps-preview/requirements.txt
- legacy/tools/stream_receiver.py

In that VPS directory, use a Python 3.10+ virtual environment:

```sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
# Export the same JARVIS_STREAM_API_KEY as the existing receiver, privately.
.venv/bin/python receiver.py --bind 0.0.0.0 --port 9000 --output streams-preview \
  --tls-cert /root/jarvis/tls/server-vps.pem --tls-key /root/jarvis/tls/server.key
```

Adjust certificate paths if your existing deployment uses different ones. The
same port cannot be used by both listeners simultaneously. Use a different port
for parallel testing, or replace the legacy listener while testing. Deployment,
firewall edits and stopping/restarting the existing VPS service are not performed
by this prototype's build scripts.

Each authenticated connection gets a session directory containing:

- frame-ID-TIMESTAMP.jpg: unchanged JPEG bytes from the ESP.
- frame-ID-TIMESTAMP.json: frame identity, boxes, confidences and filenames.
- frame-ID-TIMESTAMP-annotated.jpg: boxes and confidence labels drawn by Pillow.
- events.jsonl: metadata history.

The latest 300 frame sets per connection are retained. Old connection directories
and events.jsonl are not globally rotated; remove old prototype sessions when no
longer needed. There is no web dashboard in this prototype.

## Runtime and protocol

Inference owns the camera and model. At most once per second, after inference,
it tries a nonblocking snapshot slot and copies the same source image and up to
10 detections. This costs one extra 115,200-byte PSRAM frame buffer. If the sender
is busy or offline, new preview offers are dropped; detection does not wait for
network completion. There is only one outstanding snapshot, so old uploads do
not accumulate. Snapshots over two seconds old are discarded before encoding.
This is bounded sampling, not an unbounded stream queue or a guarantee of 1 Hz.

A lower-priority core-1 task software-encodes RGB565BE to JPEG at quality 60 into
a fixed 48 KiB PSRAM buffer, then sends it over a persistent certificate-verified
TLS 1.3 connection after the existing mutual API-key proofs. The native transport uses a 15-second TCP budget, a 20-second TLS handshake
budget, nonblocking socket I/O and a 10-second deadline per application transfer.
Reconnect backoff limits repeated failures. TLS WANT_READ/WANT_WRITE
responses are retried with a yield rather than treated as fatal disconnects.
JPEG/TLS/Wi-Fi still consume shared CPU/cache and memory and can affect inference
rate. Record detector timing, upload timing and free memory on the actual board.

HELLO declares video=jpeg, width=240, height=240, audio=null,
detections=boxes-v2-ack, max_jpeg_bytes=49152, clock=boot_microseconds.
DETECTIONS kind 4 is JSON {"boxes":[{"score":0.85,"box":[x1,y1,x2,y2]}]}.
It is followed by kind-3 JPEG fragments up to 4096 bytes with existing START/END
flags. Both use the exact same JVS1 header sequence and capture timestamp.
After saving a complete frame, the VPS sends 16 bytes: ASCII JPA1, a big-endian
32-bit sequence and a big-endian 64-bit capture timestamp. The ESP validates
that identity before incrementing uploaded or logging VPS-saved=yes. The HELLO
version prevents silently using an older receiver without this acknowledgement.
Metadata and image must match, fragments must be contiguous, and boxes must be
finite, ordered and inside the source 240x240 image. Empty detections are sent
too. Confidence is not an identity/tracking guarantee.

The detector's normal `total` log ends before the optional copy; upload logs
report JPEG encode+send time. Neither alone establishes complete frame age.

## Validation

```sh
python3 -m unittest discover -s prototypes/vps-preview -p 'test_*.py'
./scripts/vps-preview.sh build
./scripts/build-cam-detector.sh
```

Host tests cover authenticated fragmented records, annotation output, preserving
raw JPEGs, empty detections, mismatched frame IDs/timestamps, invalid coordinates,
malformed/checksum/size limits and C++/Python header compatibility. Build checks
cover both firmware variants. These do not prove ESP-to-VPS TLS interoperability,
Wi-Fi stability, available runtime heap, image colors or performance under upload.
The prototype still needs device/VPS testing. Its successful build produced
an image of about 2.30 MiB (42% of the factory partition free). Static DIRAM
usage is 146,427 bytes; dynamic allocations for Wi-Fi/TLS and the detector are
additional. Compare actual free memory and frame rate during a device run.

## Turn off / undo

To remove uploads from the camera, build and explicitly reflash the normal
firmware using the existing commands:

```sh
./scripts/build-cam-detector.sh
./scripts/flash-cam-detector.sh --port /dev/ttyACM0
```

The normal build does not load prototype credentials or include preview.cpp.
The prototype VPS listener can be stopped without affecting local inference.

For complete source rollback, from the repository root:

```sh
patch --dry-run -p1 < prototypes/vps-preview/rollback.patch
patch -p1 < prototypes/vps-preview/rollback.patch
```

The patch restores main/app_main.cpp and main/CMakeLists.txt to their exact
pre-prototype contents. Afterward, scripts/vps-preview.sh and prototypes/vps-preview
can be removed; the optional build-vps-preview ignore entry and README link are
harmless and may be removed too. Stop first if the dry run reports a conflict;
subsequent unrelated edits should be preserved.

## Connection diagnostics

The previous ESP-TLS blocking socket path sometimes reported select timeouts
while the VPS showed accepted TCP connections. That did not establish a root
cause. The prototype now uses native nonblocking lwIP connect/poll/send/recv
and MbedTLS TLS 1.3 with required CA/name/date verification, followed by the
same API-key challenge. No private SDK state or insecure TLS fallback is used.
All connection state is owned by one worker and freed on every reconnect.

Startup prints `Preview v2: native nonblocking lwIP + MbedTLS`. Every five
seconds the detector prints a preview Status with detected, queued, uploaded,
stale, online and phase. Captures alone do not count as uploads. Uploaded now
means a matching VPS save acknowledgement arrived. Phases include waiting-wifi,
waiting-clock, TCP, TLS, auth, streaming, encode/send, await-VPS-save and backoff.
Failure logs identify TCP vs TLS, socket errno and SSL errors; heap free/largest
block is printed before connect and after cleanup so a decreasing resource
trend can be measured. Passwords, API keys and private keys are never logged.

The new path and acknowledgement must be validated on the actual board/VPS.
Successful compilation and host tests do not establish that the observed
long-running connection degradation is fixed. Compare acknowledged uploads,
frame timing and heap across several minutes of operation.
