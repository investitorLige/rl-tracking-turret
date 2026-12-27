# Camera person detector

ESP32-S3 camera firmware. Captures raw 240x240 RGB565BE, passes each
frame to ESP-DL PedestrianDetect PICO_S8_V1 (224x224 INT8), and prints person
confidence scores, source-image bounding boxes, latency and startup memory usage.
ESP-DL handles resizing, conversion and quantization. One frame buffer remains
owned through inference and is returned on every path. The default build sends compact tracking telemetry over ESP-NOW; it sends no
images and implements no servo control or RL.

`main/inputs.*` ports the Rust input driver's board setup and pin assignments;
the no_std Rust drivers are not directly linked into ESP-IDF.

| Signal | GPIO |
| --- | --- |
| I2C SDA / SCL | 8 / 7 |
| XCLK / PCLK | 38 / 41 |
| VSYNC / HREF | 17 / 18 |
| D0..D7 | 45, 47, 48, 46, 42, 40, 39, 21 |
| USB serial/JTAG | 19 / 20 |

I2C0 at 100 kHz is shared by the camera and CH32V003 expander (0x24).
Expander writes 0x03=0x40 / 0x02=0xff match the Rust startup. Both application
and camera use the legacy I2C driver, avoiding mixed driver ownership.
OV3660 identity, RGB565 byte-order register and frame size are checked.
Do not substitute the generic ESP_EYE pin map.

## Build

From the repository root, install the pinned ESP-IDF 5.5.1 SDK and build:

```sh
./scripts/setup-esp-idf.sh
./scripts/build-cam-detector.sh
```

The SDK and its tools stay in the ignored `.tools/` directory. The first setup
and component resolution require network access. See the root README for
validation status. To use an independently installed ESP-IDF 5.5.x, run from
`cam-detector/`:

```sh
. /path/to/esp-idf/export.sh
idf.py set-target esp32s3
idf.py build
idf.py size
```

The first build needs network access for the managed components and model data.
Top-level components are pinned: esp32-camera 2.1.3, pedestrian_detect 0.3.3,
esp-dl 3.3.14. Retain the generated dependencies.lock after resolution.
The model is embedded in application flash rodata. No manual model download
or model partition is needed. The Rust export-esp.sh does not activate IDF.
These commands do not flash hardware.

## Hardware assumptions and validation limits

Defaults select octal PSRAM at 80 MHz, CPU 240 MHz, 64 KiB data cache and a
conservative 4 MiB flash layout. Verify the module's actual PSRAM type/capacity
before booting. Startup requires PSRAM and logs detected size and free memory.
Larger flash chips may use this layout; if the application exceeds its factory
partition, adjust it only after checking capacity. A raw frame needs 115,200
bytes, plus model working memory, parameters, DMA staging and IDF allocations.
There is no measured minimum PSRAM capacity or measured frame rate yet.

Frames and inference are processed sequentially with one buffer and a 20 ms
yield between attempts. Camera queues may affect frame freshness. The confidence threshold is configurable in menuconfig (default 0.4);
the capture-loop yield is explicit in main/app_main.cpp. The initial frames
provide exposure warmup. Inference logs include preprocessing/postprocessing;
capture latency measures acquisition wait, not complete sensor-to-result age.

ESP-IDF 5.5.1 setup, dependency resolution, C++ compilation/linking and image
size checks succeeded in the user's terminal. The binary is 0x1a2c80 bytes
(about 1.64 MiB), with 58% of the factory partition free. dependencies.lock
records the resolved component versions. Runtime allocations are additional
to the static memory reported by idf.py size.

To flash and monitor, run from the repository root with only the intended
camera board connected:

```sh
./scripts/flash-cam-detector.sh --port /dev/ttyACM0
```

This command overwrites that board's firmware. It checks ESP32-S3 identity,
reports flash capacity, flashes and opens the monitor. Exit with Ctrl+].
Look for detected PSRAM, OV3660 initialization, the model-ready message and
repeating frame/people/timing logs. Point the camera at a person to inspect
confidence and bounding boxes. Device capture, colors, model correctness and
sustained performance remain unverified until that run. The sandbox does not
expose the host serial device, so deployment must run in the host terminal.

## References

- https://github.com/espressif/esp-dl/tree/master/models/pedestrian_detect
- https://github.com/espressif/esp32-camera/tree/v2.1.3
- https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/get-started/linux-macos-setup.html

## ESP-NOW tracking configuration

From `cam-detector/`, activate ESP-IDF 5.5.1 and run `idf.py menuconfig`.
Under **Jarvis tracking sender**, set `CONFIG_JARVIS_RECEIVER_MAC` to the
servo board's actual station MAC (`RECEIVER_MAC`, empty placeholder by default),
`CONFIG_JARVIS_WIFI_CHANNEL` to 6, and confidence percent to 40.
No router connection or credentials are used. An empty/invalid MAC disables
transmission while capture and inference continue. No NVS erase is performed.

Startup prints `Camera station MAC=<actual address> receiver=<configured address>
channel=6`. Put that camera address into `rl-servo/src/config.rs`'s `PEER_MAC`
and keep the receiver channel equal. The receiver protocol is unchanged.
The optional `JARVIS_VPS_PREVIEW` build retains its separate router/image preview
behavior and does not start ESP-NOW; use the ordinary build for tracking.

Association retains the prior target if IoU >= 0.15 or center distance <= 0.15
of image dimensions, ranking candidates by IoU minus normalized center distance.
Otherwise the highest-confidence person gets a new nonzero ID. A no-person frame
or capture fault clears association; reacquisition gets a new ID. This geometric
heuristic can confuse crossing/overlapping people; it is not person recognition.
Boxes from ESP-DL PicoPostprocessor already have inverse resize applied, so
240x240 source coordinates are clamped without scaling a second time. Sensor
mirror/flip remains unchanged: errors describe the actual returned image, right
positive X and down positive Y. Do not apply an additional sign flip.

The pinned camera 2.1.3 `driver/cam_hal.c::cam_start_frame` stores
`esp_timer_get_time()` in framebuffer `timestamp` at frame start, before DMA
capture. This is the same monotonic boot clock used immediately before send.
Thus age includes capture, framebuffer wait, inference, preprocessing and mailbox
wait. Duplicate/backward/future timestamps are dropped, never relabeled. This
clock does not reset during normal operation; reboot creates a random new session.
A changed camera driver/timebase must preserve this invariant or start a new
session before offering more frames.

The worker sends at most once per 200 ms, with one in-flight buffer and one latest
pending result. A new result replaces unsent pending data; no application retries
reuse old observations. Sequence increments per fresh result (including loss), so
replacement/stale drops can leave gaps. Every send recomputes age and CRC; results
older than 500,000 us are counted and dropped. If inference takes longer than
this, telemetry will be dropped until pipeline latency improves; age is never
clamped. Capture failure sends no fabricated loss frame. Fresh no-person frames
send explicit zero confidence/errors/target. Detection continues on send errors.

Logs every two seconds show inference/acquisition wait, capture age, selected
identity/errors, send attempts, immediate errors, callback outcomes, stale drops
and pending replacements. Callback success is MAC-layer delivery, **not** proof
that the receiver decoded the packet or moved a servo; no application ACK exists.
See [ESP-IDF 5.5 ESP-NOW documentation](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/api-reference/network/esp_now.html).

## Host verification

Run from `cam-detector/` (C++17 compiler and Rust required):

```sh
./tests/run.sh
```

`tests/packet_v1.bin` is an independent Python struct/zlib-generated 48-byte
fixture: session=0x12345678, sequence=0x90abcdef, target=0x10203040,
capture=0x0102030405060708 us, age=123456 us, visible=1,
errors=(0.5,-0.25), confidence=0.75. C++ encoding must equal it byte-for-byte;
`receiver_fixture.rs` imports the existing receiver's actual protocol module,
decodes these fields and checks exact re-encoding. No receiver files are modified.
Host checks cover normalization, inverse mapping/clamping, association/loss,
sequence progression, capture age, stale/future rejection, offsets and CRC32.
Firmware build/size checks do not establish RF delivery, runtime detector latency,
physical orientation or servo response; those require a separately requested
hardware run.
