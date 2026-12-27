# ESP32-S3 RL pan/tilt receiver

Standalone bare-metal Rust firmware and a host-testable PPO core. The camera,
person detector and target selection run on the separate Waveshare board in
`../cam-detector`. This project only specifies the sender contract; it does not
modify camera firmware. The servos move the camera, closing the visual feedback
loop. Visual error is measured; servo angles are commanded estimates only.

## Status and evidence

Implemented: Embassy startup, ESP-NOW receiver, versioned packets, tracking
history, 12-input observations, independent actor and critic MLPs, manual
backpropagation, tanh-Gaussian policy, on-policy PPO/GAE/Adam, reward alignment,
50 Hz LEDC trajectories, explicit modes, USB controls, checkpoint export/import,
boot checkpoint loading, host simulation and mathematical tests.

The migrated release set passes all 31 host tests and offline debug/release
Xtensa firmware builds, including a release build with the simulation-trained
checkpoint embedded. A previous pseudo-terminal serial test roundtripped all
36,976 checkpoint bytes; it was not a device test. No hardware was flashed,
no wiring was chosen, and no physical tracking/training, Wi-Fi reception, PWM
waveform, RAM high-water mark or on-device training latency has been verified.
Internal-flash checkpoint writes are not implemented: explicit USB checkpoints
and optional checkpoints embedded in firmware provide persistence without flash
wear during training. A tested two-slot storage interface supports adding a
reserved flash backend later; it is not a flash driver.

The selected release set is esp-hal 1.2.2, esp-rtos 0.4.0,
esp-radio 1.0.0-beta.1, esp-alloc 0.11.0, esp-println 0.18.0,
esp-bootloader-esp-idf 0.6.0 and Embassy executor 0.10.0. The radio beta.2
release is yanked and is intentionally not selected. These ESP-RS releases
require Rust 1.95 or later. The installed ESP compiler is now 1.97 nightly.
The official
[duplex ESP-NOW example](https://github.com/esp-rs/esp-hal/blob/main/examples/esp-now/embassy_esp_now_duplex/src/main.rs)
and installed release sources guide startup: `esp_hal::main`, explicit RTOS
software-interrupt ownership, `WifiController::new` and lifetime-independent
ESP-NOW handles. Embassy 0.10 task creation is fallible; spawning is infallible.

The project dependency graph, lockfile and compiler `build-std` dependencies
have been fetched. Normal verification now works offline. After a future ESP
compiler upgrade, `./scripts/build.sh --online` can populate missing compiler
dependencies on the network-enabled host. It builds only and never flashes.

Both debug and release builds emit one linker warning about a LOAD segment
with RWX permissions. ELF program-header inspection maps that segment to
`.rotext_dummy` and `.text` in the ESP linker layout. The warning is kept visible;
it does not fail the build and is not a device-level permissions measurement.

No esp-wifi or ESP-IDF application runtime is used. The bootloader metadata
crate supplies the application descriptor; it does not introduce ESP-IDF.

## Build and test

Run from this directory. The scripts never flash.

```sh
./scripts/test.sh
# Once after a compiler upgrade, if build-std dependencies are not cached:
./scripts/build.sh --online
# Normal verification remains offline:
./scripts/build.sh
./scripts/build.sh --release
```

Equivalent commands:

```sh
cargo +stable test --offline --locked
source ~/export-esp.sh
cargo +esp fmt --check
cargo +esp build --offline --locked --features firmware --bin firmware \
  --target xtensa-esp32s3-none-elf -Zbuild-std=core,alloc
```

Host binaries must use `+stable` with the host target; the firmware must use
`+esp`, `--bin firmware` and the Xtensa target. `.cargo/config.toml` intentionally
does not force a target so both can coexist. Build from this directory to load
the Xtensa linker flags. The installed esp toolchain is required; its linker is
put on PATH by `~/export-esp.sh`. `Cargo.lock` pins transitive dependencies.

In the restricted implementation session, Cargo's registry source directory
was read-only. An isolated `/tmp/jarvis-rl-cargo` Cargo home reused the installed
cache and unpacked libm there. Setting `CARGO_HOME` to that directory was an
environment workaround, not a project dependency.

Only after hardware flashing is explicitly requested, the resulting ELF can be
flashed using:

```sh
espflash flash --chip esp32s3 --flash-size 16mb --monitor \
  target/xtensa-esp32s3-none-elf/debug/firmware
```

Confirm flash size for the actual receiver board first. The assumed receiver
is an N16R8. The current firmware uses internal RAM and does not initialize
PSRAM. This makes its memory assumptions independent of external RAM timings.

## Configuration and calibration

Edit `src/config.rs`: `PEER_MAC`, `WIFI_CHANNEL`, `PAN_GPIO`, `TILT_GPIO`, `PAN`
and `TILT`. MAC is the camera board's Wi-Fi source MAC, not its USB identifier.
Both boards must use the same Wi-Fi channel. `None` peer rejects all data;
`None` pins or calibration keep PWM disabled. Radio reception still runs for
bring-up diagnostics. There is no boot-time motion.

Each `AxisConfig` explicitly provides min/zero/max commanded degrees,
min/zero/max pulse widths, maximum degrees/second, acceleration and inversion.
Zero has its own pulse calibration; mapping is piecewise linear. Pulse endpoint
values do not establish safe linkage travel or measured physical angles. The
simulation's calibration is a mathematical fixture and is not hardware wiring
or a safe SG90 calibration recommendation.

Use an external regulated servo supply and common ground. First calibrate each
servo with the mechanism disconnected, then establish installed linkage limits.
The receiver rejects duplicate pins and excludes USB, flash/PSRAM, strapping and
input-only pins for the assumed board. Its pin allowlist still needs comparing
against your actual board schematic. SG90 identity alone does not supply any of
these calibration values.

At first explicit activation the controller assumes the mechanism is at the
configured zero pose; it has no position feedback to prove that. Put the
mechanism at that pose before activating. At 50 Hz the controller integrates
requested speed using actual elapsed time and limits acceleration and position.
Timeout, invalid output or a missed tick over 100 ms immediately clears velocity
and holds the last commanded position. The hardware PWM peripheral continues
independently. No stale speed continues indefinitely: command TTL is 400 ms;
tracking timeout is 700 ms. Safe behavior is currently hold, not automatic park
or PWM detach. Mode changes clear pending actions and prevent position jumps.

## Serial operating controls

Commands are newline-delimited USB serial text. Use one serial reader at a time;
close the monitor before running the checkpoint tool. Queue capacity is eight;
commands never block the receiving task. Accepted modes:

| Command | Behavior |
| --- | --- |
| `idle` | Stop trajectory at last commanded pose; startup default |
| `manual` | Enter manual calibration mode |
| `position PAN TILT` | Slew to configured commanded degrees, in manual mode only |
| `pd` | Separate conventional PD baseline |
| `train` | Stochastic RL actions, real transitions and on-device PPO updates |
| `eval` | Deterministic actor, no optimization |
| `pause` | Switch to deterministic evaluation |
| `reset` | Idle and restore zero-output initial actor and fresh critic/optimizers |
| `save` | Idle and export a checksummed checkpoint over USB |
| `chunk OFFSET HEX` | Upload next checkpoint fragment; waits for host pacing |
| `load` | Idle and validate/apply complete uploaded checkpoint |
| `verbosity 0`, `1`, `2` | Disable or enable once-per-second status logs |

Modes must be explicitly selected after boot or checkpoint import. A fresh actor
has exactly zero deterministic output; training samples Gaussian exploration.
PD is only selected by its own mode. Faults default to idle/hold, never silently
to a different learned or conventional policy. A bounded manual position slew
is calibration behavior, not a substitute tracking policy.

Telemetry reports mode, valid RX rate, invalid packets, gaps, order rejects,
unauthorized peers, XY errors, both velocity estimates, requested actions,
commanded angles, last reward, current/completed episodic return, critic value,
transition count, policy pipeline duration, training duration, maximum observed
servo tick lateness and radio heap free space. PPO summaries include advantage
statistics, actor/value losses, approximate KL and gradient norms. Losses and KL
are sums of minibatch means; divide by `batches` for an update's mean. Metrics
are diagnostic, not proof of deadlines. Verbosity 1 and 2 currently share the
same output. USB log output itself must be included in device timing tests.

## Observation and network

| Index | Input | Normalization |
| --- | --- | --- |
| 0,1 | Current image-center errors | [-1,1], positive right/down |
| 2,3 | Previous filtered image velocities | divide by 4 half-image extents/s; clip [-1,1] |
| 4,5 | Recent filtered image velocities | same |
| 6,7 | Commanded pan/tilt angle | map configured angle limits to [-1,1] |
| 8,9 | Previous requested policy action | [-1,1] |
| 10 | Valid visible target | 0 or 1 |
| 11 | Measurement age upper estimate | divide by 700 ms; clip [0,1] |

History uses three observations and actual sender capture timestamps. An EMA
(alpha 0.6) filters derivatives, with a 12 extents/s outlier threshold and a 5 ms
minimum interval. Low confidence (<0.4), loss, changed target/session or a gap
above 700 ms resets history. These velocities include camera-induced motion;
they are not world-space target velocity. Outliers break collection rather than
fabricating a valid action outcome. Confidence/filter thresholds live in the
small core modules and can be tuned there.

The actor is 12→32 ReLU→32 ReLU→2 Gaussian means with two trainable log standard
deviations. Stored latent actions allow a stable exact tanh-Jacobian correction,
even near saturation. During PPO, latent samples and old log probabilities are
constants; gradients flow through the new means and log standard deviations.
The independent critic has a scalar final layer. Both use explicit f32 forward
passes and backpropagation with libm transcendental functions.

## Temporal alignment and PPO

Read [PROTOCOL.md](PROTOCOL.md) before implementing the camera sender. The servo
task acknowledges command generation and local application time. A frame can
complete a pending transition only if its conservative capture-time lower bound
is later than that application time. Sender capture-to-send time avoids assuming
synchronized clocks. `LINK_DELAY_BOUND_US=50000` must bound wireless delay AND
receiver driver/task queueing; this is a configurable assumption requiring
measurement, not a proven network guarantee. Too-small bounds can admit old
frames; too-large bounds discard useful frames. Unexpected stalls must be
investigated before physical training.

A new observation may be used for the next decision only after the previous
pending outcome has been accepted. Target switching and reacquisition discard
pending transitions. Valid explicit loss frames create terminal transitions and
loss penalties. Communication timeout does not create a reward from stale data:
it discards the pending action and truncates the last completed transition.
Terminals have zero bootstrap; truncations bootstrap from their last valid next
state but stop GAE recursion. A full nonterminal rollout bootstraps correctly.
Changing modes or model clears rollouts.

Reward uses the observed result of the previously applied action:

```
-error_squared + 0.3*(previous_distance-current_distance)
-0.01*action_squared -0.02*action_delta_squared
-1.0 if lost; +0.1 if visible and distance_squared < 0.01
```

Defaults: 128 steps, gamma .99, GAE lambda .95, clipping .2, batch 32, three
shuffled epochs, actor LR .0001, critic LR .0003, combined actor/log-std gradient
norm limit .5 and critic norm limit .5. Adam state is independent for actor,
critic and the two log standard deviations. No entropy bonus is enabled.
Observation intervals are variable; discounts are per transition, not per second.

During updates collection pauses and servos hold. Backpropagation runs one sample
at a time with an Embassy yield after each; Adam runs one bounded minibatch at a
time. ESP-NOW reception and the servo task continue. Serial requests interrupt
training between samples; a partial update is allowed but the remaining rollout
is discarded before collection resumes. Thus new experience is always collected
under the current frozen policy. Training is never performed under an actuator
mutex. At 5 accepted transitions/s a rollout takes at least 25.6 seconds; dropped
or pre-action frames make it longer.

## Simulation first, physical fine-tuning later

```sh
cargo +stable run --offline --release --bin simulate -- \
  400 7 models/simulation-seed7.bin
```

The simulator models a moving target, commanded positional servos, speed and
acceleration limits, 20 ms trajectory integration, irregular 160–240 ms visual
updates and one visual-step command delay (configurable 0–2). Episodes truncate
at 100 steps and correctly bootstrap. It does not yet reproduce measured camera
latency, occlusions, optics, servo deadband/backlash or the complete physical
link. Packet-loss and reacquisition semantics are tested separately in the core.
The simulation's mathematical servo calibration must not be copied to hardware.

A checked-in checkpoint and result record live in `models/`. Seed 7 after 400
updates, on held-out target seed 9911 across 20 episodes:

| Controller | Mean reward/step | Mean squared XY error | Mean squared action |
| --- | --- | --- | --- |
| Zero initial actor | -0.57950 | 0.57925 | 0 |
| Learned actor | 0.08305 | 0.01079 | 0.01149 |
| Separate PD baseline | 0.08531 | 0.01120 | 0.00692 |

The learned actor reduces held-out error by about 98%; PD achieves slightly higher
reward in this simple environment. This demonstrates PPO learning, not superiority
over PD or sim-to-real success. A second training seed is also recorded. Tests
require a learned policy to improve held-out reward rather than merely compile.

Load the checkpoint by USB or embed it for boot:

```sh
RL_SERVO_BOOT_POLICY="$PWD/models/simulation-seed7.bin" ./scripts/build.sh
```

The boot default stays zero-output unless a checkpoint is explicitly supplied;
loading a trained checkpoint still leaves the board idle. After calibration,
validate `pd` and deterministic `eval` with the mechanism observed. Measure the
link/camera delay and per-servo response, adjust simulation accordingly, repeat
training, then explicitly enter `train` for physical fine-tuning. Compare matched
target sequences in `pd` and `eval`. Do not expect PPO training to converge from
unbounded or unmeasured real-world exploration.

## Checkpoint persistence

`RLPPO002` checkpoints contain architecture dimensions, actor and critic weights,
both networks' Adam moments, log standard deviations and their Adam moments,
optimizer steps, RNG state, learning rates and CRC32 integrity. Configurable
reward/servo settings and rollout data are not serialized. Restore only at an
episode boundary under the same intended physical calibration.

```sh
cargo +stable run --offline --bin checkpoint -- save /dev/ttyACM0 policy.bin
cargo +stable run --offline --bin checkpoint -- upload /dev/ttyACM0 policy.bin
```

The Linux host utility uses `stty`, validates before replacing a file, retains a
`.bak` of the previous valid checkpoint, and falls back to that backup on upload.
It waits for acknowledgments per fragment and validates the board's final load
result. Writes happen only on explicit request. Firmware has no Python/desktop
runtime dependency; the optional host utility and simulator use Rust std.
Automatic boot restoration of the last USB export requires embedding that file
or uploading it again; the board does not autonomously access host storage.
Internal-flash atomic checkpoints need a real flash backend and a reserved
partition; no arbitrary flash offsets have been invented.

## Memory and performance

Actor storage capacity is 1,538 f32 weights; critic uses 1,505 with matching
fixed capacity. Model weights occupy about 12 KiB, network Adam moments about
24 KiB, log-std optimizer state 16 bytes, rollout/advantages about 18 KiB,
minibatch gradients about 12 KiB. Each full checkpoint is 36,976 bytes; firmware
has two static serialization buffers. Radio has a 96 KiB internal heap. No
training/inference heap allocation is needed. The radio driver allocates packet
buffers and has a bounded ten-frame queue; the application drains bounded bursts
and stores only the latest valid sample.

With the migrated releases, the debug ELF has 253,432 bytes of `.bss`,
11,840 bytes of initialized data and 412,158 bytes of `.text`. The release ELF
with the trained policy embedded has 253,352 bytes of `.bss`, 11,236 bytes of
initialized data, 399,989 bytes of `.text`, and 115,948 bytes of read-only data
(excluding its 256-byte application descriptor). Release IRAM code is 42,068
bytes plus 1,024 bytes of vectors. These are linker section counts, not peak
runtime use. Stack, allocator fragmentation and radio high-water memory
must be measured on device. PSRAM is not counted as usable memory here. Servo
tick lateness and inference/training durations are reported, but 50 Hz trajectory
deadlines remain unverified until measured with reception, logging and PPO active.
LEDC pulse generation itself does not depend on CPU polling.

## Troubleshooting and next hardware checks

- No accepted frames: configure the camera STA source MAC and shared channel;
  check unauthorized/invalid counters and sender CRC/endianness.
- Frames arrive but no movement: default pins/calibration are unset, mode is
  idle, or confidence/age/timing checks reject the observation.
- No transitions: compare capture-to-send delay, link bound and actual servo
  acknowledgment timing; rejected old frames are intentionally not rewards.
- Oscillation: verify signs, limits, real delay and velocity scales before
  changing PPO. Compare deterministic evaluation with the PD baseline.
- Deadline overruns: pause training, reduce logging, compare latency metrics,
  then profile bounded forward/backward/Adam sections on hardware.
- Checkpoint rejected: verify exact format, length, CRC, finite weights and
  nonnegative optimizer second moments. Partial uploads never replace a model.

Physical acceptance still requires the configured receiver and sender, calibrated
unloaded and installed servos, PWM/timeout measurements, actual detector packets,
loss/reacquisition tests and observed on-device learning/evaluation. No physical
acceptance is claimed by this source implementation.
