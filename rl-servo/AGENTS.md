# RL servo controller

Standalone bare-metal Rust/Embassy/esp-hal/esp-radio project. Camera detection
lives in ../cam-detector; change only its documented packet contract here unless
explicitly requested otherwise. User approved normalized image-center error,
simulation pretraining and physical fine-tuning with genuine PPO actor-critic.
Keep PD as a separate baseline, never substitute it for RL training.

Read README.md and PROTOCOL.md. Keep core mathematics host-testable and no_std.
Keep one task owning PWM and commanded servo state. Hardware setup lives in
src/bin/firmware.rs; trajectory/safety logic lives in src/servo. Never invent
servo GPIOs, per-axis calibration, physical angles or safe linkage limits.
Unconfigured output stays disabled and startup stays idle.

Use installed esp toolchain and source ~/export-esp.sh for firmware builds.
Run scripts/test.sh and scripts/build.sh (offline). Keep simulation evidence
separate from hardware proof. Do not flash hardware unless explicitly requested.
Do not add credentials or captured personal data to source control.
