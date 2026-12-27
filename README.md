# RL Tracking Turret

Two ESP32-S3 firmware projects for camera tracking over ESP-NOW.

- [Camera detector](cam-detector/README.md) runs person detection on ESP-IDF.
- [Pan/tilt controller](rl-servo/README.md) runs PD tracking and on-device PPO.
- [Optional camera preview](prototypes/vps-preview/README.md) documents the preview build.

Run builds from each firmware directory. Configure board pairing and verify mechanical calibration before enabling motion.
