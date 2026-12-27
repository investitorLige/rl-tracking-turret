#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source "$HOME/export-esp.sh"
# Default verification is offline. --online permits Cargo to fetch compiler
# build-std dependencies after an ESP toolchain upgrade; it never flashes.
network_args=(--offline)
if [[ "${1:-}" == "--online" ]]; then
    network_args=()
    shift
fi
cargo +esp fmt --check
cargo +esp build "${network_args[@]}" --locked --features firmware --bin firmware --target xtensa-esp32s3-none-elf -Zbuild-std=core,alloc "$@"
