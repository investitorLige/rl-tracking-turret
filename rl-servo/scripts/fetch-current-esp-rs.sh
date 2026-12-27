#!/usr/bin/env bash
# Resolve and download the actual firmware feature set. Does not build or flash.
set -euo pipefail
cd "$(dirname "$0")/.."
cargo +stable fetch --manifest-path Cargo.toml --target xtensa-esp32s3-none-elf
printf '\nDownloaded the pinned rl-servo dependencies, including Embassy support.\n'
