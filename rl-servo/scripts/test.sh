#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
cargo +stable fmt --check
cargo +stable test --offline --locked
