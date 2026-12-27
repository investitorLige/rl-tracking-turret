#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
tracking_test_dir=$(mktemp -d)
trap 'rm -rf "$tracking_test_dir"' EXIT
c++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter -I main tests/tracking_test.cpp -o "$tracking_test_dir/tracking"
"$tracking_test_dir/tracking" tests/packet_v1.bin
rustc --edition=2021 -A dead_code --test tests/receiver_fixture.rs -o "$tracking_test_dir/receiver"
"$tracking_test_dir/receiver"
