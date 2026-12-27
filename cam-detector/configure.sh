#!/usr/bin/env bash
set -euo pipefail

case "${1:-}" in
    "")
        action=reconfigure
        ;;
    --menuconfig)
        action=menuconfig
        ;;
    *)
        echo "Usage: $0 [--menuconfig]" >&2
        exit 2
        ;;
esac

if (( $# > 1 )); then
    echo "Usage: $0 [--menuconfig]" >&2
    exit 2
fi

if ! command -v idf.py >/dev/null 2>&1; then
    echo "Activate ESP-IDF 5.5.x by sourcing its export.sh, then rerun $0." >&2
    exit 1
fi

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export IDF_TARGET=esp32s3
exec idf.py "$action"
