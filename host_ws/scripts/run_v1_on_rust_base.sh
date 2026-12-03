#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  printf '%s\n' 'Run V1 with the rust_base MPPI navigator and Rust SLAM.'
fi
export TEAM7_V1_RUST_BACKEND=1
exec bash "$HERE/run_rust_base_v1.sh" "$@"
