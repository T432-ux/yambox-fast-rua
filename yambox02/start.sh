#!/usr/bin/env bash
# Start the original loopback workbench with observation-only camera access.
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
if [[ ! -f yambox02/station/CURRENT ]]; then
  python3 -B -m yambox02.station
else
  python3 -B -m yambox02.station --check
fi
exec bash Start-RUA.sh --yambox02 --open "$@"
