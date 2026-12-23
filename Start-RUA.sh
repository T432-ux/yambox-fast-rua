#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
exec "${RUA_PYTHON:-python3}" -B -m scripts.rua_board.serve "$@"
