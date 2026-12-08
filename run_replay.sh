#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
python3 replay.py | tee verification.log
