#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source ../../PCT_planner/pct_env.sh
exec python -u validate.py "$@"
