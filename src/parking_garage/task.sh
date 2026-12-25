#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
source ./env.sh
source ../PCT_planner/pct_env.sh
case "$1" in
    survey) python -u survey.py ;;
    plan) python reconstruct.py && python -u plan.py ;;
    follow) python -u follow.py ;;
    check) python check.py ;;
    check-uphill) python check_uphill.py ;;
    *) echo 'Use ./task.sh survey | plan | follow | check | check-uphill' >&2; exit 2 ;;
esac
