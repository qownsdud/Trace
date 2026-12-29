#!/bin/bash
set -eu
cd "$(dirname "$0")"
umask 077
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-6}"
exec .venv/bin/python -m uvicorn backend.app:app --host 127.0.0.1 --port "${PORT:-8000}" --workers 1
