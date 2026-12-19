#!/usr/bin/env zsh
set -e
mkdir -p docs/evidence/park600
python3 tests/probe.py park600 600 > docs/evidence/park600/probe.log &
probe=$!
sleep 1
python3 tests/resources.py docs/evidence/park600/resources.csv &
monitor=$!
trap 'kill "$monitor" 2>/dev/null || true' EXIT
wait "$probe"
cat docs/evidence/park600/probe.log
