#!/usr/bin/env bash

# Run the fixed first-powered hybrid lifecycle through a PII-free SSH alias.
# Without --execute this performs daemon/configure/shutdown validation only.
set -euo pipefail

remote_host="${BEAGLEBONE_SSH_ALIAS:-beaglebone-blue}"
mode="smoke"
if [[ "${1:-}" == "--execute" ]]; then
    mode="execute"
elif [[ $# -ne 0 ]]; then
    printf 'usage: %s [--execute]\n' "$0" >&2
    exit 2
fi

timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
remote_log="/tmp/first-powered-hybrid-${timestamp}.jsonl"
local_directory="build/first-powered"
local_log="${local_directory}/first-powered-hybrid-${timestamp}.jsonl"
mkdir -p "$local_directory"

remote_command=(
    cd pid-invertedpendulum '&&'
    env PYTHONPATH=python python3 -m pidpendulum.powered_hybrid_runner
    --executable build/hardware/beaglebone_blue/runtime/pidpendulum_first_powered_hybrid_runtime
    --runtime-config config/runtime/blue_dry_run.yaml
    --output "$remote_log"
)

if [[ "$mode" == "execute" ]]; then
    # macOS provides the operator cue; the Blue-local runner then owns an
    # independent three-second countdown and all subsequent lease traffic.
    afplay /System/Library/Sounds/Glass.aiff
    remote_command+=(--execute --countdown-s 3 --maximum-run-s 10)
fi

ssh -o BatchMode=yes "$remote_host" "${remote_command[@]}"
scp -q "$remote_host:$remote_log" "$local_log"
printf 'Saved %s\n' "$local_log"
