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
remote_log="/tmp/powered-hybrid-effective-v2-${timestamp}.jsonl"
local_directory="build/powered-hybrid-effective-v2"
local_log="${local_directory}/powered-hybrid-effective-v2-${timestamp}.jsonl"
mkdir -p "$local_directory"

remote_command=(
    cd pid-invertedpendulum '&&'
    # librobotcontrol must open every PWM sysfs channel during initialization;
    # some image revisions reject that operation despite gpio-group write bits.
    # Use the board's noninteractive, explicitly configured sudo path and make
    # the completed telemetry readable by the unprivileged SSH transfer below.
    sudo -n env PYTHONPATH=python python3 -m pidpendulum.powered_hybrid_runner
    --executable build/hardware/beaglebone_blue/runtime/pidpendulum_powered_hybrid_effective_v2_runtime
    --runtime-config config/runtime/blue_powered_hybrid_effective_v2.yaml
    --output "$remote_log"
)

if [[ "$mode" == "execute" ]]; then
    # macOS provides the operator cue; the Blue-local runner then owns an
    # independent three-second countdown and all subsequent lease traffic.
    afplay /System/Library/Sounds/Glass.aiff
    # The native executable owns the actual 3,000-sample/15-control-second
    # powered deadline.  This longer Python wall guard prevents slow Blue IPC
    # and logging from truncating the experiment before those samples execute.
    remote_command+=(--execute --countdown-s 3 --maximum-run-s 75)
fi

remote_command+=('&&' sudo -n chmod 0644 "$remote_log")

ssh -o BatchMode=yes "$remote_host" "${remote_command[@]}"
scp -q "$remote_host:$remote_log" "$local_log"
printf 'Saved %s\n' "$local_log"
