#!/usr/bin/env bash

# Qualify one reachable negative-direction release and five-second coast.
set -euo pipefail

remote_host="${BEAGLEBONE_SSH_ALIAS:-beaglebone-blue}"
mode="smoke"
direction="negative"
energy_scale="1.04"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --execute) mode="execute" ;;
        --direction)
            shift
            direction="${1:-}"
            if [[ "$direction" != "negative" && "$direction" != "positive" ]]; then
                printf 'direction must be negative or positive\n' >&2
                exit 2
            fi
            ;;
        --energy-scale)
            shift
            energy_scale="${1:-}"
            if [[ "$energy_scale" != "1.04" && "$energy_scale" != "1.10" ]]; then
                printf 'energy scale must be allowlisted as 1.04 or 1.10\n' >&2
                exit 2
            fi
            ;;
        *)
            printf 'usage: %s [--execute] [--direction negative|positive] [--energy-scale 1.04|1.10]\n' "$0" >&2
            exit 2
            ;;
    esac
    shift
done

timestamp="$(date -u +%Y%m%dT%H%M%SZ)"
remote_log="/tmp/capture-coast-identification-${timestamp}.jsonl"
local_directory="build/capture-coast-identification"
local_log="${local_directory}/capture-coast-identification-${timestamp}.jsonl"
mkdir -p "$local_directory"

remote_command=(
    cd pid-invertedpendulum '&&'
    sudo -n env PYTHONPATH=python python3 -m pidpendulum.powered_hybrid_runner
    --executable build/hardware/beaglebone_blue/runtime/pidpendulum_powered_hybrid_effective_v2_runtime
    --runtime-config config/runtime/blue_powered_hybrid_effective_v2.yaml
    --output "$remote_log"
    --capture-identification-qualification
    --capture-identification-direction "$direction"
    --capture-identification-energy-scale "$energy_scale"
    --expected-recipe capture-coast-identification-v1
)

if [[ "$mode" == "execute" ]]; then
    afplay /System/Library/Sounds/Glass.aiff
    remote_command+=(--execute --countdown-s 3 --maximum-run-s 30)
fi

remote_command+=('&&' sudo -n chmod 0644 "$remote_log")
ssh -o BatchMode=yes "$remote_host" "${remote_command[@]}"
scp -q "$remote_host:$remote_log" "$local_log"
printf 'Saved %s\n' "$local_log"
