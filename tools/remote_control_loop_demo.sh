#!/usr/bin/env bash

# Run the real control-loop LED backend while keeping orchestration on the Mac.
# The SSH alias and duration are configurable without putting personal account
# information in the repository.
set -euo pipefail

remote_host="${BEAGLEBONE_SSH_ALIAS:-beaglebone-blue}"
demo_seconds="${CONTROL_LOOP_DEMO_SECONDS:-5}"

ssh -o BatchMode=yes "$remote_host" bash -s -- "$demo_seconds" <<'REMOTE_SCRIPT'
set -euo pipefail

demo_seconds="$1"
repo_dir="$HOME/pid-invertedpendulum"
service="$repo_dir/build/apps/control_loop_hello/native/control_loop_hello_service"
client="$repo_dir/apps/control_loop_hello/python/control_loop_client.py"
socket_path="/tmp/pid-inverted-pendulum-control-loop.sock"
service_log="$(mktemp /tmp/control-loop-demo.XXXXXX)"
service_pid=""

cleanup() {
    cleanup_status=$?
    trap - EXIT INT TERM
    if [[ -n "$service_pid" ]] && kill -0 "$service_pid" 2>/dev/null; then
        python3 "$client" shutdown >/dev/null 2>&1 || kill -TERM "$service_pid"
        wait "$service_pid" || true
    fi
    printf '%s\n' "Native service log:"
    sed -n '1,80p' "$service_log"
    rm -f "$service_log"
    exit "$cleanup_status"
}
trap cleanup EXIT INT TERM

"$service" >"$service_log" 2>&1 &
service_pid=$!

# Wait at most two seconds for IPC readiness while also detecting early exit.
for _ in {1..20}; do
    if [[ -S "$socket_path" ]]; then
        break
    fi
    if ! kill -0 "$service_pid" 2>/dev/null; then
        printf '%s\n' "Native service exited before creating its socket." >&2
        exit 1
    fi
    sleep 0.1
done

if [[ ! -S "$socket_path" ]]; then
    printf '%s\n' "Timed out waiting for the native service socket." >&2
    exit 1
fi

python3 "$client" ping
printf 'Blinking the green LED for %s seconds...\n' "$demo_seconds"
python3 "$client" run "$demo_seconds"
python3 "$client" shutdown
wait "$service_pid"
service_pid=""
REMOTE_SCRIPT
