#!/usr/bin/env python3
"""High-level supervisor for the native 200 Hz LED control-loop service."""

import argparse
import socket
import sys
import time


DEFAULT_SOCKET_PATH = "/tmp/pid-inverted-pendulum-control-loop.sock"


def send_command(command, socket_path=DEFAULT_SOCKET_PATH, timeout_s=2.0):
    """Send one bounded command and return the native service response."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout_s)
        connection.connect(socket_path)
        connection.sendall((command + "\n").encode("ascii"))

        response = bytearray()
        while len(response) <= 1024:
            byte = connection.recv(1)
            if not byte or byte == b"\n":
                break
            response.extend(byte)

    if not response:
        raise RuntimeError("native service returned no response")
    return response.decode("ascii")


def parse_status(response):
    """Convert an OK key=value telemetry response into a dictionary."""
    fields = response.split()
    if not fields or fields[0] != "OK":
        raise RuntimeError(response)

    status = {}
    for field in fields[1:]:
        if "=" in field:
            key, value = field.split("=", 1)
            status[key] = value
    return status


def wait_for_state(expected_state, socket_path, timeout_s=1.0):
    """Poll native telemetry until a requested state is confirmed."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        status = parse_status(send_command("STATUS", socket_path))
        if status.get("state") == expected_state:
            return status
        time.sleep(0.01)
    raise RuntimeError("native service did not enter {}".format(expected_state))


def run_supervised(duration_s, socket_path):
    """Start output, maintain the heartbeat, then request a safe stop."""
    response = send_command("START", socket_path)
    if not response.startswith("OK "):
        raise RuntimeError(response)

    deadline = time.monotonic() + duration_s
    try:
        while time.monotonic() < deadline:
            response = send_command("HEARTBEAT", socket_path)
            if not response.startswith("OK "):
                raise RuntimeError(response)
            time.sleep(min(0.25, max(0.0, deadline - time.monotonic())))
    finally:
        send_command("STOP", socket_path)

    return wait_for_state("DISARMED", socket_path)


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Supervise the native 200 Hz LED control loop"
    )
    parser.add_argument(
        "--socket", default=DEFAULT_SOCKET_PATH, help="Unix socket path"
    )
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("ping")
    commands.add_parser("status")
    commands.add_parser("start")
    commands.add_parser("heartbeat")
    commands.add_parser("stop")
    commands.add_parser("shutdown")
    run = commands.add_parser("run")
    run.add_argument("duration", type=float)
    return parser.parse_args()


def main():
    arguments = parse_arguments()
    command_map = {
        "ping": "PING",
        "status": "STATUS",
        "start": "START",
        "heartbeat": "HEARTBEAT",
        "stop": "STOP",
        "shutdown": "SHUTDOWN",
    }

    try:
        if arguments.command == "run":
            if arguments.duration <= 0.0:
                raise ValueError("duration must be positive")
            status = run_supervised(arguments.duration, arguments.socket)
            print("OK " + " ".join(
                "{}={}".format(key, status[key]) for key in sorted(status)
            ))
            return 0

        response = send_command(command_map[arguments.command], arguments.socket)
        print(response)
        return 0 if response.startswith("OK") else 1
    except (OSError, RuntimeError, ValueError) as error:
        print("control_loop_client: {}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
