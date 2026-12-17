#!/usr/bin/env python3
"""Command-line supervisor for the native BeagleBone LED service.

This first integration client demonstrates process separation with the smallest
possible protocol. It owns no hardware and needs no elevated privileges. Each
invocation opens one Unix-domain socket connection, sends one ASCII command,
reads one newline-terminated response, and closes the connection.
"""

import argparse
import socket
import sys


DEFAULT_SOCKET_PATH = "/tmp/pid-inverted-pendulum-hello.sock"


def send_command(command, socket_path=DEFAULT_SOCKET_PATH, timeout_s=5.0):
    """Send one command and return the native service's one-line response.

    A finite timeout prevents a stalled native process from hanging the Python
    supervisor indefinitely. The 256-byte bound is larger than every response
    in protocol version 1 while preventing unbounded memory consumption.
    """
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout_s)
        connection.connect(socket_path)
        connection.sendall((command + "\n").encode("ascii"))

        response = bytearray()
        while len(response) <= 256:
            byte = connection.recv(1)
            if not byte or byte == b"\n":
                break
            response.extend(byte)

    if not response:
        raise RuntimeError("native service returned no response")
    return response.decode("ascii")


def parse_arguments():
    """Define the human-facing CLI while keeping wire commands uppercase."""
    parser = argparse.ArgumentParser(
        description="Send a command to the native BeagleBone LED service"
    )
    parser.add_argument(
        "--socket", default=DEFAULT_SOCKET_PATH, help="Unix socket path"
    )

    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("ping", help="check native service availability")

    blink = commands.add_parser("blink", help="blink the green LED")
    blink.add_argument("count", type=int, choices=range(1, 11))

    commands.add_parser("shutdown", help="request an orderly service shutdown")
    return parser.parse_args()


def main():
    """Translate a CLI action to one protocol request and an exit status."""
    arguments = parse_arguments()
    if arguments.command == "ping":
        command = "PING"
    elif arguments.command == "blink":
        command = "BLINK {}".format(arguments.count)
    else:
        command = "SHUTDOWN"

    try:
        response = send_command(command, arguments.socket)
    except (OSError, RuntimeError) as error:
        print("hello_client: {}".format(error), file=sys.stderr)
        return 1

    print(response)
    return 0 if response.startswith("OK ") else 1


if __name__ == "__main__":
    sys.exit(main())
