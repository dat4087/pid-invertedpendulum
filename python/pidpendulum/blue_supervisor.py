"""Version-1 local supervisor client for the native BeagleBone runtime.

The client sends configuration and lease authority over a Unix-domain socket on
the Blue. It never streams motor commands and is not part of the 200 Hz loop.
"""

import argparse
import socket


class SupervisorProtocolError(RuntimeError):
    """Raised when the daemon rejects a command or returns malformed telemetry."""


class BlueSupervisorClient:
    """One-request-per-connection client for the bounded ``PDP/1`` protocol."""

    def __init__(self, socket_path, timeout_s=1.0):
        """Store the Blue-local socket path and finite request timeout."""
        if timeout_s <= 0.0:
            raise ValueError("timeout must be positive")
        self.socket_path = str(socket_path)
        self.timeout_s = float(timeout_s)

    def request(self, command):
        """Send one protocol payload and return its successful response text."""
        payload = f"PDP/1 {command}\n".encode("ascii")
        if len(payload) > 256:
            raise ValueError("command exceeds native framing limit")
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(self.timeout_s)
            connection.connect(self.socket_path)
            connection.sendall(payload)
            response = self._read_line(connection)
        if not response.startswith("OK"):
            raise SupervisorProtocolError(response)
        return response

    def status(self):
        """Return the latest native telemetry as a key/value dictionary."""
        response = self.request("STATUS")
        fields = {}
        for item in response.split()[1:]:
            if "=" not in item:
                raise SupervisorProtocolError("malformed STATUS response")
            key, value = item.split("=", 1)
            fields[key] = value
        if fields.get("protocol") != "1" or "state" not in fields:
            raise SupervisorProtocolError("incompatible STATUS response")
        return fields

    def configure(self):
        """Queue the fixed dry-run configuration for control-thread validation."""
        return self.request("CONFIGURE")

    def start(self, generation):
        """Request arming with a strictly newer nonzero lease generation."""
        return self.request(f"START {int(generation)}")

    def renew(self, generation, sequence):
        """Renew the active generation with a strictly increasing sequence."""
        return self.request(f"RENEW {int(generation)} {int(sequence)}")

    def stop(self):
        """Revoke the lease and request ordinary disarm without clearing faults."""
        return self.request("STOP")

    def reset_fault(self):
        """Request explicit fault reset; configuration and arming remain separate."""
        return self.request("RESET")

    def shutdown(self):
        """Request safe output followed by native daemon termination."""
        return self.request("SHUTDOWN")

    @staticmethod
    def _read_line(connection):
        """Read one bounded ASCII response without accepting truncated framing."""
        response = bytearray()
        while len(response) <= 4096:
            byte = connection.recv(1)
            if not byte:
                raise SupervisorProtocolError("daemon closed before newline")
            if byte == b"\n":
                return response.decode("ascii")
            if byte != b"\r":
                response.extend(byte)
        raise SupervisorProtocolError("daemon response exceeds client limit")


def main(argv=None):
    """Run one explicit supervisor command for diagnostics and scripting."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", required=True)
    parser.add_argument(
        "command",
        choices=("status", "configure", "start", "renew", "stop", "reset", "shutdown"),
    )
    parser.add_argument("--generation", type=int)
    parser.add_argument("--sequence", type=int)
    arguments = parser.parse_args(argv)
    client = BlueSupervisorClient(arguments.socket)
    if arguments.command == "status":
        print(client.status())
    elif arguments.command == "configure":
        print(client.configure())
    elif arguments.command == "start":
        if arguments.generation is None:
            parser.error("start requires --generation")
        print(client.start(arguments.generation))
    elif arguments.command == "renew":
        if arguments.generation is None or arguments.sequence is None:
            parser.error("renew requires --generation and --sequence")
        print(client.renew(arguments.generation, arguments.sequence))
    elif arguments.command == "stop":
        print(client.stop())
    elif arguments.command == "reset":
        print(client.reset_fault())
    else:
        print(client.shutdown())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
