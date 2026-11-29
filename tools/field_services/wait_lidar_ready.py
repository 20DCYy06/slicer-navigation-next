#!/usr/bin/python3
"""Wait for a valid wall clock and the configured MID360 host addresses."""

import json
from pathlib import Path
import socket
import sys
import time


def address_ready(address):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            sock.bind((address, 0))
        except OSError:
            return False
    return True


def wait_ready(addresses, earliest, timeout=45.0):
    deadline = time.monotonic() + timeout
    stable_since = None
    clock_offset = None
    reason = "system clock has not reached the release date"
    while time.monotonic() < deadline:
        wall, now = time.time(), time.monotonic()
        if wall < earliest:
            reason = "system clock has not reached the release date"
            stable_since = None
        elif not all(map(address_ready, addresses)):
            reason = "MID360 host address unavailable: " + ", ".join(addresses)
            stable_since = None
        else:
            offset = wall - now
            if stable_since is None or abs(offset - clock_offset) > 0.5:
                stable_since, clock_offset = now, offset
                reason = "system clock is settling"
            elif now - stable_since >= 2.0:
                return
        time.sleep(0.25)
    raise TimeoutError(reason)


if __name__ == "__main__":
    config, manifest = map(Path, sys.argv[1:])
    hosts = json.loads(config.read_text())["MID360"]["host_net_info"]
    addresses = sorted({value for key, value in hosts.items() if key.endswith("_ip") and value})
    try:
        wait_ready(addresses, manifest.stat().st_mtime)
    except TimeoutError as error:
        sys.exit(f"MID360 startup deferred: {error}")
