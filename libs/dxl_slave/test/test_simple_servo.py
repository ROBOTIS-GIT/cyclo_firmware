# SPDX-License-Identifier: Apache-2.0
"""Exercise the Linux servo example on a private pseudo-terminal."""

import os
import select
import subprocess
import sys
import time


def receive(fd, *, length=None, until=None):
    deadline = time.monotonic() + 3
    data = bytearray()
    while True:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([fd], [], [], left)[0]:
            raise TimeoutError(f"servo timed out after receiving {data!r}")
        block = os.read(fd, length - len(data) if length else 1024)
        if not block:
            raise EOFError(f"servo closed after {data!r}")
        data.extend(block)
        if len(data) == length or (until and until in data):
            return data


def exercise(master, events):
    def exchange(request, response):
        os.write(master, bytes.fromhex(request))
        expected = bytes.fromhex(response)
        actual = receive(master, length=len(expected))
        if actual != expected:
            raise AssertionError(f"{request}: got {actual.hex()}, expected {expected.hex()}")

    # Fixed protocol vectors include each packet's CRC.
    ack = "ff ff fd 00 01 04 00 55 00 a1 0c"
    read_identity = "ff ff fd 00 01 07 00 02 00 00 0a 00 22 e1"
    identity = "ff ff fd 00 01 0e 00 55 00 60 01 00 00 00 00 01 01 03 fa 0f ed"
    read_goal = "ff ff fd 00 01 07 00 02 74 00 04 00 35 d5"
    reboot = "ff ff fd 00 01 03 00 08 2f 4e"
    factory_reset = "ff ff fd 00 01 04 00 06 02 ab e6"
    exchange("ff ff fd 00 01 03 00 01 19 4e",
             "ff ff fd 00 01 07 00 55 00 60 01 01 4f 44")
    exchange(read_identity, identity)
    for reset, completed in ((reboot, b"[EVENT] Reboot complete\n"),
                             (factory_reset, b"[EVENT] Factory reset complete\n")):
        # Both operations recenter the simulated goal and keep ID 1 at 1 Mbps.
        exchange("ff ff fd 00 01 09 00 03 74 00 12 08 00 00 47 61", ack)
        exchange(read_goal, "ff ff fd 00 01 08 00 55 00 12 08 00 00 19 d0")
        exchange(reset, ack)
        # The status packet can arrive before the deferred reset callback runs.
        receive(events, until=completed)
        exchange(read_goal, "ff ff fd 00 01 08 00 55 00 00 08 00 00 1c 38")
        exchange(read_identity, identity)


def main(executable):
    master, slave = os.openpty()
    try:
        with subprocess.Popen([executable, os.ttyname(slave)], stdout=subprocess.PIPE) as child:
            try:
                receive(child.stdout.fileno(), until=b"Slave device initialized and ready")
                exercise(master, child.stdout.fileno())
            finally:
                child.terminate()
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    raise
            if child.returncode:
                raise RuntimeError(f"servo exited with status {child.returncode}")
    finally:
        os.close(master)
        os.close(slave)
    print("Linux servo pseudo-terminal test passed")


if __name__ == "__main__":
    main(sys.argv[1])
