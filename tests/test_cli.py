# SPDX-License-Identifier: Apache-2.0
"""Exercise the shell entry points and SDK on a PTY and loopback only."""
import json
import os
from pathlib import Path
import pty
import select
import signal
import socket
import struct
import subprocess
import sys
import time
import tty
from contextlib import ExitStack
from hashlib import sha256
from ipaddress import IPv4Address

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from check_images import firmware_version, APPLICATIONS

CLI = ["node", "tools/sdk/dist/cli.js"]
# H5 has fixed ports. Give concurrent Linux package and transfer tests
# distinct loopback addresses so they cannot consume each other's packets.
HOST = str(IPv4Address("127.0.0.1") + os.getpid()) if sys.platform == "linux" else "127.0.0.1"
UID = bytes(range(1, 13))


def u16(data, index):
    return struct.unpack_from("<H", data, index)[0]


def crc16(data):
    crc = 0
    for x in data:
        crc ^= x << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x8005 if crc & 0x8000 else 0)) & 0xffff
    return struct.pack("<H", crc)


def application(model):
    fw = next(firmware_version(key) for key, (_, number, _) in APPLICATIONS.items() if number == model)
    table = bytearray(4096)
    struct.pack_into("<H4xBBB", table, 0, model, fw, 7, 8)
    table[28:40] = table[2828:2840] = UID
    table[39], table[59], table[65] = (1 if model == 210 else UID[-1]), 8, 8
    table[80:92] = b"BPRF" + bytes([1,0,250,0,6,84,96,0])
    table[768], table[770] = 1, 32
    struct.pack_into("<H", table, 50, 5006)
    return table


def reply(table, packet):
    assert packet[:4] == b"\xff\xff\xfd\x00" and crc16(packet[:-2]) == packet[-2:]
    device, op = packet[4], packet[7]
    if device != table[7]:
        return b""
    if op == 1:
        payload = table[:2] + table[6:7]
    elif op == 2:
        start, size = struct.unpack_from("<HH", packet, 8)
        payload = table[start:start + size]
    elif op == 3:
        start = u16(packet, 8)
        assert start in (7, 39, 59) and len(packet) == 13
        table[start] = packet[10]
        if start == 59:
            table[65] = table[59]
        if start == 39:
            table[770] = table[39] << 5
        payload = b""
    else:
        assert op in (8, 0xa0)
        payload = b""
    message = packet[:5] + struct.pack("<HBB", 4 + len(payload), 0x55, 0) + payload
    return message + crc16(message)


class Rig(ExitStack):
    def __init__(self, image, hat=False, h5=False, udp=False):
        super().__init__()
        self.hat = hat
        self.image = Path(image)
        self.product = "k1_hat_h5" if h5 else "k1_hat_c5" if hat else "k1_imu_rev07"
        self.app = application(210 if h5 else 213 if hat else 6040)
        self.hub = application(210)
        self.udp = udp
        self.other_loader = False
        self.loader_peer = None
        self.flash_failures = 0
        self.drop_commit = False
        self.drop_writes = 0
        self.loader = h5 and not udp
        self.packets = []
        self.interrupt_write = False
        self.sockets = {}
        self.stream = None
        self.peer = None
        if udp:
            sock = self.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sock.bind((HOST, 5008))
            self.sockets[sock] = 5008
        elif hat:
            for port, socktype in [(5008, socket.SOCK_DGRAM), (5006, socket.SOCK_DGRAM),
                                   (5006, socket.SOCK_STREAM)]:
                sock = self.enter_context(socket.socket(socket.AF_INET, socktype))
                if socktype == socket.SOCK_STREAM:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.bind((HOST, port))
                self.sockets[sock] = port
                if socktype == socket.SOCK_STREAM:
                    sock.listen(1)
                    self.listener = sock
        else:
            self.master, slave = pty.openpty()
            self.callback(os.close, self.master)
            self.callback(os.close, slave)
            tty.setraw(slave)
            self.port = os.ttyname(slave)
            self.sockets[self.master] = 0

    def packet(self, msg, hub=False):
        self.packets.append((hub, msg[7]))
        if hub:
            return reply(self.hub, msg)
        if self.hat:
            assert self.hub[59] == (2 if self.loader else 8)
        if msg[3] == 11 and msg[4] != 1:
            return b""
        if not self.loader and msg[3] == 11 and not self.other_loader:
            return b""
        if not self.loader and msg[3] != 11:
            self.loader = msg[7] == 0xa0
            return reply(self.app, msg)
        assert msg[3] == 11
        if not self.peer:
            self.peer = subprocess.Popen(["tests/build/boot_peer", self.product, self.image,
                                          *(["udp"] if self.udp else ["1"] if self.app[7] == 1 else [])],
                                         env=dict(os.environ, TEST_FLASH_FAILURES=str(self.flash_failures)),
                                         stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            self.enter_context(self.peer)
            self.callback(self.peer.kill)
        self.peer.stdin.write(struct.pack("<I", 115200) + msg)
        self.peer.stdin.flush()
        assert select.select([self.peer.stdout], [], [], 3)[0]
        head = self.peer.stdout.read(7)
        response = head + self.peer.stdout.read(u16(head, 5))
        if msg[7] == 0x46:
            self.loader = False
            self.peer.stdin.close()
            assert self.peer.wait(timeout=3) == 0
            if self.hat:
                # The simulated C5 reports the new version only after RUN.
                self.app[6] = firmware_version(self.product)
        return response

    def service(self, child):
        buf = bytearray()
        end = time.monotonic() + 40
        while child.poll() is None:
            assert time.monotonic() < end, "CLI stalled"
            for sock in select.select(list(self.sockets), [], [], 0.03)[0]:
                if self.udp:
                    msg, addr = sock.recvfrom(4096)
                    if msg[3] == 11:
                        if msg[7] == 0x41:
                            self.loader_peer = addr
                        if self.loader_peer is not None:
                            assert addr == self.loader_peer, "UDP peer changed during transfer"
                        if msg[7] == 0x44:
                            self.loader_peer = None
                    response = self.packet(msg)
                    if msg[7] == 0x42 and self.drop_writes:
                        self.drop_writes -= 1
                        if not self.drop_writes:
                            # Simulate expiry of the peer lock and a reboot into a blank loader.
                            self.peer.kill()
                            self.peer.wait(timeout=3)
                            self.peer = self.loader_peer = None
                    elif msg[7] == 0x44 and self.drop_commit:
                        self.drop_commit = False
                    elif msg[7] == 0x42 and self.interrupt_write:
                        self.interrupt_write = False  # drop one ACK to force a retry
                    elif response:
                        sock.sendto(response, addr)
                    continue
                if self.hat and sock == self.listener:
                    self.stream, _ = sock.accept()
                    self.enter_context(self.stream)
                    self.sockets[self.stream] = 5006
                    continue
                if self.hat and sock != self.stream:
                    msg, addr = sock.recvfrom(4096)
                    hub = self.sockets[sock] == 5008
                    assert hub or self.hub[39] == 1
                    response = self.packet(msg, hub)
                    if response:
                        sock.sendto(response, addr)
                    continue
                if self.hat:
                    data = sock.recv(8192)
                    if not data:
                        self.sockets.pop(sock)
                        sock.close()
                        continue
                    assert self.hub[39] == 0
                else:
                    data = os.read(self.master, 8192)
                buf.extend(data)
                if len(buf) < 7 or len(buf) < 7 + u16(buf, 5):
                    continue
                assert len(buf) == 7 + u16(buf, 5)
                response = self.packet(bytes(buf))
                if self.interrupt_write and buf[7] == 0x42:
                    self.interrupt_write = False
                    child.send_signal(signal.SIGINT)
                buf.clear()
                if self.hat:
                    sock.sendall(response)
                elif response:
                    os.write(self.master, response[:3])
                    os.write(self.master, response[3:])

    def run(self, *args, error=None):
        with subprocess.Popen([*args, "--json"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as child:
            try:
                self.service(child)
            finally:
                if child.poll() is None:
                    child.kill()
            out, err = child.communicate(timeout=5)
        assert child.returncode == (1 if error else 0), (out, err)
        doc = json.loads(out)
        assert doc["schema"] == 1 and doc["ok"] == (not error)
        if error:
            assert doc["error"]["code"] == error, doc
        return doc

    def flash(self, *extra):
        args = (["scripts/robots/k1/flash_c5_app.sh", "--board-revision", "rev07", "--hat", HOST,
                 "--h5-id", "7", "--h5-uid", UID.hex()] if self.hat else
                ["scripts/k1_imu_rev07/flash_app.sh", "--port", self.port])
        args += ["--app", self.image, "--id", "7", "--sha256", sha256(self.image.read_bytes()).hexdigest(), *extra]
        before = len(self.packets)
        assert self.run(*args)["result"]["dryRun"] and len(self.packets) == before
        report = self.run(*args, "--execute")["evidence"]
        assert report["installed"]["appValid"] and report["reconnected"]["identity"]["id"] == 7
        assert self.packets.count((False, 0x41)) == self.packets.count((False, 0x44)) == 1
        if self.hat:
            assert report["identity"]["firmwareVersion"] == 1
            assert report["reconnected"]["identity"]["firmwareVersion"] == firmware_version(self.product)
            assert report["restored"] and self.hub[39] == 1 and self.hub[59] == self.hub[65] == 8
        else:
            assert report["reconnected"]["uid"] == UID.hex()


def main(c5, imu, h5):
    for case, error in (("busy", "E_IDENTITY"), ("wrong_uid", "E_LOADER"), ("fixed_id", None)):
        with Rig(imu) as rig:
            rig.other_loader = case == "busy"
            if case == "wrong_uid":
                rig.app[28] ^= 1
            result = rig.run(*CLI, "entry", "--port", rig.port, "--id", "7", "--board",
                             "cyclo_imu_h5-rev07", "--execute", "--timeout", "100", error=error)
            assert (False, 0x41) not in rig.packets
            assert ((False, 0xa0) in rig.packets) == (case != "busy")
            if not error:
                assert result["result"]["bootloaderVersion"] == 1
    print("IMU PTY: occupied bus, wrong MCU and fixed recovery address checks passed")
    with Rig(h5, h5=True) as rig:
        app = ["--bin", h5, "--sha256", sha256(Path(h5).read_bytes()).hexdigest()]
        target = ["--id", "7", "--port", rig.port]
        result = rig.run("scripts/robots/k1/flash_h5_app.sh", "--board-revision", "rev07",
                         *target, *app, "--no-enter", "--no-reboot", "--execute")
        assert result["evidence"]["installed"]["appValid"]
        check = [*target, "--board", "k1_hat_h5-rev07", "--app", *app[1:]]
        assert rig.run(*CLI, "verify", *check)["result"]["verified"]
        rig.run(*CLI, "flash", *check, "--execute", "--expect-empty", error="E_FLASH")
        assert rig.packets.count((False, 0x41)) == 1 and (False, 0x46) not in rig.packets
        print("H5 PTY: active-loader update, verification and nonempty guard passed")
    with Rig(h5, h5=True, udp=True) as rig:
        rig.interrupt_write = True
        result = rig.run(*CLI, "flash", "--board", "k1_hat_h5-rev07", "--id", "7",
                         "--udp", HOST + ":5008", "--app", h5, *app[2:],
                         "--from-app", "--execute", "--run")
        assert result["evidence"]["reconnected"]["uid"] == UID.hex()
        assert not rig.interrupt_write and rig.packets.count((False, 0x41)) == 1
        print("H5 UDP: entry, lost write ACK, transfer and restart passed")
    udp = [*CLI, "flash", "--board", "k1_hat_h5-rev07", "--id", "7",
           "--udp", HOST + ":5008", "--app", h5, *app[2:], "--from-app", "--execute", "--run"]
    for failures, unlimited in [(3, False), (4, False), (4, True)]:
        with Rig(h5, h5=True, udp=True) as rig:
            rig.flash_failures = failures
            stop = failures > 3 and not unlimited
            result = rig.run(*udp, *(["--retry-until-success"] if unlimited else []),
                             error="E_FLASH" if stop else None)
            assert rig.packets.count((False, 0x41)) == (4 if stop else failures + 1)
            assert rig.packets.count((False, 0x46)) == (0 if stop else 1)
            assert result["evidence"]["flashRestarts"] == (3 if stop else failures)
    with Rig(h5, h5=True, udp=True) as rig:
        rig.drop_commit = True
        result = rig.run(*udp)
        assert not rig.drop_commit and result["evidence"]["linkRecoveries"] == 1
        assert rig.packets.count((False, 0x41)) == 1
        assert result["evidence"]["reconnected"]["uid"] == UID.hex()
    with Rig(h5, h5=True, udp=True) as rig:
        rig.drop_writes = 3
        result = rig.run(*udp)
        assert not rig.drop_writes and result["evidence"]["linkRecoveries"] == 1
        assert rig.packets.count((False, 0x41)) == 2
        assert result["evidence"]["installed"]["appValid"]
    print("H5 UDP: retry limits, link recovery and lost COMMIT without re-erase passed")
    with Rig(imu) as rig:
        target = ["--port", rig.port, "--id", "7", "--board", "cyclo_imu_h5-rev07"]
        rig.run(*CLI, "status", *target)
        rig.run(*CLI, "dxl-read", *target, "--register", "ID")
        assert all(op in (1, 2) for _, op in rig.packets)
        rig.flash()
        rig.run(*CLI, "dxl-write", *target, "--register", "ID", "--value", "202", "--execute", "--timeout", "80")
        assert rig.app[7] == 202
        print("IMU PTY: read-only status, app entry, transfer, restart, UID and ID readback passed")
    with Rig(c5, hat=True) as rig:
        target = ["--id", "7", "--board", "k1_hat_c5-rev07", "--hat", HOST, "--h5-id", "7",
                  "--run", "--app", c5, "--sha256", sha256(Path(c5).read_bytes()).hexdigest()]
        rig.run(*CLI, "flash", *target, "--execute", "--h5-uid", "12" * 12, error="E_ROUTE")
        assert all(hub and op in (1, 2) for hub, op in rig.packets)
        rig.app[6] = 1  # Start from the first compatible C5 application.
        rig.flash()
        print("C5 loopback: H5 UID guard, FW1 entry, TCP update, restore UDP/6 Mbps, version readback passed")
    with Rig(c5, hat=True) as rig:
        rig.interrupt_write = True
        doc = rig.run(*CLI, "flash", *target, "--execute", "--from-app", "--h5-uid", UID.hex(), error="E_FLASH")
        assert doc["evidence"]["restored"] and rig.hub[39] == 1 and rig.hub[59] == rig.hub[65] == 8
        assert (False, 0x42) in rig.packets and (False, 0x44) not in rig.packets
        print("C5 interrupted during WRITE: no COMMIT, restored UDP/6 Mbps")


if __name__ == "__main__":
    main(*sys.argv[1:])
