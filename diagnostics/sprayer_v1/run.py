"""Offline cross-check. Run with Python 3.9+ and clang++ on trusted local source."""
import argparse
import hashlib
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
DEFAULT_REPO = HERE.parent.parent
WIRE = struct.Struct("=IB3x8s")  # classic Linux CAN frame, independent of dashboard


class Bus:
    def __init__(self, process):
        self.process = process
        self.ms = 0
        self.sent = []
        self.count = 0

    def send(self, frame):
        self.sent.append(frame)
        return len(frame)

    def loop(self, expected, frame=None, *, deliver=True):
        request = [-1, 0]
        if frame is not None:
            ident, dlc, data = WIRE.unpack(frame)
            request = [ident, dlc, *data[:dlc]]
        print(self.ms, *request, file=self.process.stdin, flush=True)
        result = list(map(int, self.process.stdout.readline().split()))
        # Independent observation of PWM, valve, direction A and direction B.
        pins = [value for pct in expected for value in (pct * 255 // 100, int(pct > 0), int(pct > 0), 0)]
        assert result[:8] == pins, (self.ms, result[:8], pins)
        assert (len(result) - 8) % 10 == 0
        replies = []
        for start in range(8, len(result), 10):
            ident, dlc, *data = result[start:start+10]
            assert (ident, dlc, data[7]) == (0x121, 8, 1)
            if deliver:
                self.service.receive(WIRE.pack(ident, dlc, bytes(data)))
            replies.append(data)
        return replies

    def tx(self, speeds=None):
        self.sent.clear()
        self.service.transmit(self)
        if speeds is None:
            assert not self.sent, self.sent
            return
        packet, = self.sent
        self.count += 1
        flags = (speeds[0] > 0) | ((speeds[1] > 0) << 1)
        want = bytes([flags, *speeds, self.count % 256])
        ident, dlc, data = WIRE.unpack(packet)
        assert (ident, dlc, data[:4]) == (0x120, 4, want), (self.ms, self.sent)
        return packet

    def command(self, speeds, *, ready=True, queued=None):
        packet = self.tx(speeds)
        if queued is not None:
            self.service.receive(WIRE.pack(0x121, 8, bytes(queued)))
            state = self.service.status()
            assert state["enabled"] and not state["ready"]
        replies = self.loop(speeds, packet)
        expected = [*WIRE.unpack(packet)[2][:4], 0, 0, self.count % 256, 1]
        assert replies and all(data == expected for data in replies), (self.ms, replies, expected)
        status = self.service.status()
        assert status["ready"] == ready and status["applied"] == list(speeds), status

    def enable(self, *, queued=None):
        code, body = self.service.request({"action": "enable"})
        assert code == 200 and not self.service.status()["ready"], body
        self.session = body["session"]
        self.ui_seq = 0
        self.command((0, 0), queued=queued)

    def hold(self, speeds, *, delay=100, response=200):
        self.ui_seq += 1
        code, body = self.service.request(dict(action="hold", session=self.session, seq=self.ui_seq,
                                               timeMs=self.service.status()["clockMs"], speeds=list(speeds)))
        assert code == response, body
        if code == 200:
            self.ms += delay
            self.command(speeds)


def exercise(bus, service_cls):
    zero = (0, 0)
    interlock = ""
    svc = bus.service = service_cls(lambda: interlock, clock=lambda: bus.ms / 1000)
    bus.tx()
    assert svc.request(dict(action="enable"))[0] == 409
    for ms in (0, 99, 100, 200, 300, 400, 500, 600):
        bus.ms = ms
        replies = bus.loop(zero)
        assert replies == ([[0] * 7 + [1]] if ms >= 100 else [])
        bus.tx()
    assert svc.status()["online"] and not svc.status()["enabled"]
    print("PASS  Startup through 600 ms: pins off, 10 Hz status, no host TX")
    bus.ms += 10
    bus.enable()
    print("PASS  Enable waits for firmware OFF acknowledgement")
    bus.hold((25, 0))
    bus.hold((0, 0), delay=1)
    bus.hold((0, 40))
    bus.hold((25, 40))
    bus.hold((0, 40))
    bus.hold((0, 0), delay=1)
    print("PASS  Individual pumps, both, partial and full release, PWM/valves/direction and status")
    while bus.count < 257:
        bus.hold((1, 100))
    print("PASS  Command sequence and firmware count 255 -> 0 -> 1 at 10 Hz")
    # Keep status and the CAN link healthy while the operator stops sending holds.
    # The last hold was requested 100 ms before the last command.
    bus.ms += 100
    bus.command((1, 100))
    bus.ms += 60
    bus.command(zero, ready=False)
    assert not svc.status()["enabled"]
    bus.hold((1, 100), response=409)
    print("PASS  Expired hold cancels ownership and sends OFF")
    bus.enable()
    active = (35, 80)
    bus.hold(active)
    # Disconnect both directions. Observe board pins independently of status.
    origin = bus.ms
    for elapsed in (100, 200, 300, 400, 500):
        bus.ms = origin + elapsed
        status, = bus.loop(active, deliver=False)
        assert status[:3] == [3, *active] and status[4] == 0
        bus.sent.clear()
        svc.transmit(bus)
        if elapsed == 100:
            assert len(bus.sent) == 1  # drop the next renewal and its acknowledgement
        else:
            if elapsed == 200:
                assert bus.sent and not svc.status()["enabled"]
            for packet in bus.sent:
                assert WIRE.unpack(packet)[2][:3] == bytes(3)  # discard host OFF
    bus.ms = origin + 501
    assert bus.loop(zero, deliver=False) == []
    bus.ms = origin + 600
    status, = bus.loop(zero)
    assert status[:3] == [0, 0, 0] and status[4] == 1
    assert svc.status()["faults"] == 1 and not svc.status()["enabled"]
    print("PASS  Simulated link loss: on at 500 ms, off at 501 ms, timeout status at 600 ms")
    bus.hold(active, response=409)
    # A periodic status can already be queued when the host sends a new OFF.
    bus.ms += 100
    duplicate, = bus.loop(zero, deliver=False)
    assert duplicate == status
    bus.enable(queued=duplicate)
    print("PASS  Queued idle-timeout heartbeat neither cancels nor confirms OFF")
    assert svc.status()["faults"] == 0
    bus.hold(active)
    print("PASS  Old session rejected, new OFF clears timeout, fresh hold accepted")
    interlock = "Drive no longer parked"
    bus.command(zero, ready=False)
    assert not svc.status()["enabled"]
    print("PASS  Interlock sends OFF and cancels session")
    interlock = ""
    bus.enable()
    bus.hold(active)
    assert svc.request(dict(action="stop"))[0] == 200
    bus.tx(zero)  # deliberately discard the first stop
    assert svc.request(dict(action="enable"))[0] == 409
    bus.ms += 50
    bus.tx()  # no fresh feedback yet
    bus.ms += 50
    still_on, = bus.loop(active)
    assert still_on[:3] == [3, *active]
    retry = bus.tx(zero)
    stopped, = bus.loop(zero, retry)
    # One transmitted packet never reached the board, so count trails sequence.
    assert stopped == [0, 0, 0, bus.count % 256, 0, 0, (bus.count-1) % 256, 1]
    assert svc.status()["applied"] == [0, 0] and not svc.status()["enabled"]
    bus.ms += 100
    bus.loop(zero)
    bus.tx()
    print("PASS  Lost OFF retried after fresh ON status, retries cease after OFF")


def main():
    if not __debug__:
        raise SystemExit("Run without Python optimization so all checks execute")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sketch", type=Path)
    parser.add_argument("--repo", type=Path, default=os.getenv("DASHBOARD_REPO", DEFAULT_REPO))
    args = parser.parse_args()
    repo = args.repo.resolve()
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(repo))
    from sprayer_service import SprayerService
    for source in (args.sketch, repo / "sprayer_can.py", repo / "sprayer_service.py"):
        print(source.name, hashlib.sha256(source.read_bytes()).hexdigest())
    with tempfile.TemporaryDirectory() as tmp:
        binary = str(Path(tmp) / "node")
        subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-I", str(HERE), "-x", "c++",
                        str(args.sketch.resolve()), str(HERE / "simulator.cpp"), "-o", binary],
                       check=True, env=dict(os.environ, TMPDIR=tmp))
        with subprocess.Popen([binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as proc:
            exercise(Bus(proc), SprayerService)
            proc.stdin.close()
            assert proc.wait(timeout=5) == 0


if __name__ == "__main__":
    main()
