"""Current listener diagnostics; inspect on Linux with python3 voice_diagnostics.py PID."""
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import time


MEMFD_NAME = 'botbox-voice-diagnostics'


class VoiceDiagnostics:
    def __init__(self):
        self.fd = None
        self.recognitions = deque(maxlen=12)
        self.gaps = 0
        self.last_gap = None

    def __enter__(self):
        if hasattr(os, 'memfd_create'):
            try:
                self.fd = os.memfd_create(MEMFD_NAME, os.MFD_CLOEXEC)
                os.fchmod(self.fd, 0o600)
                self.write()
            except OSError:
                self.close()
        return self

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def __exit__(self, *_):
        self.close()

    def write(self):
        payload = json.dumps({'recognitions': list(self.recognitions), 'audioGaps': self.gaps,
                              'lastGap': self.last_gap}, allow_nan=False).encode()
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        try:
            os.pwrite(self.fd, payload, 0)
            os.ftruncate(self.fd, len(payload))
        finally:
            fcntl.flock(self.fd, fcntl.LOCK_UN)

    def publish(self, event):
        stamp = event.get('monotonic_ms')
        if self.fd is None or type(stamp) not in (int, float) or not math.isfinite(stamp):
            return
        row = {'monotonic_ms': round(stamp), 'lagMs': round(time.monotonic()*1000-stamp),
               'reason': str(event.get('reason') or '')[:80]}
        if event.get('event') == 'audio_gap':
            self.gaps += 1
            self.last_gap = row
        elif event.get('event') == 'recognition' and type(event.get('accepted')) is bool:
            row['accepted'] = event['accepted']
            row['openEndpoint'] = str(event.get('openEndpoint') or '')[:12]
            for key in ('candidate', 'heard'):
                row[key] = str(event.get(key) or '')[:160]
            for key in ('confidence', 'openConfidence'):
                value = event.get(key)
                row[key] = round(value, 3) if type(value) in (int, float) and 0 <= value <= 1 else None
            self.recognitions.append(row)
        else:
            return
        try:
            self.write()
        except OSError:
            self.close()


def read_session(pid):
    for descriptor in Path(f'/proc/{int(pid)}/fd').iterdir():
        try:
            if os.readlink(descriptor) != f'/memfd:{MEMFD_NAME} (deleted)':
                continue
            with descriptor.open('rb') as stream:
                fcntl.flock(stream, fcntl.LOCK_SH)
                return json.load(stream)
        except FileNotFoundError:
            continue
    raise SystemExit('No live microphone diagnostics for that process')


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pid', type=int)
    print(json.dumps(read_session(parser.parse_args().pid), indent=2))
