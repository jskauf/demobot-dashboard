"""Live diagnostics by PID, or recent metadata with --recent. Never stores recordings."""
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
import threading
import time


MEMFD_NAME = 'botbox-voice-diagnostics'

class History:
    """Bounded metadata only, written off the decoder thread."""
    LIMIT = 256 * 1024

    def __init__(self, directory=None):
        self.path = (directory or Path.home()/'.local/state/botbox-voice')/'events.jsonl'
        self.work = Queue(maxsize=64)
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._drain, daemon=True, name='voice-history')
        self.thread.start()

    def add(self, event):
        # No transcript, PCM, arbitrary exception text, operator data or secrets.
        row = {'timeMs':round(time.time()*1000)}
        for key in ('event','clipping','accepted','confidence','lagMs','endpointMs','keyword',
                    'earlyStop','noiseDb','endpoint','category','peakDb','gaps'):
            if key in event:
                row[key] = event[key]
        try:
            self.work.put_nowait(row)
        except Full:
            pass

    def close(self):
        self.done.set()
        self.thread.join(timeout=.25)

    def _drain(self):
        from queue import Empty
        try:
            self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            while not self.done.is_set() or not self.work.empty():
                try:
                    row = self.work.get(timeout=.08)
                except Empty:
                    continue
                if self.path.exists() and self.path.stat().st_size >= self.LIMIT:
                    self.path.replace(self.path.with_suffix('.previous.jsonl'))
                fd = os.open(self.path, os.O_WRONLY|os.O_APPEND|os.O_CREAT|os.O_NOFOLLOW, 0o600)
                with os.fdopen(fd,'a') as stream:
                    stream.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')
        except (ValueError, TypeError, OSError):
            # A full or read-only disk must not change the Stop path.
            return


class VoiceDiagnostics:
    def __init__(self):
        self.fd = None
        self.recognitions = deque(maxlen=12)
        self.gaps = 0
        self.last_gap = None

    def __enter__(self):
        self.history = History()
        self.history.add({'event':'start'})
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
        self.history.add({'event':'end','gaps':self.gaps})
        self.history.close()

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
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            return
        row = {'monotonic_ms': round(stamp), 'lagMs': round(time.monotonic()*1000-stamp),
               'reason': str(event.get('reason') or '')[:80]}
        if event.get('event') == 'audio_gap':
            self.gaps += 1
            self.last_gap = row
        elif event.get('event') in ('interrupt','signal'):
            self.history.add({**event, 'lagMs':row['lagMs']})
            return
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
        self.history.add({**event,'lagMs':row['lagMs']})
        if self.fd is None:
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
    parser.add_argument('pid', type=int, nargs='?')
    parser.add_argument('--recent',action='store_true')
    opts = parser.parse_args()
    if opts.recent:
        recent = deque(maxlen=32)
        directory = Path.home()/'.local/state/botbox-voice'
        for name in ['events.previous.jsonl','events.jsonl']:
            try:
                with (directory/name).open() as stream:
                    for line in stream:
                        try:
                            recent.append(json.loads(line))
                        except ValueError:
                            continue
            except FileNotFoundError:
                continue
        print(json.dumps(list(recent),indent=2))
    elif opts.pid:
        print(json.dumps(read_session(opts.pid),indent=2))
    else:
        parser.error('Provide a listener PID or --recent')
