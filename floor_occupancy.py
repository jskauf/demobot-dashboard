"""Latest-only LiDAR fusion. This worker cannot issue a motor or map command."""
import json
from pathlib import Path
import select
import shutil
import subprocess
import threading


class LiveFloor:
    def __init__(self):
        self.changed = threading.Event()
        self.current = None
        self.publication_lock = threading.RLock()
        self.invalidate = None

    def publish(self, frame):
        with self.publication_lock:
            if self.invalidate:
                self.invalidate()
            self.current = frame

    def read(self, ticket, scan_id, clock_ms):
        frame = self.current
        if (frame and frame['ticket'] == ticket and 0 < frame['scanId'] <= scan_id
                and -20 <= clock_ms - frame['stampMs'] <= 300):
            return frame
        return None

    def run(self, root, snapshot, stop):
        node = shutil.which('node') or str(Path.home() / '.local/bin/node')
        while not stop.is_set():
            try:
                self._collect([node, str(root / 'floor_worker.js')], snapshot, stop)
            except (OSError, ValueError, KeyError, TypeError) as error:
                print('Occupancy worker interrupted', str(error)[:120], flush=True)
            finally:
                self.publish(None)
            stop.wait(1)

    def _collect(self, command, snapshot, stop):
        worker = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        last = None
        try:
            while not stop.is_set():
                if not self.changed.wait(.15):
                    continue
                self.changed.clear()
                data = snapshot(last)
                if not data:
                    continue
                worker.stdin.write(json.dumps(data, separators=(',', ':'), allow_nan=False).encode()+b'\n')
                worker.stdin.flush()
                if not select.select([worker.stdout], [], [], .5)[0]:
                    raise TimeoutError('floor response timed out')
                result = json.loads(worker.stdout.readline(1024*1024))
                last = data['lidar']['id']
                if result and result['scanId'] == last and result['ticket'] == data['mapping']['reset']['ticket']:
                    self.publish(result)
        finally:
            if worker.poll() is None:
                worker.terminate()
                try:
                    worker.wait(timeout=.5)
                except subprocess.TimeoutExpired:
                    worker.kill()
            worker.wait()
            worker.stdin.close()
            worker.stdout.close()
