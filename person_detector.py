"""Hailo-8 COCO person detection. Input is a camera JPEG, output is normalized boxes."""
import io
import json
import select
import socket
import struct
import subprocess
import sys
import threading
import math
import os
from pathlib import Path
import time
from contextlib import contextmanager
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout

MODEL = Path(__file__).resolve().parent / 'models' / 'yolov8s_h8.hef'
POSE_MODEL = MODEL.with_name('yolov8s_pose_h8.hef')
SIZE = 640
THRESHOLD = .50


def person_boxes(rows, width, height, left, top):
    """Undo the input letterbox. Hailo NMS provides ymin,xmin,ymax,xmax,score."""
    boxes = []
    for row in rows:
        y0, x0, y1, x1, score = map(float, row)
        if not all(map(math.isfinite, (y0, x0, y1, x1, score))) or not THRESHOLD <= score <= 1:
            continue
        x0, x1 = (max(0., min(1., (v * SIZE - left) / width)) for v in (x0, x1))
        y0, y1 = (max(0., min(1., (v * SIZE - top) / height)) for v in (y0, y1))
        if x1 <= x0 or y1 <= y0:
            continue
        boxes.append([round(v, 4) for v in (x0, y0, x1, y1, score)])
    return boxes


@contextmanager
def detector():
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    import hailo_platform as hailo
    import numpy as np
    from PIL import Image
    from contextlib import ExitStack
    with hailo.VDevice() as device, ExitStack() as stack:
        def network(path):
            hef = hailo.HEF(str(path))
            config = hailo.ConfigureParams.create_from_hef(hef, interface=hailo.HailoStreamInterface.PCIe)
            group, = device.configure(hef, config)
            inputs = hailo.InputVStreamParams.make_from_network_group(
                group, quantized=True, format_type=hailo.FormatType.UINT8, timeout_ms=500)
            outputs = hailo.OutputVStreamParams.make_from_network_group(
                group, quantized=False, format_type=hailo.FormatType.FLOAT32, timeout_ms=500)
            name, = inputs
            pipe = stack.enter_context(hailo.InferVStreams(group, inputs, outputs))
            def run(batch):
                with group.activate(group.create_params()):
                    return pipe.infer({name: batch})
            return run

        localize = None
        detect_boxes = network(MODEL)
        if POSE_MODEL.is_file():
            from pose_decoder import pose_people
            localize = network(POSE_MODEL)
        batch = np.empty((1, SIZE, SIZE, 3), np.uint8)
        def detect(jpeg, partial=None):
            stamp = round(time.time() * 1000)
            with Image.open(io.BytesIO(jpeg)) as img:
                ratio = SIZE / max(img.size)
                w, h = (max(1, round(n * ratio)) for n in img.size)
                left, top = (SIZE - w) // 2, (SIZE - h) // 2
                img.draft('RGB', (w,h))
                rgb = img.convert('RGB') if img.mode != 'RGB' else img
                batch.fill(114)
                batch[0,top:top+h,left:left+w] = rgb.resize((w,h), Image.Resampling.BILINEAR)
                nms, = detect_boxes(batch).values()
                boxes = person_boxes(nms[0][0], w, h, left, top)[:12]
                if localize is None:
                    return boxes
                if partial is not None:
                    partial.extend(boxes)
                legs = [None] * len(boxes)
                if boxes:
                    # A square crop preserves the person's full height and
                    # avoids spending pose resolution on the letterbox bars.
                    width, height = rgb.size
                    centers = [(b[0]+b[2])*.5*width for b in boxes]
                    mid = (max(centers)+min(centers))/2
                    # One inference per pass, even with multiple people.
                    # Use the full view when they won't fit in one crop.
                    if max(centers)-min(centers) > .74*height:
                        candidates = [row[:5]+[row[5][11:]] for row in
                            pose_people(localize(batch),w,h,left,top,threshold=.45)]
                    else:
                        x = max(0,min(width-height,round(mid-height/2)))
                        crop = rgb.crop((x,0,x+height,height))
                        batch[0] = crop.resize((SIZE,SIZE), Image.Resampling.BILINEAR)
                        rows = pose_people(localize(batch),SIZE,SIZE,0,0,threshold=.45)
                        candidates = []
                        for x0,y0,x1,y1,confidence,joints in rows:
                            for pt in joints[11:]:
                                pt[0] = round((x + pt[0]*height)/width, 4)
                            candidates.append([(x+x0*height)/width,y0,(x+x1*height)/width,y1,confidence,joints[11:]])
                    legs = associate_legs(boxes, candidates)
                # Old clients ignore non-array entries. Keep the original
                # rectangles even when no confident pose was detected.
                return boxes + [{'poseMs':stamp, 'legs':legs}]
        yield detect


def associate_legs(boxes, candidates):
    result = [None]*len(boxes)
    pairs = []
    for i,(a,b,c,d,_) in enumerate(boxes):
        for j,(x0,y0,x1,y1,score,_) in enumerate(candidates):
            common = max(0,min(c,x1)-max(a,x0))*max(0,min(d,y1)-max(b,y0))
            overlap = common/((x1-x0)*(y1-y0)+(c-a)*(d-b)-common)
            if overlap >= .32:
                pairs.append((overlap*score,i,j))
    used = set()
    for _,i,j in sorted(pairs,key=lambda pair: -pair[0]):
        if result[i] is None and j not in used:
            result[i] = candidates[j][-1]
            used.add(j)
    return result


# Keep the accelerator and native runtime in a separate process. One request at
# a time, no frame backlog. Without a fresh result the camera still streams.


def _serve(link, stream, detect):
    # The camera subprocess has an 85ms response deadline. Drop late pose
    # results within this process so a single slow frame cannot reset Hailo.
    # Only the worker uses the accelerator, and no work ever queues behind it.
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = None
        link.sendall(b'R')
        while True:
            header = stream.read(4)
            if not header:
                break
            length, = struct.unpack('!I', header)
            if not 0 < length <= 1_000_000:
                break
            jpeg = stream.read(length)
            if len(jpeg) != length:
                break
            rows = None
            if pending is None or pending.done():
                if pending is not None:
                    pending.result()  # propagate any delayed native failure
                partial = []
                pending = pool.submit(detect, jpeg, partial)
                try:
                    rows = pending.result(timeout=.068)
                    pending = None
                except FutureTimeout:
                    rows = partial.copy() or None
            result = json.dumps(rows, separators=(',', ':'), allow_nan=False).encode()
            link.sendall(struct.pack('!H', len(result)) + result)


def _run(link):
    with link, link.makefile('rb') as stream, detector() as detect:
        _serve(link, stream, detect)


class People:
    def __init__(self):
        self.lock = threading.Lock()
        self.process = self.link = None
        self.retry_at = 0

    def _open(self):
        self.link, peer = socket.socketpair()
        with peer:
            self.process = subprocess.Popen(
                [sys.executable, '-B', str(Path(__file__).resolve()), str(peer.fileno())],
                pass_fds=(peer.fileno(),), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
        self.link.settimeout(.085)
        self.ready = False
        self.started = time.monotonic()

    def _close(self):
        if self.link:
            self.link.close()
            self.link = None
        if self.process:
            if self.process.poll() is None:
                self.process.terminate()
            try:
                self.process.wait(.15)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process = None

    def close(self):
        with self.lock:
            self._close()

    def _read(self, n):
        chunks = bytearray()
        while len(chunks) < n:
            part = self.link.recv(n - len(chunks))
            if not part:
                raise ConnectionError('Detector exited')
            chunks.extend(part)
        return bytes(chunks)

    def boxes(self, jpeg):
        if time.monotonic() < self.retry_at or not self.lock.acquire(timeout=.022):
            return b'null'
        try:
            if self.process is None:
                self._open()
            if not self.ready:
                if not select.select([self.link], [], [], 0)[0]:
                    if time.monotonic() - self.started > 6:
                        raise TimeoutError('Detector startup timed out')
                    return b'null'
                if self._read(1) != b'R':
                    raise ConnectionError('Detector failed to start')
                self.ready = True
            self.link.sendall(struct.pack('!I', len(jpeg)) + jpeg)
            size, = struct.unpack('!H', self._read(2))
            if not 2 <= size <= 6000:
                raise ValueError('Invalid detection size')
            return self._read(size)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print('Person detection unavailable:', error, file=sys.stderr)
            self.retry_at = time.monotonic() + 10
            self._close()
            return b'null'
        finally:
            self.lock.release()


if __name__ == '__main__':
    _run(socket.socket(fileno=int(sys.argv[1])))
