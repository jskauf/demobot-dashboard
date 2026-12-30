"""Hailo-8 COCO boxes, with an optional private appearance channel for Follow."""
import base64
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
from contextlib import contextmanager, suppress
from dataclasses import dataclass, field
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FutureTimeout

MODEL = Path(__file__).resolve().parent / 'models' / 'yolov8s_h8.hef'
POSE_MODEL = MODEL.with_name('yolov8s_pose_h8.hef')
REID_MODEL = MODEL.with_name('osnet_x1_0.hef')
REID_DIM = 512
REID_LIMIT = 4
SIZE = 640
THRESHOLD = .50
BEARING_ONLY = 1 << 31  # top bit of the private JPEG length field
WITH_REID = 1 << 30     # only requested by the Pi-local Follow worker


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


def _descriptor(output):
    """Quantize a single dequantized OSNet embedding for cosine matching."""
    import numpy as np
    vec = np.asarray(output, dtype=np.float32).squeeze()
    if vec.shape != (REID_DIM,) or not np.isfinite(vec).all():
        return None
    peak = float(np.abs(vec).max())
    if peak <= 1.e-8:
        return None
    # Peak scaling preserves the direction without clipping large features.
    # The consumer unit-normalizes the signed bytes before computing cosine.
    packed = np.rint((vec / peak) * 127.).astype(np.int8)
    return base64.b64encode(packed.tobytes()).decode('ascii')


def _valid_descriptor(value):
    if not isinstance(value, str) or len(value) != ((REID_DIM+2)//3)*4:
        return None
    try:
        raw = base64.b64decode(value, validate=True)
    except ValueError:
        return None
    return value if len(raw) == REID_DIM and any(raw) else None


def _appearance(rgb, boxes, infer, meta, partial):
    """Publish each finished crop atomically, preserving detector box order."""
    import numpy as np
    from PIL import Image
    width, height = rgb.size
    result = [None] * len(boxes)
    candidates = []
    for i, (x0,y0,x1,y1,score) in enumerate(boxes):
        left, top = round(x0*width), round(y0*height)
        right, bottom = round(x1*width), round(y1*height)
        if right-left >= 12 and bottom-top >= 24:
            candidates.append((score, i, (left,top,right,bottom)))
    ranked = sorted(candidates, key=lambda c: -c[0])[:REID_LIMIT]
    count = len(ranked)
    if not count:
        return result
    def image(rect):
        return rgb.crop(rect).resize((128,256), Image.Resampling.BILINEAR)

    # Batch only within this exposure. Never wait for another frame, reuse
    # identities from earlier frames, or reorder the detector's box indices.
    supported = getattr(infer, 'verified_batches', None)
    if isinstance(supported, set) and count in supported:
        try:
            batch = np.empty((count,256,128,3), dtype=np.uint8)
            for j, (_, _, rect) in enumerate(ranked):
                batch[j] = image(rect)
            vectors = _batch_descriptors(infer, batch)
        except Exception as exc:
            # Retire this size if the driver or output shape changes. Return
            # the boxes only on this frame; never queue a retry past expiry.
            supported.discard(count)
            print(f'OSNet batch {count} disabled: {type(exc).__name__}', file=sys.stderr, flush=True)
            return result
        for (_, i, _), vector in zip(ranked, vectors):
            result[i] = vector
        if partial is not None:
            partial[-1] = dict(meta, reid=result.copy())
        return result

    for _, i, rect in ranked:
        crop = image(rect)
        output, = infer(np.asarray(crop, dtype=np.uint8)[None,...]).values()
        result[i] = _descriptor(output)
        if partial is not None:
            partial[-1] = dict(meta, reid=result.copy())
    return result


def _batch_descriptors(infer, batch):
    import numpy as np
    output, = infer(batch).values()
    out = np.asarray(output)
    if out.ndim < 2 or out.shape[0] != len(batch) or out.size != len(batch)*REID_DIM:
        raise ValueError('Unexpected OSNet batch layout')
    return [_descriptor(row) for row in out]


def _verify_batches(infer, trials=3):
    """Compare order and descriptors against the serial model on synthetic images."""
    import numpy as np
    from statistics import median
    # Different inputs expose replicated, missing or swapped rows. Only the
    # supported sizes survive the check, never the synthetic images or codes.
    rng = np.random.default_rng(157)
    images = rng.integers(0,256,(REID_LIMIT,256,128,3),dtype=np.uint8)
    for i in range(REID_LIMIT):
        images[i,:48*(i+1),:,i%3] = 0
    references = []
    serial = []
    for x in images:
        start = time.monotonic()
        output, = infer(x[None,...]).values()
        references.append(_descriptor(output))
        serial.append((time.monotonic()-start)*1000)
    if None in references or len(set(references)) != len(images):
        raise ValueError('Inconclusive OSNet reference outputs')
    verified = set()
    timing = {'per_crop':round(median(serial),2)}
    for n in range(2,REID_LIMIT+1):
        durations = []
        for i in range(trials):
            order = [(i+j)%len(images) for j in range(n)]
            batch = images[order]
            start = time.monotonic()
            actual = _batch_descriptors(infer,batch)
            durations.append((time.monotonic()-start)*1000)
            if actual != [references[j] for j in order]:
                break
        else:
            timing[str(n)] = round(median(durations),2)
            if median(durations) < n*median(serial):
                verified.add(n)
    return verified,timing


def _probe_reid(infer):
    """Check model shape and accelerator operation without any camera input."""
    import numpy as np
    sample = np.zeros((1,256,128,3), np.uint8)
    sample[0,:,:,0] = np.arange(256, dtype=np.uint8)[:,None]
    sample[0,:,:,1] = np.arange(128, dtype=np.uint8)[None,:]
    started = time.monotonic()
    output, = infer(sample).values()
    if _descriptor(output) is None:
        raise ValueError('Invalid OSNet descriptor')
    return round((time.monotonic()-started)*1000, 2)


def _torso_center(box, people):
    """One clipped detection and one independently detected skeleton only."""
    if len(people) != 1:
        return None
    left, top, right, bottom, _ = box
    a, b, c, d, score, joints = people[0]
    common = max(0, min(right,c)-max(left,a))*max(0, min(bottom,d)-max(top,b))
    union = (right-left)*(bottom-top) + (c-a)*(d-b) - common
    if not (score >= .6 and common >= .5*union and len(joints) == 17):
        return None

    centers = []
    # COCO left/right hips, then shoulders. Never guess the other side from
    # a lone limb or use a keypoint in the letterbox or outside the crop.
    for start in (11, 5):
        pair = joints[start:start+2]
        if not all(left < x < right and top < y < bottom and .65 <= conf <= 1
                   for x, y, conf in pair):
            continue
        (x,y,_), (u,v,_) = pair
        if abs(y-v) > .20*(bottom-top) or abs(x-u) < .05*(right-left):
            continue
        centers.append((x+u)/2)
    if not centers or max(centers)-min(centers) > .20*(right-left):
        return None
    return round(sum(centers)/len(centers),4)


class _TorsoProbe:
    """Use spare detector time for a same-exposure pose check, never a queue."""
    def __init__(self, infer, decode):
        self.infer, self.decode = infer, decode
        self.next_at = 0.

    def read(self, started, boxes, descriptors, batch, w, h, left, top):
        if len(boxes) != 1 or len(descriptors) != 1 or not descriptors[0]:
            return None
        x0,y0,x1,y1,score = boxes[0]
        if score < .60 or min(x0,y0,1-x1,1-y1) > .02 or y1-y0 < .22:
            return None
        now = time.monotonic()
        # Reserve half the inference deadline for this optional pass. The
        # original box and ReID have already been made available to _serve.
        if now < self.next_at or now-started >= INFERENCE_WAIT/2:
            return None
        try:
            people = self.decode(self.infer(batch),w,h,left,top,threshold=.45)
            center = _torso_center(boxes[0],people)
        except Exception as error:
            # A failed optional model must not restart detection or clear ReID.
            self.next_at = time.monotonic()+5
            print('Follow pose unavailable:', type(error).__name__, file=sys.stderr, flush=True)
            return None
        finished = time.monotonic()
        if finished-started >= INFERENCE_WAIT:
            self.next_at = finished+1.
            return None
        if center is None or finished-started > 1/30:
            self.next_at = finished+.10
        return center


@contextmanager
def detector(*, check_reid=False):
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

        localize = torso = None
        detect_boxes = network(MODEL)
        if POSE_MODEL.is_file():
            try:
                from pose_decoder import pose_people
                localize = network(POSE_MODEL)
                torso = _TorsoProbe(localize, pose_people)
            except Exception as error:
                print('Pose unavailable:',type(error).__name__,file=sys.stderr,flush=True)
        reidentify = None
        if REID_MODEL.is_file() or check_reid:
            try:
                appearance = network(REID_MODEL)
                latency = _probe_reid(appearance)
                appearance.verified_batches = set()
                try:
                    sizes, times = _verify_batches(appearance)
                    appearance.verified_batches = sizes
                    print(f'OSNet batch verification: {sorted(sizes)}, median ms {times}',
                          file=sys.stderr, flush=True)
                except Exception as exc:
                    print('OSNet using single crops:',type(exc).__name__,file=sys.stderr,flush=True)
                    # Confirm that the serial path is still operational.
                    _probe_reid(appearance)
                reidentify = appearance
                print(f'OSNet ready: {REID_DIM} features, probe {latency} ms', file=sys.stderr, flush=True)
            except Exception as error:
                if check_reid:
                    raise
                print('OSNet unavailable:', type(error).__name__, file=sys.stderr, flush=True)
        batch = np.empty((1, SIZE, SIZE, 3), np.uint8)
        def detect(jpeg, partial=None, bearing_only=False, with_reid=False):
            started = time.monotonic()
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
                legs = [None] * len(boxes)
                # Completed detections are useful even when the optional
                # pose network misses its deadline. No fabricated joints.
                rectangles = boxes + [{'poseMs':stamp, 'legs':legs}]
                if bearing_only and with_reid and reidentify is not None:
                    meta = rectangles[-1]
                    if partial is not None:
                        partial.extend(boxes + [dict(meta, reid=[None] * len(boxes))])
                    descriptors = _appearance(rgb, boxes, reidentify, meta, partial)
                    result = dict(meta, reid=descriptors)
                    if torso is not None:
                        center = torso.read(started,boxes,descriptors,batch,w,h,left,top)
                        if center is not None:
                            result['torsoX'] = center
                    return boxes + [result]
                if bearing_only or localize is None:
                    return rectangles
                if partial is not None:
                    partial.extend(rectangles)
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


def _infer(completed, detect, *args):
    # A late Future may live until the next request. Keep its result empty
    # so a delayed crop cannot leave a descriptor there between sessions.
    completed.append(detect(*args))


FRAME_TIMEOUT = .085
INFERENCE_WAIT = .068
WORKER_TIMEOUT = .8
MAX_FRAME_AGE_MS = 220
# A tagged worker echoes the generation, source frame and unique request number.
# The latter distinguishes unstamped images and separate requests for one image.
_TAG = struct.Struct('!QQQ')
_MEASURE = struct.Struct('!IB')  # inference wait in microseconds, outcome flags
_PARTIAL, _BUSY, _PROGRESS = 1, 2, 4


def _serve(link, stream, detect, *, tagged=False):
    # Return partial boxes from this frame while optional native work completes.
    # Only the worker uses the accelerator, and no work ever queues behind it.
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = None
        link.sendall(b'T' if tagged else b'R')
        while True:
            header = stream.read(4)
            if not header:
                break
            length, = struct.unpack('!I', header)
            bearing_only = bool(length & BEARING_ONLY)
            with_reid = bool(length & WITH_REID)
            length &= ~(BEARING_ONLY | WITH_REID)
            if not 0 < length <= 1_000_000:
                break
            tag = stream.read(_TAG.size) if tagged else b''
            if tagged and len(tag) != _TAG.size:
                break
            jpeg = stream.read(length)
            if len(jpeg) != length:
                break
            rows = None
            flags = _BUSY
            started = time.monotonic_ns()
            if pending is None or pending.done():
                flags = 0
                if pending is not None:
                    pending.result()  # propagate any delayed native failure
                    flags |= _PROGRESS  # prior frame finished, its result stays discarded
                partial, completed = [], []
                if bearing_only and with_reid:
                    pending = pool.submit(_infer, completed, detect, jpeg, partial, True, True)
                elif bearing_only:
                    pending = pool.submit(_infer, completed, detect, jpeg, partial, True)
                else:
                    pending = pool.submit(_infer, completed, detect, jpeg, partial)
                try:
                    pending.result(timeout=INFERENCE_WAIT)
                    rows = completed[0]
                    pending = None
                    flags |= _PROGRESS
                except FutureTimeout:
                    rows = partial.copy() or None
                    if rows is not None:
                        flags |= _PARTIAL
            wait_us = (time.monotonic_ns()-started)//1000
            timing = _MEASURE.pack(wait_us, flags) if tagged else b''
            result = json.dumps(rows, separators=(',', ':'), allow_nan=False).encode()
            link.sendall(struct.pack('!H', len(result)) + tag + timing + result)
            # Don't retain the last frame or its descriptors when Follow ends.
            del rows, result, jpeg
            partial = completed = None


def _run(link):
    with link, link.makefile('rb') as stream, detector() as detect:
        _serve(link, stream, detect, tagged=True)


@dataclass
class _Frame:
    jpeg: bytes
    key: tuple
    bearing_only: bool
    private: bool
    queued: float
    done: threading.Event = field(default_factory=threading.Event)
    answer: bytes = b'null'
    reason: str = 'busy'
    vectors: tuple = ()
    torso_x: float = None

    def current(self):
        stamp = self.key[1]
        return (time.monotonic() - self.queued < FRAME_TIMEOUT and
                (stamp is None or 0 <= time.time()*1000 - stamp < MAX_FRAME_AGE_MS))


class People:
    """One detector socket owner. Callers can expire without abandoning a reply."""
    def __init__(self):
        self.lock = threading.Lock()
        self.io = ThreadPoolExecutor(max_workers=1, thread_name_prefix='detector-io')
        self.active = self.latest = None
        self.closed = False
        self.process = self.link = None
        self.generation = self.sequence = 0
        self.tagged = False
        self.retry_at = 0
        self.results = {}
        self.reason = 'idle'
        self.null_since = None
        self.failures = 0
        self.stage = 'idle'
        self.stats = {}
        self.log_at = time.monotonic()+30

    def _open(self):
        self.link, peer = socket.socketpair()
        with peer:
            self.process = subprocess.Popen(
                [sys.executable, '-B', str(Path(__file__).resolve()), str(peer.fileno())],
                pass_fds=(peer.fileno(),), stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
        self.generation += 1
        self.ready = False
        self.started = time.monotonic()

    def _close(self):
        if self.link:
            with suppress(OSError):
                self.link.close()
            self.link = None
        if self.process:
            if self.process.poll() is None:
                with suppress(ProcessLookupError):
                    self.process.terminate()
            try:
                self.process.wait(.15)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    self.process.kill()
                try:
                    self.process.wait(.15)
                except subprocess.TimeoutExpired:
                    # A stuck driver must not block shutdown or spawn a second
                    # accelerator owner. Recheck this child before reopening.
                    return
            self.process = None

    def close(self):
        with self.lock:
            self.closed = True
            self.results.clear()
            if self.latest:
                self.latest.done.set()
                self.latest = None
        self.io.shutdown(wait=True)
        self._close()

    def _read(self, n, deadline):
        chunks = bytearray()
        while len(chunks) < n:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError('Detector reply stalled')
            self.link.settimeout(left)
            part = self.link.recv(n - len(chunks))
            if not part:
                raise ConnectionError('Detector exited')
            chunks.extend(part)
        return bytes(chunks)

    def _count(self, metric):
        self.stats[metric] = self.stats.get(metric,0)+1

    def _peak(self, metric, seconds):
        self.stats[metric] = max(self.stats.get(metric,0),round(seconds*1000,2))

    def _exchange(self, frame):
        self.stage = 'startup'
        if self.process is not None and self.link is None:
            if self.process.poll() is None:
                frame.reason = 'restarting'
                return
            self.process = None
        if self.process is None:
            self._open()
        if not self.ready:
            if not select.select([self.link], [], [], 0)[0]:
                if time.monotonic() - self.started > 6:
                    raise TimeoutError('Detector startup timed out')
                frame.reason = 'warming up'
                return
            hello = self._read(1, time.monotonic()+WORKER_TIMEOUT)
            if hello not in (b'R',b'T'):
                raise ConnectionError('Detector failed to start')
            self.tagged = hello == b'T'
            self.ready = True
        if not frame.current():
            frame.reason = 'stale image'
            return
        self.sequence += 1
        tag = _TAG.pack(self.generation,frame.key[0] or 0,self.sequence) if self.tagged else b''
        length = len(frame.jpeg) | (BEARING_ONLY if frame.bearing_only else 0) | (WITH_REID if frame.private else 0)
        self.stage = 'send'
        start = time.monotonic()
        self._peak('queueMaxMs', start-frame.queued)
        deadline = start+WORKER_TIMEOUT
        self.link.settimeout(WORKER_TIMEOUT)
        self.link.sendall(struct.pack('!I', length) + tag + frame.jpeg)
        sent = time.monotonic()
        self._peak('sendMaxMs', sent-start)
        self.stage = 'header'
        # A single header read also covers the identity and worker timings.
        header = self._read(2+(_TAG.size+_MEASURE.size if self.tagged else 0), deadline)
        size, = struct.unpack_from('!H',header)
        if not 2 <= size <= 6000:
            raise ValueError('Invalid detection size')
        flags = 0
        if self.tagged:
            self.stage = 'frame tag'
            if header[2:2+_TAG.size] != tag:
                raise ValueError('Wrong detector reply')
            wait_us,flags = _MEASURE.unpack_from(header,2+_TAG.size)
            self._peak('inferenceWaitMaxMs',wait_us/1e6)
            if flags & _PARTIAL:
                self._count('partial')
            if flags & _BUSY:
                self._count('workerBusy')
        self.stage = 'body'
        result = self._read(size, deadline)
        now = time.monotonic()
        self._peak('receiveMaxMs', now-sent)
        self._count('replies')
        # The reader always consumes the complete reply, including after the
        # caller left. An expired image may prove progress, never identity.
        if flags & _PROGRESS or result != b'null':
            self.null_since = None
            self.failures = 0
        if result == b'null':
            frame.reason = 'inference delayed'
            if self.null_since is None:
                self.null_since = now
            elif now-self.null_since > WORKER_TIMEOUT:
                self.stage = 'inference'
                raise TimeoutError('No completed inference')
            return
        if not frame.current():
            frame.reason = 'inference delayed'
            self._count('lateReplies')
            return
        self.stage = 'decode'
        rows = json.loads(result)
        if not isinstance(rows,list) or not rows or not isinstance(rows[-1],dict):
            raise ValueError('Invalid detection payload')
        reid = rows[-1].pop('reid', None)
        center = rows[-1].pop('torsoX', None)
        if frame.private and isinstance(reid,list) and len(reid)==len(rows)-1:
            frame.vectors = tuple(_valid_descriptor(v) for v in reid)
            if len(reid)==1 and frame.vectors[0] and type(center) in (int,float) and 0 < center < 1:
                frame.torso_x = center
                self._count('torsoHints')
        if None not in frame.key:
            rows[-1]['poseMs'] = frame.key[1]
        frame.answer = json.dumps(rows, separators=(',',':'), allow_nan=False).encode()
        frame.reason = 'ready'

    def _process(self):
        while True:
            with self.lock:
                frame = self.active
            try:
                if time.monotonic() < self.retry_at:
                    frame.reason = 'restarting'
                elif not self.closed:
                    self._exchange(frame)
            except Exception as error:
                # This is the sole reader. A failure must release queued
                # callers, and logs must never include private response data.
                with suppress(OSError):
                    print('Person detection unavailable:',self.stage,type(error).__name__,file=sys.stderr,flush=True)
                self.null_since = None
                frame.reason = 'detector restarted'
                self.failures = min(5,self.failures+1)
                self.retry_at = time.monotonic() + min(10,.5*2**(self.failures-1))
                self._count('restarts')
                with self.lock:
                    self.results.clear()
                self._close()
            with self.lock:
                if frame.current() and not self.closed and frame.answer != b'null' and None not in frame.key:
                    self.results[frame.key] = frame.answer
                    if len(self.results)>3:
                        del self.results[next(iter(self.results))]
                frame.done.set()
                self.active,self.latest = self.latest,None
                more = self.active is not None
                now = time.monotonic()
                report = None
                if now >= self.log_at:
                    report,self.stats = self.stats,{}
                    self.log_at = now+30
            if report:
                with suppress(OSError):
                    print('Detector timing',json.dumps(report),file=sys.stderr,flush=True)
            if not more:
                return

    def boxes(self, jpeg, *, frame_id=None, captured_ms=None, bearing_only=False, descriptors=None, torso=None):
        key = (frame_id,captured_ms)
        private = bearing_only and descriptors is not None
        frame = _Frame(jpeg,key,bearing_only,private,time.monotonic())
        with self.lock:
            if self.closed or time.monotonic() < self.retry_at:
                self.reason = 'restarting'
                return b'null'
            if not frame.current():
                self.reason = 'stale image'
                return b'null'
            if not private and frame_id is not None and key in self.results:
                return self.results[key]
            # Share only public, stamped requests. Private results belong to
            # one Follow caller, including across rapid session changes.
            match = next((q for q in (self.active,self.latest) if q and not q.private
                          and not private and None not in key and key==q.key),None)
            if match:
                frame = match
            elif self.active is None:
                self.active = frame
                self.io.submit(self._process)
            else:
                if self.latest:
                    old = self.latest
                    if ((old.private and not private) or
                            (captured_ms is not None and old.key[1] is not None and captured_ms < old.key[1])):
                        self.reason = 'busy'
                        return b'null'
                    self._count('replaced')
                    old.done.set()
                self.latest = frame
        left = max(0.,frame.queued+FRAME_TIMEOUT-time.monotonic())
        if not frame.done.wait(left) or not frame.current():
            with self.lock:
                self._count('frameTimeouts')
                if self.latest is frame:
                    self.latest = None
            self.reason = 'inference delayed'
            return b'null'
        if self.closed:
            return b'null'
        self.reason = frame.reason
        if private and frame.answer != b'null':
            descriptors.extend(frame.vectors)
            if torso is not None and frame.torso_x is not None:
                torso.append(frame.torso_x)
        return frame.answer


if __name__ == '__main__':
    if sys.argv[1:] == ['--check-reid']:
        with detector(check_reid=True):
            pass
    else:
        _run(socket.socket(fileno=int(sys.argv[1])))
