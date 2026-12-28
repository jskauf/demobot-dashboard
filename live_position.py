"""Background observation of BotBox alignment against an immutable floor.

The sampler owns all state changes and report calls. The search thread gets
only the newest frame and cannot publish a pose or request any robot action.
"""
import logging
import os
import sys
import threading
import time

from drift_review import DriftReview, GlobalVotes, fresh_frame
from map_matching import prepare_map
from adaptive_floor import FloorExtension
from scan_alignment import Alignment


log = logging.getLogger(__name__)


class LivePosition:
    """context() -> (bridge instance, active floor id, reset ticket), else None.

    snapshot() returns dashboard.map_snapshot(). reference_loader(id) returns
    an immutable preview dict. report(key, decision) must be nonblocking and
    recheck the current context before acting on any proposal.
    """
    PERIOD = .10

    def __init__(self, context, snapshot, reference_loader, report, *, scan_event=None, extension_loader=None):
        self.scan_event = scan_event
        self.extension_loader = extension_loader
        self.extension = None
        self.context = context
        self.snapshot = snapshot
        self.reference_loader = reference_loader
        self.report = report
        self.key = self.grid = None
        self.review = DriftReview()
        self.condition = threading.Condition()
        self.job = self.answer = None
        self.align_job = self.alignment = None
        self.session = object()
        self.threads = ()
        self.retry_at = 0.

    def start(self, stop_event, *, external_sampler=False):
        if self.threads:
            raise RuntimeError('Live position monitor already started')
        self.stop = stop_event
        jobs = [(self._align, 'travel-check'), (self._solve, 'wall-search')]
        if not external_sampler:
            jobs.insert(0, (self._watch, 'wall-check'))
        self.threads = tuple(threading.Thread(target=target, name=name, daemon=True)
                             for target, name in jobs)
        for thread in self.threads:
            thread.start()

    def freeze_extension(self, identity, instance):
        # A save snapshots the immutable prior raster and a copy of the
        # independently witnessed cells before the context switches.
        with self.condition:
            if (self.key and self.key[:2] == (instance,identity) and self.extension
                    and not self.review.drift):
                return self.extension.saved, frozenset(self.extension.confirmed)
        return None

    def _reset(self, key):
        self.extension = None
        self.key = key
        self.grid = None
        self.review = DriftReview()
        with self.condition:
            self.job = self.answer = None
            self.align_job = self.alignment = None
            self.session = object()
        self.retry_at = 0.

    def _watch(self):
        while not self.stop.is_set():
            if self.scan_event is not None:
                self.scan_event.wait(.20)
                self.scan_event.clear()
                if self.stop.is_set():
                    return
            start = time.monotonic()
            try:
                self._sample()
            except Exception:
                # A bad sensor packet or disk error must not kill monitoring.
                self.review.interrupt()
                log.exception('Position sample unavailable')
                self.stop.wait(1.)
            if self.scan_event is None:
                self.stop.wait(max(0., start + self.PERIOD - time.monotonic()))

    def _sample(self):
        key = self.context()
        if key != self.key:
            self._reset(key)
        if key is None:
            return
        if self.grid is None:
            if time.monotonic() < self.retry_at:
                return
            self.retry_at = time.monotonic() + 5.
            try:
                grid = prepare_map(self.reference_loader(key[1]))
            except Exception:
                if not self.stop.is_set() and key == self.context():
                    self.report(key, self.review.interrupt())
                raise
            if self.stop.is_set() or key != self.context():
                return
            for name in ('free', 'distance'):
                grid[name].setflags(write=False)
            self.grid = grid
            if self.extension_loader is not None:
                try:
                    preview = self.extension_loader(key[1])
                    if preview is not None:
                        saved = prepare_map(preview)
                        for name in ('free','distance'):
                            saved[name].setflags(write=False)
                        if self.stop.is_set() or key != self.context():
                            return
                        self.extension = FloorExtension(saved)
                except Exception:
                    log.exception('Extension unavailable, using base reference')

        tile, packet, scan, geometry = self.snapshot()
        frame = fresh_frame(packet, scan, geometry, time.time()) if tile else None
        with self.condition:
            answer, self.answer = self.answer, None
        if answer and answer[0] is self.review.epoch:
            self.review.candidate = answer[1]
        prior = self.review.last
        decision = self.review.observe(self.grid, frame)
        if decision is None or self.stop.is_set() or key != self.context():
            return
        if self.extension is not None:
            try:
                with self.condition:
                    if prior and frame and len(self.review.recent)==1:
                        self.extension.interrupt()
                    self.extension.observe(self.grid,frame,decision)
            except Exception:
                self.extension = None
                log.exception('Discarding extension evidence')
                decision = self.review.interrupt()
        # Discard a check that aged out while computing or being scheduled.
        if frame and not -.02 <= time.time() - frame.stamp <= .35:
            decision = self.review.interrupt()
        with self.condition:
            if not frame or decision['drift'] or decision['state']=='unavailable':
                self.session = object()
                self.align_job = self.alignment = None
            else:
                if frame.raw_odom is not None:
                    # Coalesce work. The extension is a saved raster, never
                    # the live measurements currently being evaluated.
                    grid = self.extension.saved if self.extension is not None else self.grid
                    self.align_job = (self.session, grid, frame)
                    self.condition.notify_all()
                if self.alignment and 0 <= frame.stamp-self.alignment['stamp'] <= 1.25:
                    decision['alignment'] = self.alignment
            if self.review.searching() and not decision['confirmed'] and self.answer is None:
                self.job = (self.review.epoch, self.grid, frame)
                self.condition.notify_all()
            else:
                self.job = None
        self.report(key, decision)

    def _align(self):
        if sys.platform.startswith('linux'):
            try:
                os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 8)
            except OSError:
                pass
        session = None
        while not self.stop.is_set():
            with self.condition:
                if self.align_job is None:
                    self.condition.wait(.25)
                    continue
                token, grid, frame = self.align_job
                self.align_job = None
            if token is not session:
                session, tracker = token, Alignment()
            try:
                if not -.02 <= time.time()-frame.stamp <= .35:
                    continue
                result = tracker.observe(grid,frame)
            except Exception:
                log.exception('Discarding travel calibration')
                tracker = Alignment()
                with self.condition:
                    if self.session is token:
                        self.alignment = None
                continue
            finally:
                del grid
            if result and -.02 <= time.time()-result['stamp'] <= .45:
                with self.condition:
                    if self.session is not token or self.stop.is_set():
                        continue
                    old = self.alignment or {}
                    self.alignment = result
                if any(old.get(k)!=result[k] for k in ('growing','protectMap','updated','travelDeg')):
                    print('Travel alignment', result, flush=True)

    def _solve(self):
        # Linux sets niceness per thread. Leave the process and drive workers alone.
        if sys.platform.startswith('linux'):
            try:
                os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 8)
            except OSError:
                pass
        votes, epoch = GlobalVotes(), None
        while not self.stop.is_set():
            with self.condition:
                if self.job is None:
                    self.condition.wait(.25)
                    continue
                token, grid, frame = self.job
                self.job = None
            if token is not self.review.epoch or not -.02 <= time.time() - frame.stamp <= .35:
                del grid, frame
                continue
            if epoch is not token:
                epoch, votes = token, GlobalVotes()
            start = time.monotonic()
            try:
                result = votes.add(grid, frame)
            except Exception:
                log.exception('Position search unavailable')
                result, votes = None, GlobalVotes()
            finally:
                del grid, frame
            if result and not self.stop.is_set():
                with self.condition:
                    if self.review.epoch is token:
                        self.answer = (token, result)
                        self.job = None
            # At most two global searches per second and at most ~60% of
            # one core. Back off on ambiguous views. No queued scan backlog.
            elapsed = time.monotonic() - start
            interval = .5 if votes.votes else 1.25
            self.stop.wait(max(interval - elapsed, .67*elapsed))
