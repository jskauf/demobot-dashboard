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


log = logging.getLogger(__name__)


class LivePosition:
    """context() -> (bridge instance, active floor id, reset ticket), else None.

    snapshot() returns dashboard.map_snapshot(). reference_loader(id) returns
    an immutable preview dict. report(key, decision) must be nonblocking and
    recheck the current context before acting on any proposal.
    """
    PERIOD = .20

    def __init__(self, context, snapshot, reference_loader, report):
        self.context = context
        self.snapshot = snapshot
        self.reference_loader = reference_loader
        self.report = report
        self.key = self.grid = None
        self.review = DriftReview()
        self.condition = threading.Condition()
        self.job = self.answer = None
        self.threads = ()
        self.retry_at = 0.

    def start(self, stop_event):
        if self.threads:
            raise RuntimeError('Live position monitor already started')
        self.stop = stop_event
        self.threads = tuple(threading.Thread(target=target, name=name, daemon=True)
                             for target, name in [(self._watch, 'wall-check'),
                                                  (self._solve, 'wall-search')])
        for thread in self.threads:
            thread.start()

    def _reset(self, key):
        self.key = key
        self.grid = None
        self.review = DriftReview()
        with self.condition:
            self.job = self.answer = None
        self.retry_at = 0.

    def _watch(self):
        while not self.stop.is_set():
            start = time.monotonic()
            try:
                self._sample()
            except Exception:
                # A bad sensor packet or disk error must not kill monitoring.
                self.review.interrupt()
                log.exception('Position sample unavailable')
                self.stop.wait(1.)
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

        tile, packet, scan, geometry = self.snapshot()
        frame = fresh_frame(packet, scan, geometry, time.time()) if tile else None
        with self.condition:
            answer, self.answer = self.answer, None
        if answer and answer[0] is self.review.epoch:
            self.review.candidate = answer[1]
        decision = self.review.observe(self.grid, frame)
        if decision is None or self.stop.is_set() or key != self.context():
            return
        # Discard a check that aged out while computing or being scheduled.
        if frame and not -.02 <= time.time() - frame.stamp <= .35:
            decision = self.review.interrupt()
        with self.condition:
            if self.review.searching() and not decision['confirmed'] and self.answer is None:
                self.job = (self.review.epoch, self.grid, frame)
                self.condition.notify()
            else:
                self.job = None
        self.report(key, decision)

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
