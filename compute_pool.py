"""Give control and sensor I/O room to run on a multicore Linux host."""
import os
import sys
from pathlib import Path


def isolate_route_helpers(pid):
    """Keep the runner's planner, trace and runtime helpers off the last CPU.

    Called after worker startup for our own live Node child. Change neither
    the main control thread nor any thread outside this process.
    """
    if sys.platform != 'linux' or type(pid) is not int or pid < 1:
        return 0
    changed = 0
    try:
        allowed = os.sched_getaffinity(pid)
        if len(allowed) < 4:
            return 0
        reserved = max(allowed)
        for task in (Path('/proc') / str(pid) / 'task').iterdir():
            tid = int(task.name)
            if tid == pid:
                continue
            try:
                cpus = os.sched_getaffinity(tid)
                if reserved in cpus and len(cpus) >= 4 and task.is_dir():
                    os.sched_setaffinity(tid, cpus - {reserved})
                    changed += 1
            except OSError:
                continue  # A short-lived worker may already have exited.
    except (AttributeError, OSError, ValueError):
        pass
    return changed


def limit_background():
    # Apply before the worker spawns threads. Never move or restrict an
    # existing control task and never expand a host's allowed CPU mask.
    try:
        cpus = set(os.sched_getaffinity(0))
        if len(cpus) >= 4:
            os.sched_setaffinity(0, cpus - {max(cpus)})
            return True
    except (AttributeError, OSError):
        pass
    return False


def presentation_thread():
    """Only for dedicated workers that never handle commands or safety checks."""
    if sys.platform != 'linux':
        return
    limit_background()
    try:
        # On Linux, zero selects the calling kernel thread. Preserve a lower
        # priority already imposed by the host.
        os.setpriority(os.PRIO_PROCESS, 0, max(4, os.getpriority(os.PRIO_PROCESS, 0)))
    except (OSError, AttributeError):
        pass


if __name__ == '__main__':
    limit_background()
    os.execvp(sys.argv[1], sys.argv[1:])


def prefer_control_core(tid=0):
    """Give both control endpoints the same pair of eligible CPUs on Linux.

    Keep the core excluded from bulk work, plus one alternative. A waking
    receiver can run while the sender is still returning from write(). Apply
    only to the specified thread and never expand a restricted host mask.
    """
    try:
        cpus = sorted(os.sched_getaffinity(tid))
        if len(cpus) >= 4:
            os.sched_setaffinity(tid, set(cpus[-2:]))
            return True
    except (AttributeError, OSError):
        pass
    return False


def shorten_control_slice(tid=0):
    """Request a shorter normal Linux scheduling slice for one control thread.

    The two endpoints alternate short bursts with blocking I/O. On kernels
    with custom fair-class slices this makes a woken endpoint eligible for
    an earlier virtual deadline. Never enter a real-time policy, change
    priority, change CPU masks or lengthen an existing shorter slice.
    """
    if sys.platform != 'linux' or type(tid) is not int or not 0 <= tid < 2**31:
        return False
    try:
        import ctypes
        import struct
        libc = ctypes.CDLL(None)
        # Linux sched_attr v1. Use the exported libc interface, no hard-coded
        # syscall numbers. Leave other versions and custom policies alone.
        layout = struct.Struct('=IIQiIQQQII')
        attrs = ctypes.create_string_buffer(layout.size)
        if libc.sched_getattr(tid, attrs, layout.size, 0):
            return False
        size, policy, flags, nice, priority, runtime, *rest = layout.unpack(attrs)
        target = 300_000  # ns, measured with two local handoffs per 25 ms cycle
        if (size != layout.size or policy != os.SCHED_OTHER or flags or priority
                or runtime <= target):
            return False
        layout.pack_into(attrs, 0, size, policy, flags, nice, priority, target, *rest)
        return libc.sched_setattr(tid, attrs, 0) == 0
    except (AttributeError, ImportError, OSError):
        return False
