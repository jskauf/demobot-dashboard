"""Give control and sensor I/O room to run on a multicore Linux host."""
import os
import sys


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


if __name__ == '__main__':
    limit_background()
    os.execvp(sys.argv[1], sys.argv[1:])


def prefer_control_core():
    """Apply to the dedicated route socket reader only, until the thread exits."""
    try:
        cpus = set(os.sched_getaffinity(0))
        if len(cpus) >= 4:
            os.sched_setaffinity(0, {max(cpus)})
            return True
    except (AttributeError, OSError):
        pass
    return False
