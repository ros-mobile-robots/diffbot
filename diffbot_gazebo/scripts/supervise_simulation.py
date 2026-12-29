#!/usr/bin/env python3
"""Supervisor for the recorder's roslaunch and its nodes on Linux.

1. Become the parent of orphaned descendants, including nodes in separate sessions.
2. Run roslaunch until it exits or record_drive_video.sh requests shutdown with SIGTERM.
3. Give roslaunch time to stop its nodes on SIGINT, then reap any survivors.
"""
import argparse
import ctypes
import os
from pathlib import Path
import signal
import subprocess
from types import FrameType
from typing import List
from typing import Optional

# Linux prctl.h. Python 3.8 has no wrapper for prctl.
PR_SET_CHILD_SUBREAPER = 36
CHILDREN = Path(f'/proc/self/task/{os.getpid()}/children')
POLL_INTERVAL = 0.1  # s of wall time


def adopt_orphans() -> None:
    """Ask Linux to reparent this process's orphaned descendants here."""
    libc = ctypes.CDLL(None, use_errno=True)
    if libc.prctl(PR_SET_CHILD_SUBREAPER, 1, 0, 0, 0) != 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))
    # Fail before starting roslaunch if the kernel doesn't expose the child list.
    CHILDREN.read_text()


def reap_survivors() -> None:
    """Kill and reap direct children until no more descendants are adopted.

    Only this single-threaded supervisor reaps its children. Each PID stays reserved until
    waitpid, even if the child dies between reading the list and sending the signal.
    """
    while True:
        children = CHILDREN.read_text().split()
        if not children:
            return
        for child in children:
            pid = int(child)
            os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)


def stop_launch(launch: subprocess.Popen, timeout: float) -> None:
    """Ask roslaunch to stop its nodes, then enforce the wall time limit."""
    launch.send_signal(signal.SIGINT)
    try:
        launch.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        print(f'roslaunch did not stop in {timeout:g} s, killing it', flush=True)
        launch.kill()
        launch.wait()


def supervise(command: List[str], timeout: float) -> int:
    """Run the launcher and return its status if it exits before the shutdown request."""
    stopping = False

    def request_shutdown(signum: int, frame: Optional[FrameType]) -> None:
        """Leave shutdown to the main loop, even if the signal arrived during startup."""
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, request_shutdown)
    # Bash can start background commands with SIGINT ignored. Restore it for roslaunch.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    launch = subprocess.Popen(command)
    try:
        while not stopping:
            try:
                return launch.wait(timeout=POLL_INTERVAL)
            except subprocess.TimeoutExpired:
                continue
        stop_launch(launch, timeout)
        return 0
    finally:
        if launch.poll() is None:
            launch.kill()
            launch.wait()
        reap_survivors()


def main() -> None:
    """Set up descendant tracking before starting the launch command."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('timeout', type=float, help='seconds for roslaunch to stop')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    adopt_orphans()
    raise SystemExit(supervise(args.command, args.timeout))


if __name__ == '__main__':
    main()
