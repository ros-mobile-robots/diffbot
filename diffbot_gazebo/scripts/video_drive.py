"""Simulation time and drive data shared by the recorder's driver and encoder."""
import json
import threading
import time
from typing import Any
from typing import Dict
from typing import NamedTuple
from typing import Optional
from typing import Tuple

# Wall seconds without forward progress, starting at the first advance of /clock.
STALL_TIMEOUT = 30.0


class ClockWatch:
    """The simulation clock's progress since the first stamp."""

    def __init__(self) -> None:
        """Start waiting for two distinct, increasing simulation times."""
        # The /clock callback writes the stamps. The main and watchdog threads read them.
        self._lock = threading.Lock()
        self._latest: Optional[float] = None
        self._last_advance: Optional[float] = None

    def record_stamp(self, stamp: float) -> None:
        """Reset the wall time deadline only when simulation time advances."""
        with self._lock:
            if self._latest is None:
                self._latest = stamp
            elif stamp > self._latest:
                self._latest = stamp
                self._last_advance = time.monotonic()

    def advances(self) -> bool:
        """Return whether the clock has advanced at least once."""
        with self._lock:
            return self._last_advance is not None

    def stalled(self) -> bool:
        """Return whether the clock has reached the deadline after its last advance."""
        with self._lock:
            return (self._last_advance is not None
                    and time.monotonic() - self._last_advance >= STALL_TIMEOUT)


class Motion(NamedTuple):
    """A velocity command, sent for duration seconds of simulation time and then stopped."""

    linear_velocity: float  # m/s
    angular_velocity: float  # rad/s
    duration: float  # s


class FrameMark(NamedTuple):
    """A moment of the recording: its simulation and wall time (s) and the frames saved so far."""

    sim_time: float
    wall_time: float
    frames: int


class Drive(NamedTuple):
    """The commands, frame counts and padding that describe one drive."""

    topic: str
    command_rate: int  # Hz
    motions: Tuple[Motion, ...]
    stop_time: float  # s
    pad: float  # s
    start: FrameMark
    end: FrameMark

    def build_commands(self) -> Dict[str, Any]:
        """Return the commands for the intermediate and downloadable JSON files."""
        return {
            'topic': self.topic,
            'command_rate': self.command_rate,
            'motions': [motion._asdict() for motion in self.motions],
            'stop_time': self.stop_time,
        }


def write_drive(path: str, drive: Drive) -> None:
    """Write the driver's measurements and commands for the encoder."""
    info = {
        **drive.build_commands(),
        'pad': drive.pad,
        'start': drive.start._asdict(),
        'end': drive.end._asdict(),
    }
    with open(path, 'w') as output:
        json.dump(info, output, indent=2)
        output.write('\n')


def read_drive(path: str) -> Drive:
    """Read the driver's measurements and commands once before cutting the video."""
    with open(path) as drive_file:
        data = json.load(drive_file)
    return Drive(topic=data['topic'], command_rate=data['command_rate'],
                 motions=tuple(Motion(**motion) for motion in data['motions']),
                 stop_time=data['stop_time'], pad=data['pad'],
                 start=FrameMark(**data['start']), end=FrameMark(**data['end']))
