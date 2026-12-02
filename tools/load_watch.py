#!/usr/bin/env python3
"""
Watch the computer while a rung runs: is it still quiet enough to judge the car.

The start check (tools/quiet_machine.py) looks once, before a rung. Ben's run of 29 Nov
started quiet; then another job pushed the load to 25 and rungs 2 and 7 failed on their
timing, not on the car. So while a rung runs, `Watch` looks again every EVERY seconds:

| Seen | Kept |
|---|---|
| the 1-minute load | now, and the peak |
| another simulator | one on another ROS domain that this run did not start itself |

Busy at any point: the peak over the cores (the start check's limit), or another
simulator. The pass marks never change. What changes is the words beside the result:

| Result | Busy during it | Recorded |
|---|---|---|
| fail | yes | `fail`, `under_load: true`, and a note: "FAIL (under load: peak 25.0): |
|  |  | the computer was busy: run it again on a quiet computer" |
| pass | yes | `pass`, `under_load: true`, the peak noted |
| either | no | the peak only |

The rules are functions with no ROS (`Seen`, `record_fields`, `shown`, `descendants`),
tested in tools/tests/test_load_watch.py; `Watch` runs them on a thread.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import os
import subprocess
import threading
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple

import quiet_machine

EVERY = 5.0          # s between two looks
MOST_OTHERS = 5      # lines kept about other simulators
AGAIN = 'the computer was busy: run it again on a quiet computer'


@dataclass
class Seen:
    """What the watch saw during one run: the load's peak, and other simulators."""

    cores: int
    now: float = 0.0
    peak: float = 0.0
    samples: int = 0
    others: List[str] = field(default_factory=list)

    @property
    def limit(self) -> float:
        """Return the load over which this computer is busy (the start check's)."""
        return quiet_machine.limit(self.cores)

    @property
    def busy(self) -> bool:
        """Return whether the computer was too busy at any point to judge the car."""
        return self.peak > self.limit or bool(self.others)

    def add(self, load: float, others: Iterable[str] = ()) -> None:
        """Take one look: the load now, and any other simulator's line."""
        self.now = load
        self.peak = max(self.peak, load)
        self.samples += 1
        for line in others:
            if line not in self.others and len(self.others) < MOST_OTHERS:
                self.others.append(line)

    def why(self) -> str:
        """Return why the computer was busy, in words ('' when it was quiet)."""
        parts = []
        if self.peak > self.limit:
            parts.append(f'the load peaked at {self.peak:.1f}, over {self.limit:.0f} '
                         f'({self.cores} cores)')
        parts.extend(self.others)
        return '; '.join(parts)

    def as_dict(self) -> Dict[str, object]:
        """Return it for status.yaml and the tests window."""
        return {'now': round(self.now, 1), 'peak': round(self.peak, 1),
                'limit': round(self.limit, 1), 'cores': self.cores,
                'others': list(self.others), 'busy': self.busy}


def record_fields(result: str, seen: Optional[Seen]) -> Dict[str, object]:
    """
    Return the fields a run's record gets from the watch: its peak, and if it was busy, why.

    The result itself is never changed: a fail stays a fail, a pass a pass.
    """
    if seen is None or not seen.samples:
        return {}
    fields: Dict[str, object] = {'load_peak': round(seen.peak, 1),
                                 'load_limit': round(seen.limit, 1)}
    if seen.busy:
        fields['under_load'] = True
        word = 'FAIL' if result == 'fail' else 'PASS'
        fields['load_note'] = (f'{word} (under load: peak {seen.peak:.1f}): '
                               + (AGAIN if result == 'fail'
                                  else 'it passed all the same') + f' ({seen.why()})')
    return fields


def shown(result: str, under_load: bool = False, peak: Optional[float] = None) -> str:
    """Return a result in words: `FAIL (under load: peak 25.0)` when the computer was busy."""
    word = result.upper()
    if under_load and result in ('pass', 'fail'):
        return f'{word} (under load: peak {peak:.1f})' if peak is not None else \
            f'{word} (under load)'
    return word


def descendants(pairs: Iterable[Tuple[int, int]], root: int) -> Set[int]:
    """Return every process under root, from (pid, parent) pairs: the run's own programs."""
    children: Dict[int, List[int]] = {}
    for pid, parent in pairs:
        children.setdefault(parent, []).append(pid)
    found: Set[int] = set()
    todo = [root]
    while todo:
        for child in children.get(todo.pop(), []):
            if child not in found:
                found.add(child)
                todo.append(child)
    return found


def parents(ps_text: str) -> List[Tuple[int, int]]:
    """Read `ps -A -o pid=,ppid=` into (pid, parent) pairs."""
    pairs = []
    for line in ps_text.splitlines():
        words = line.split()
        if len(words) == 2 and words[0].isdigit() and words[1].isdigit():
            pairs.append((int(words[0]), int(words[1])))
    return pairs


def _ps(*args: str) -> str:
    try:
        return subprocess.run(['ps', *args], capture_output=True, text=True,
                              timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def look_now(domain: str, me: Sequence[int]) -> Tuple[float, List[str]]:
    """Return the 1-minute load and the other simulators' lines, as now."""
    mine = set(me) | descendants(parents(_ps('-A', '-o', 'pid=,ppid=')), os.getpid())
    others = quiet_machine.other_simulators(
        quiet_machine.processes(quiet_machine.ps_text()), domain, sorted(mine))
    return os.getloadavg()[0], others


class Watch:
    """
    Look at the computer every `every` seconds on a thread, from start() to stop().

    sample(): (load, other simulators' lines); the default reads the load and ps.
    on_sample(seen): told after each look (the session's status.yaml).

        with Watch() as watch:
            run the rung
        watch.seen.busy
    """

    def __init__(self, every: float = EVERY,
                 sample: Optional[Callable[[], Tuple[float, List[str]]]] = None,
                 on_sample: Optional[Callable[[Seen], None]] = None,
                 cores: Optional[int] = None):
        self.every = every
        self.on_sample = on_sample
        self.seen = Seen(cores or os.cpu_count() or 1)
        if sample is None:
            domain, me = quiet_machine.this_domain(), quiet_machine.me_and_parents()

            def sample():
                return look_now(domain, me)
        self.sample = sample
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def look(self) -> None:
        """Take one look now."""
        try:
            load, others = self.sample()
        except OSError:
            return
        self.seen.add(load, others)
        if self.on_sample is not None:
            self.on_sample(self.seen)

    def _loop(self) -> None:
        while True:
            self.look()
            if self._stop.wait(self.every):
                return

    def start(self) -> 'Watch':
        self._thread = threading.Thread(target=self._loop, name='load-watch', daemon=True)
        self._thread.start()
        return self

    def stop(self) -> Seen:
        """Stop looking (one last look first) and return what was seen."""
        if self._thread is not None:
            self._stop.set()
            self._thread.join()
            self._thread = None
            self.look()
        return self.seen

    def __enter__(self) -> 'Watch':
        return self.start()

    def __exit__(self, *_) -> None:
        self.stop()
