#!/usr/bin/env python3
"""
Is this computer quiet enough to judge the car? Asked before the ladder runs a rung.

    python3 tools/quiet_machine.py           what runs here, and the verdict (exit 1: busy)

Ben's dry run of 29 Nov failed partly because another league ran on the same Mac (the
load about 20): the simulator's sensors fell below their rates, and rung 1's preflight
failed on that, not on the car. So `ladder all --sim` and `ladder run <rung>` look first,
and refuse (unless --anyway) when:

| Seen | Busy when |
|---|---|
| another simulator | a Ravensim (`simulator`, `sim.launch.py`, `sim_cameras`) on another domain |
| the load | the 1-minute load average over LOAD_SHARE x this computer's cores |

A simulator on this command's own ROS domain is the one the rung will use: not busy.
Each busy thing is said, with its process number, its program and its ROS domain, so a
person can tell whose it is (never stopped from here: stop it by its own process group).

The rules are functions with no ROS (`processes`, `busy`), tested in
tools/tests/test_quiet_machine.py; `look()` reads `ps` and the load. The same rules
are watched while a rung runs, every few seconds: tools/load_watch.py.
"""
from __future__ import annotations

from dataclasses import dataclass
import os
import re
import subprocess
import sys
from typing import Iterable, List, Optional, Sequence

# The programs that make a Ravensim, as `ps` shows them (a path's end, or a word in it).
SIMULATOR_MARKS = ('/aav_simulator/simulator', 'sim.launch.py', '/sim_cameras ',
                   'aav_sim_cameras/Cargo.toml')
LOAD_SHARE = 1.0      # the load average over this many x the cores: busy
DOMAIN = re.compile(r'(?:^|\s)ROS_DOMAIN_ID=(\d+)(?:\s|$)')


@dataclass(frozen=True)
class Process:
    """One program running here: its number, its command line, its ROS domain if known."""

    pid: int
    command: str
    domain: Optional[str]

    @property
    def program(self) -> str:
        """Return the program in plain words: its file's name and its first arguments."""
        words = self.command.split()
        if not words:
            return ''
        if 'sim.launch.py' in words:
            return 'ros2 launch sim.launch.py'
        return os.path.basename(words[0])


def is_simulator(command: str) -> bool:
    """Return whether a command line is part of a Ravensim."""
    padded = command + ' '
    return any(mark in padded for mark in SIMULATOR_MARKS)


def processes(ps_text: str) -> List[Process]:
    """
    Read `ps -Aww -E -o pid=,command=`: each line a number, the command, its environment.

    macOS and Linux's ps add the environment after the command (-E, or `e`) only for
    this user's programs; the ROS domain is read from it (none set: 0), else unknown
    (None: someone else's program).
    """
    out = []
    for line in ps_text.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) != 2 or not parts[0].isdigit():
            continue
        text = parts[1]
        found = DOMAIN.search(text)
        # The environment starts at the first NAME=value after the command's own words.
        env = re.search(r'\s[A-Z_][A-Z0-9_]*=', text)
        command = text[:env.start()] if env else text
        # No ROS_DOMAIN_ID in a readable environment: ROS's own default, 0.
        domain = found.group(1) if found else ('0' if env else None)
        out.append(Process(int(parts[0]), command.strip(), domain))
    return out


def limit(cores: int) -> float:
    """Return the 1-minute load over which this computer is busy: LOAD_SHARE x its cores."""
    return LOAD_SHARE * max(1, cores)


def other_simulators(found: Iterable[Process], domain: str,
                     me: Sequence[int] = ()) -> List[str]:
    """
    Return a line for each other ROS domain a simulator runs on ([] when there is none).

    domain: this command's ROS_DOMAIN_ID ('0' when unset); me: process numbers to leave
    out (this command, its parents, and during a rung the programs it started itself).
    """
    why = []
    others = {}
    for p in found:
        if p.pid in me or not is_simulator(p.command):
            continue
        if p.domain == domain:
            continue        # the simulator this rung will use
        others.setdefault(p.domain, []).append(p)
    for theirs, ps in sorted(others.items(), key=lambda kv: kv[0] or ''):
        where = f'ROS domain {theirs}' if theirs is not None else 'a ROS domain not known'
        listed = ', '.join(f'{p.pid} {p.program}' for p in ps[:3])
        more = f' and {len(ps) - 3} more' if len(ps) > 3 else ''
        why.append(f'another simulator runs on this computer ({where}): {listed}{more}')
    return why


def busy(found: Iterable[Process], domain: str, load: float, cores: int,
         me: Sequence[int] = ()) -> List[str]:
    """
    Return why this computer is too busy to judge the car ([] when it is quiet).

    domain: this command's ROS_DOMAIN_ID ('0' when unset); me: process numbers to leave
    out (this command and its parents).
    """
    why = other_simulators(found, domain, me)
    most = limit(cores)
    if load > most:
        why.append(f'the load is {load:.1f}, over {most:.0f} ({cores} cores): the '
                   "simulator's sensors would fall below their rates")
    return why


def ps_text() -> str:
    try:
        return subprocess.run(['ps', '-Aww', '-E', '-o', 'pid=,command='],
                              capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return ''


def this_domain() -> str:
    """Return this command's ROS domain: ROS_DOMAIN_ID, or ROS's default, 0."""
    return os.environ.get('ROS_DOMAIN_ID') or '0'


def me_and_parents() -> List[int]:
    """Return this command's process number and those of the shells and pixi above it."""
    me, pid = [], os.getpid()
    for _ in range(6):        # this command and the shells and pixi above it
        me.append(pid)
        try:
            pid = int(subprocess.run(['ps', '-o', 'ppid=', '-p', str(pid)],
                                     capture_output=True, text=True).stdout.strip() or 0)
        except (OSError, ValueError):
            break
        if pid <= 1:
            break
    return me


def look(domain: Optional[str] = None) -> List[str]:
    """Return why this computer is busy now ([]: quiet), from ps and the load."""
    domain = domain if domain is not None else this_domain()
    return busy(processes(ps_text()), domain, os.getloadavg()[0], os.cpu_count() or 1,
                me_and_parents())


def main():
    why = look()
    if why:
        for line in why:
            print(f'BUSY: {line}')
        return 1
    print('Quiet: no other simulator here, and the load is normal.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
