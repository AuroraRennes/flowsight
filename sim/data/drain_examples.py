"""Writes the drain testbench's small cases, with InSight's drain model giving the expected walk.

Run from InSight's environment: uv run --project <insight> python sim/data/drain_examples.py sim/data
"""

import sys
from dataclasses import replace
from pathlib import Path

from insight.annotations.framing import Entry
from insight.drain.events import OUTSIDE, Event, Kind
from insight.drain.table import Table
from insight.drain.testbench import write


def table(entries, skips):
    # Each entry a different nonzero annotation address, so that a misread entry layout shows in the walk
    entries = [replace(entry, annotation=0x5A00 + k) for k, entry in enumerate(entries)]
    return Table(entries, [(entry.address, k) for k, entry in enumerate(entries)], list(skips))


def branch(atoms, target):
    return Event.atoms(list(atoms), target)


def at(address):
    return Event(Kind.BRANCH, 0, 0, address)


def exception(address):
    return Event(Kind.EXCEPTION, 2, 0, address)


# A small program: _start (untracked) branches to f, two instructions running into loop (3
# instructions ending in b.lt, run 10 times), then call (bl g, one send), g (ret), noreturn
# (bl stop) and stop (b stop).
F, LOOP, CALL, NORETURN, G, STOP = 0x1000C, 0x1001C, 0x10028, 0x1002C, 0x10034, 0x10038
PROGRAM = [
    Entry(F, 0, 2, ()),
    Entry(LOOP, 0, 3, (), waypoint=True),
    Entry(CALL, 0, 1, (0,), waypoint=True),
    Entry(NORETURN, 0, 1, (), waypoint=True),
    Entry(G, 0, 1, (), waypoint=True),
    Entry(STOP, 0, 1, (), waypoint=True),
]

# A block of 4 instructions with sends at 0 and 2 and an svc at 1, a block ending in a branch, its
# target, and a signal handler of 2 instructions with a send at 1 returning to an untracked
# restorer.
SYSCALL = [
    Entry(0x1000, 0, 4, (0, 2)),
    Entry(0x1010, 0, 1, (), waypoint=True),
    Entry(0x2000, 0, 1, (), waypoint=True),
    Entry(0x3000, 0, 2, (1,), waypoint=True),
]

# Many sends per block, an stp's twice, and a block of more instructions than the cache spans
SENDS = [
    Entry(0x8000, 0, 7, (0, 0, 1, 3, 3, 4, 6)),
    Entry(0x801C, 0, 2, (1,), waypoint=True),
    Entry(0x8024, 0, 1, (0,), waypoint=True),
]

CASES = {
    "drain_program": (
        table(PROGRAM, [(0x10000, 0x10008)]),
        [
            at(0x10000),
            branch("E", F),
            *[branch("E", LOOP)] * 9,
            branch("NE", G),
            branch("E", NORETURN),
            branch("E", STOP),
            branch("E", STOP),
        ],
    ),
    "drain_exceptions": (
        table(SYSCALL, [(0x4000, 0x4008)]),
        [
            # an svc in the middle of a block, the rest of its sends after the return
            at(0x1000),
            exception(0x1008),
            at(0x1008),
            branch("E", 0x2000),
            # an exception at the end of a block does not enter the next
            at(0x1000),
            exception(0x1010),
            at(0x1010),
            branch("E", 0x2000),
            # a signal: the handler, its ret to the untracked restorer, rt_sigreturn, then back
            at(0x1000),
            exception(0x1008),
            at(0x3000),
            branch("E", 0x4000),
            exception(0x4008),
            at(0x1008),
            branch("E", 0x2000),
        ],
    ),
    "drain_reports": (
        table(PROGRAM, [(0x10000, 0x10008)]),
        [
            at(F),
            branch("E", LOOP + 4),  # not the start of a block
            at(F),
            branch("E", OUTSIDE),  # leaves the traced range
            at(F),
            exception(CALL),  # past the loop's waypoint without its atom
            at(STOP),
            Event.atoms(["N"]),  # off the end of the table
            at(F),
            Event(Kind.OVERFLOW),
            branch("NNE", LOOP),  # untracked atoms until a target
            branch("E", G),
            at(F),
            branch("E", OUTSIDE),
            branch("E", F),  # started early at a target outside the traced range
        ],
    ),
    "drain_redo": (
        table(PROGRAM, [(0x10000, 0x10008)]),
        [
            # an E before the last atom has no target: the event after, started early at G, walks again
            at(F),
            branch("EE", G),
            branch("E", NORETURN),
            # off the end of the table before the last atom's E: the same
            at(STOP),
            branch("NE", F),
            branch("E", LOOP),
            # an untracked branch still ends at its target: the early start holds
            at(0x10000),
            branch("E", F),
            branch("E", LOOP),
            # an early start in an untracked range holds too
            at(F),
            branch("E", 0x10004),
            branch("E", F),
        ],
    ),
    "drain_sends": (
        table(SENDS, []),
        [at(0x8000), *[branch("NE", 0x8000)] * 3, exception(0x800C), at(0x800C), branch("NE", 0x8000)],
    ),
}


def main() -> None:
    out = Path(sys.argv[1])
    for name, (cases_table, events) in CASES.items():
        drain, _ = write(out / name, cases_table, events)
        print(f"{name}: {len(events)} events, {len(drain.visits)} visits, {len(drain.sends)} sends, "
              f"{len(drain.reports)} reports")
    (out / "drain_cases.txt").write_text("".join(f"{name}\n" for name in CASES))


if __name__ == "__main__":
    main()
