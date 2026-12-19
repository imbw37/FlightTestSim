#!/usr/bin/env python3
"""Checks the angle-of-attack column of saved results (ascent.csv with events.csv).

Usage: check_ascent_csv.py RESULT_FOLDER [RESULT_FOLDER ...]

The product gives the angle of attack while the flight computes the aerodynamic force, that
is up to the fairing separation, and leaves the cell empty after it (decision 0007, section
3.9). For each folder:
  - events.csv has exactly one fairing separation
  - every row of ascent.csv has as many cells as the header
  - every row before the event has a value in [0, 180] degrees
  - every row after the event has an empty cell
  - there are more than 1,000 rows on each side
Rows within 1 ms of the event are not judged: events.csv gives the time to 1 ms only.
Exit code 1 when a check fails or a folder cannot be read. The automatic build runs this on
the results the auto-demo saves (Linux and Windows).
"""
import csv
import os
import sys

FAIRING = "페어링 분리"  # the event's label in events.csv
TIME = "시각 [s]"
ALPHA = "받음각 [°]"
EVENT_TIME_STEP = 1e-3  # s, events.csv writes times with three decimals
MIN_ROWS = 1000


def read(path):
    with open(path, encoding="utf-8-sig", newline="") as f:
        return list(csv.reader(f))


def check(folder):
    """Returns (error or None, summary text)."""
    events = read(os.path.join(folder, "events.csv"))
    times = [float(r[0]) for r in events[1:] if len(r) >= 2 and r[1] == FAIRING]
    if len(times) != 1:
        return "%d fairing separation events in events.csv" % len(times), ""
    t_fairing = times[0]
    rows = read(os.path.join(folder, "ascent.csv"))
    if len(rows) < 2:
        return "ascent.csv has no rows", ""
    head = rows[0]
    if head[0] != TIME or head.count(ALPHA) != 1:
        return "ascent.csv header: no time or angle-of-attack column", ""
    k = head.index(ALPHA)
    before = after = skipped = 0
    largest = 0.0
    for n, row in enumerate(rows[1:], start=2):
        if len(row) != len(head):
            return "line %d has %d cells, the header %d" % (n, len(row), len(head)), ""
        t = float(row[0])
        cell = row[k]
        if abs(t - t_fairing) <= EVENT_TIME_STEP:
            skipped += 1
        elif t < t_fairing:
            before += 1
            try:
                value = float(cell)
            except ValueError:
                return "line %d (t = %s, before the fairing separation): cell '%s'" % (n, row[0], cell), ""
            if not 0.0 <= value <= 180.0:  # also false for nan
                return "line %d (t = %s): angle of attack %s" % (n, row[0], cell), ""
            largest = max(largest, value)
        else:
            after += 1
            if cell != "":
                return "line %d (t = %s, after the fairing separation): cell '%s', not empty" % (n, row[0], cell), ""
    if before <= MIN_ROWS or after <= MIN_ROWS:
        return "only %d rows before and %d after the fairing separation" % (before, after), ""
    return None, "fairing separation at %.3f s: %d rows with a value (largest %.4f deg), %d empty, %d not judged" % (
        t_fairing, before, largest, after, skipped)


def main(folders):
    if hasattr(sys.stdout, "reconfigure"):  # a folder name may not fit the console's code page
        sys.stdout.reconfigure(errors="backslashreplace")
    if not folders:
        print(__doc__)
        return 1
    failed = 0
    for folder in folders:
        name = os.path.basename(os.path.normpath(folder))
        try:
            error, summary = check(folder)
        except (OSError, ValueError, IndexError) as e:
            error, summary = "%s: %s" % (type(e).__name__, e), ""
        if error:
            failed += 1
            print("FAILED %s: %s" % (name, error))
        else:
            print("ok %s: %s" % (name, summary))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
