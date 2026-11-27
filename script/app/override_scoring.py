"""Offline event metrics on the 100 Hz replay grid, using the independent schedule."""
import numpy as np


def event_metrics(run, reference):
    flags = run["override"]
    times = run["t"]
    driver = run["T_driver"]
    overlay = run["driver_ego"]["T_LKA"]
    # Operational onset of measurable opposing effort, independent of detector thresholds.
    effort = (driver * overlay < 0) & (abs(driver) >= 1.) & (abs(overlay) >= .1)
    edges = np.flatnonzero(np.diff(np.r_[False, reference == 1, False]))
    events = []
    for start, end in edges.reshape(-1, 2):
        active = flags[start:end] == 1
        hits = np.flatnonzero(active)
        first = start + hits[0] if hits.size else None
        effort_window = effort[start:end]
        directions = np.sign(driver[start:end])
        stable = effort_window[:-2] & effort_window[1:-1] & effort_window[2:]
        stable &= (directions[:-2] == directions[1:-1]) & (directions[1:-1] == directions[2:])
        onsets = np.flatnonzero(stable)
        since_effort = None
        if first is not None and onsets.size and start + onsets[0] <= first:
            since_effort = times[first] - times[start + onsets[0]]
        # Censor the tail at missing labels, missing estimates, the next event or file end.
        off = end
        while off < len(times) and reference[off] == 0 and flags[off] == 1:
            off += 1
        tail = None
        if hits.size and off < len(times) and reference[off] == 0 and flags[off] == 0:
            tail = times[off] - times[end]
        events.append(dict(onset=times[first] - times[start] if hits.size else None,
                           since_effort=since_effort, tail=tail,
                           runs=int(np.count_nonzero(np.diff(np.r_[False, active].astype(int)) == 1))))
    return events
