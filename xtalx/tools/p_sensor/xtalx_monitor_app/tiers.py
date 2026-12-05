# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
Thinning a sensor's older readings, so that its history fits a fixed
amount of RAM while still giving an overview of as much time as possible.

A history is an array of columns: row 0 holds the times, in non-decreasing
order, and each further row one field's values.  A row whose values are all
NaN is a gap, marking a disconnection; a single NaN value is a reading out
of range.
'''
import numpy as np


# Thinning turns each group of up to GROUP readings into 2 points.
GROUP = 4


def thin(data):
    '''
    Returns a copy of data, a history's columns, thinned about 2:1 for an
    older tier.  Each group of 3 or 4 readings becomes 2 points, at the
    group's first and last times, holding each field's minimum in one and
    its maximum in the other: whichever came first goes in the first point,
    so a rise still draws as a rise.  Both are real values, so the band the
    readings filled, spikes included, survives thinning again and again, and
    looks as glotlib2's level of detail draws more recent data from afar.

    Gaps are kept as they are, and groups never span one, so lines still
    break at each disconnection.  Groups start again after each gap, so a
    run of readings may end in a group of 1 or 2, which is kept as it is.
    A field's NaNs are ignored within a group, so a stretch out of range
    shorter than a group closes up; a field that is NaN throughout a group
    stays NaN.
    '''
    nrows, n = data.shape
    if n == 0:
        return data.copy()
    values = data[1:]
    gap    = np.all(np.isnan(values), axis=0)

    # Number the readings within each run between gaps, and start a group
    # at each gap, each run's first reading and every GROUP readings.
    idx       = np.arange(n)
    run_first = ~gap & np.concatenate(([True], gap[:-1]))
    run_start = np.maximum.accumulate(np.where(run_first, idx, 0))
    first     = gap | run_first | ((idx - run_start) % GROUP == 0)
    starts    = np.flatnonzero(first)
    sizes     = np.diff(np.append(starts, n))

    # Each group's values as a (field, group, GROUP) block, NaN-padded.
    offsets = np.arange(GROUP)
    valid   = offsets < sizes[:, None]
    cols    = np.where(valid, starts[:, None] + offsets, starts[:, None])
    block   = values[:, cols]
    block[:, ~valid] = np.nan

    # Each field's extremes in each group, the one that came first first.
    # An all-NaN field gives NaN for both.
    lo       = np.fmin.reduce(block, axis=2)
    hi       = np.fmax.reduce(block, axis=2)
    lo_first = (np.argmax(block == lo[..., None], axis=2) <=
                np.argmax(block == hi[..., None], axis=2))
    v0       = np.where(lo_first, lo, hi)
    v1       = np.where(lo_first, hi, lo)

    # Groups of 3 or more become a pair of points; smaller ones and gaps are
    # copied as they are.
    paired     = sizes >= 3
    counts     = np.where(paired, 2, sizes)
    out_starts = np.cumsum(counts) - counts
    out        = np.empty((nrows, counts.sum()))

    t  = data[0]
    ps = out_starts[paired]
    out[0, ps]      = t[starts[paired]]
    out[1:, ps]     = v0[:, paired]
    out[0, ps + 1]  = t[(starts + sizes - 1)[paired]]
    out[1:, ps + 1] = v1[:, paired]

    kept      = np.repeat(~paired, sizes)
    group_pos = idx - np.repeat(starts, sizes)
    dest      = np.repeat(out_starts, sizes) + group_pos
    out[:, dest[kept]] = data[:, kept]
    return out
