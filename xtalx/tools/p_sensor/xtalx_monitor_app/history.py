# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
'''
A sensor's readings: Sample, one reading, and History, all of a sensor's
readings that the monitor keeps.
'''
import math

import numpy as np

from . import tiers


class Sample:
    '''
    A sensor's reading.  t is in seconds since the monitor started; the
    values are NaN where the reading was out of range or couldn't be
    converted, and all of them are NaN for the gap marking a disconnection.
    A sensor that can tell gives a frequency of inf if it overflowed, or
    -inf if it underflowed; those are only for showing the latest reading,
    and a History holds NaN instead.  (An XTIHR also sends -inf for a
    pressure or temperature it couldn't convert, but xtalx's driver makes
    that None, which is NaN here.)
    '''
    __slots__ = ('t', 'pressure_psi', 'temp_c', 'pressure_freq', 'temp_freq')

    def __init__(self, t, pressure_psi, temp_c, pressure_freq, temp_freq):
        self.t             = t
        self.pressure_psi  = pressure_psi
        self.temp_c        = temp_c
        self.pressure_freq = pressure_freq
        self.temp_freq     = temp_freq

    @staticmethod
    def gap(t):
        return Sample(t, math.nan, math.nan, math.nan, math.nan)

    def is_gap(self):
        values = (self.pressure_psi, self.temp_c, self.pressure_freq,
                  self.temp_freq)
        return all(math.isnan(v) for v in values)

    def _values(self):
        return tuple(getattr(self, f) for f in self.__slots__)

    def __eq__(self, other):
        '''
        Samples are equal if every field is, counting NaN as equal to NaN
        (as in a gap).
        '''
        if not isinstance(other, Sample):
            return NotImplemented
        return all(a == b or (math.isnan(a) and math.isnan(b))
                   for a, b in zip(self._values(), other._values()))

    __hash__ = None

    def __repr__(self):
        return 'Sample%r' % (self._values(),)


def latest_reading(samples):
    '''
    Returns the newest of samples, a list of Samples, that isn't a gap, or
    None if there is none.
    '''
    for s in reversed(samples):
        if not s.is_gap():
            return s
    return None


class History:
    '''
    A sensor's readings, in time order, as numpy float64 columns, one per
    Sample field: about 40 bytes a reading, where Sample objects took about
    250.  Appending is amortised O(1), as the columns double their capacity
    when full.  Readings read back as Samples, by index or by iterating,
    and whole fields as arrays with column(), which the plots use.  Infinite
    values, from frequencies that overflowed or underflowed, become NaN,
    so they are gaps in the plots.

    With a limit, it holds at most about limit points, in tiers (see the
    tiers module): older readings are thinned, and the oldest dropped.  The
    tiers lie end to end in the columns, oldest first, so the columns stay
    in time order.  counts[k] is the number of points in tier k, newest
    (tier 0) first.  Each time older readings are thinned or dropped,
    generation goes up by one, so the plots know to reload rather than
    append.
    '''
    FIELDS = Sample.__slots__

    # Room for a few readings more than the limit, which arrive before tier
    # 0 overflows.
    SLACK = 1024

    def __init__(self, capacity=1024, limit=None):
        self.n          = 0
        self.data       = np.empty((len(self.FIELDS), capacity))
        self.counts     = [0] * (1 + tiers.NTIERS)
        self.caps       = None
        self.limit      = None
        self.generation = 0
        self.set_limit(limit)

    @classmethod
    def from_columns(cls, *columns, limit=None):
        '''
        Returns a History holding the arrays columns, one per field in
        FIELDS order, all the same length, within limit points.
        '''
        h           = cls(0)
        h.data      = np.array(columns, dtype=np.float64)
        h.n         = h.data.shape[1]
        h.counts[0] = h.n
        h.set_limit(limit)
        return h

    def __len__(self):
        return self.n

    def set_limit(self, limit):
        '''
        Limits the history to about limit points, or none if None, thinning
        or dropping older readings to fit.  Raising the limit makes room for
        more, but readings already thinned stay thinned.
        '''
        self.limit = limit
        self.caps  = None if limit is None else tiers.tier_capacities(limit)
        self._fit()
        if limit is not None and self.data.shape[1] > limit + self.SLACK:
            self.data = self.data[:, :max(self.n, limit + self.SLACK)].copy()

    def _reserve(self, n):
        cap = self.data.shape[1]
        if n <= cap:
            return
        size = max(2 * cap, 1024)
        if self.limit is not None:
            size = min(size, self.limit + self.SLACK)
        data = np.empty((len(self.FIELDS), max(n, size)))
        data[:, :self.n] = self.data[:, :self.n]
        self.data = data

    def extend(self, samples):
        '''
        Appends samples, a list of Samples.
        '''
        k = len(samples)
        if not k:
            return
        self._reserve(self.n + k)
        new = np.array([[getattr(smp, f) for smp in samples]
                        for f in self.FIELDS], dtype=np.float64)
        new[np.isinf(new)] = np.nan
        self.data[:, self.n:self.n + k] = new
        self.n         += k
        self.counts[0] += k
        self._fit()

    def _fit(self):
        '''
        Spills each overflowing tier's oldest points into the next, newest
        tier first, thinning them, or drops them from the last tier.
        '''
        if self.caps is None:
            return
        spilled = False
        last    = len(self.caps) - 1
        for k, cap in enumerate(self.caps):
            amount = tiers.spill_size(self.counts[k], cap)
            if not amount:
                continue
            start = sum(self.counts[k + 1:])
            end   = start + amount
            if k < last:
                thinned = tiers.thin(self.data[:, start:end])
            else:
                thinned = self.data[:, :0]
            m = thinned.shape[1]
            self.data[:, start:start + m] = thinned
            self.data[:, start + m:self.n - amount + m] = \
                self.data[:, end:self.n]
            self.n         -= amount - m
            self.counts[k] -= amount
            if k < last:
                self.counts[k + 1] += m
            spilled = True
        if spilled:
            self.generation += 1

    def column(self, field):
        '''
        Returns a view of field's values, one per reading.
        '''
        return self.data[self.FIELDS.index(field), :self.n]

    def __getitem__(self, i):
        if not -self.n <= i < self.n:
            raise IndexError('history index out of range')
        return Sample(*self.data[:, i % self.n].tolist())

    def __iter__(self):
        for i in range(self.n):
            yield self[i]

    def __eq__(self, other):
        return list(self) == list(other)

    __hash__ = None
