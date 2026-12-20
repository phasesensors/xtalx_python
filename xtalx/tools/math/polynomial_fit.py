# Copyright (c) 2020-2024 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import numpy

import btype

from .hex_funcs import hex_to_double


SUPERSCRIPT = [
    '\u2070',
    '\u00B9',
    '\u00B2',
    '\u00B3',
    '\u2074',
    '\u2075',
    '\u2076',
    '\u2077',
    '\u2078',
    '\u2079',
    ]

SUBSCRIPT = [
    '\u2080',
    '\u2081',
    '\u2082',
    '\u2083',
    '\u2084',
    '\u2085',
    '\u2086',
    '\u2087',
    '\u2088',
    '\u2089',
    ]

TYPE_TABLE = {}
TYPE_TABLE_DOUBLE = {}
TYPE_TABLE_EFFICIENT = {}
TYPE_TABLE_EFFICIENT_DOUBLE = {}


def number_script(v, script_array):
    assert isinstance(v, int)

    v = str(v)
    s = ''
    for c in v:
        s += script_array[ord(c) - 48]
    return s


def superscript(v):
    if v == 1:
        return ''
    return number_script(v, SUPERSCRIPT)


def subscript(v):
    return number_script(v, SUBSCRIPT)


class PolyWindow(btype.Struct, endian='<'):
    low     = btype.uint64_t(0xFFFFFFFFFFFFFFFF)
    high    = btype.uint64_t(0xFFFFFFFFFFFFFFFF)


class PolyWindowDouble(btype.Struct, endian='<'):
    low     = btype.float64_t()
    high    = btype.float64_t()


class PolyWindowEfficient(btype.Struct, endian='<'):
    k1  = btype.uint64_t(0xFFFFFFFFFFFFFFFF)
    k2  = btype.uint64_t(0xFFFFFFFFFFFFFFFF)


class PolyWindowEfficientDouble(btype.Struct, endian='<'):
    k1  = btype.float64_t()
    k2  = btype.float64_t()


def _make_poly_bstruct(Nvars, Ncoefs, window_cls, coef, type_table):
    if (Nvars, Ncoefs) in type_table:
        return type_table[(Nvars, Ncoefs)]

    class _Poly(btype.Struct, endian='<'):
        nvars   = btype.uint32_t(0xFFFFFFFF)
        order   = btype.uint32_t(0xFFFFFFFF)
        windows = btype.Array(window_cls(), Nvars)
        coefs   = btype.Array(coef, Ncoefs)
    type_table[(Nvars, Ncoefs)] = _Poly

    return _Poly


def make_poly_bstruct(Nvars, Ncoefs):
    return _make_poly_bstruct(Nvars, Ncoefs, PolyWindow,
                              btype.uint64_t(0xFFFFFFFFFFFFFFFF), TYPE_TABLE)


def make_poly_bstruct_double(Nvars, Ncoefs):
    return _make_poly_bstruct(Nvars, Ncoefs, PolyWindowDouble,
                              btype.float64_t(), TYPE_TABLE_DOUBLE)


def make_poly_efficient_bstruct(Nvars, Ncoefs):
    return _make_poly_bstruct(Nvars, Ncoefs, PolyWindowEfficient,
                              btype.uint64_t(0xFFFFFFFFFFFFFFFF),
                              TYPE_TABLE_EFFICIENT)


def make_poly_efficient_bstruct_double(Nvars, Ncoefs):
    return _make_poly_bstruct(Nvars, Ncoefs, PolyWindowEfficientDouble,
                              btype.float64_t(), TYPE_TABLE_EFFICIENT_DOUBLE)


class PolynomialFit1D:
    def __init__(self, order, pf, RR=None):
        self.order = order
        self.pf    = pf
        self.RR    = RR

    @staticmethod
    def from_samples(X, Y, order=1):
        '''
        Given a set of (x, y) samples, generate the best least-squares fit to
        the data using the given order.
        '''
        assert len(X) == len(Y)
        X      = numpy.array(X)
        Y      = numpy.array(Y)
        pf     = numpy.polynomial.polynomial.Polynomial.fit(X, Y, order)
        y_mean = numpy.mean(Y)
        SStot  = numpy.sum((Y - y_mean)**2)
        SSreg  = numpy.sum((pf(X) - y_mean)**2)
        RR     = SSreg / SStot if SStot != 0 else None
        return PolynomialFit1D(order, pf, RR=RR)

    @staticmethod
    def from_domain_coefs(x_domain, coefs):
        '''
        Given the x_domain and a list of coefficients of the form:

            x_domain = [low, high]
            coefs    = [x0, x1, x2, ..., xN]

        generate the fit polynomial for evaluation purposes.
        '''
        order = len(coefs) - 1
        pf    = numpy.polynomial.polynomial.Polynomial(coefs, domain=x_domain)
        return PolynomialFit1D(order, pf)

    @staticmethod
    def from_k1_k2_coefs(k1, k2, coefs):
        '''
        Given k1 and k2 and a list of coefficients of the form:

            k1    = 2 / (high - low)
            k2    = (high + low) / (high - low)
            coefs = [x0, x1, x2, ..., xN]

        generate the fit polynomial for evaluation purposes.
        '''
        low   = (k2 - 1) / k1
        high  = (k2 + 1) / k1
        return PolynomialFit1D.from_domain_coefs([low, high], coefs)

    @staticmethod
    def from_poly_bstruct(p):
        '''
        Generate the fit polynomial from a make_poly_bstruct() btype class.
        '''
        assert p.nvars == 1
        order  = p.order
        x_domain = (hex_to_double(p.windows[0].low),
                    hex_to_double(p.windows[0].high))
        coefs = [hex_to_double(p.coefs[i]) for i in range(order + 1)]
        return PolynomialFit1D.from_domain_coefs(x_domain, coefs)

    @staticmethod
    def from_poly_efficient_bstruct_double(p):
        '''
        Generate the fit polynomial from a make_poly_efficient_bstruct_double()
        btype class.
        '''
        assert p.nvars == 1
        coefs = [p.coefs[i] for i in range(p.order + 1)]
        return PolynomialFit1D.from_k1_k2_coefs(
                p.windows[0].k1, p.windows[0].k2, coefs)

    def __call__(self, x):
        return self.pf(x)

    @staticmethod
    def _polystr(coef):
        s      = '%.15f' % coef[0]
        for i, c in enumerate(coef[1:]):
            s += ' + %.15f*x%s' % (c, superscript(i + 1))
        return s

    def __repr__(self):
        s = PolynomialFit1D._polystr(self.pf.coef)
        s += '\n : x(%s, %s) -> [-1. 1.]' % (float(self.pf.domain[0]),
                                             float(self.pf.domain[1]))
        return s

    def to_poly_class_double_efficient(self, Ncoefs):
        cls               = make_poly_efficient_bstruct_double(1, Ncoefs)
        p                 = cls()
        low               = self.pf.domain[0]
        high              = self.pf.domain[1]
        p.nvars           = 1
        p.order           = self.order
        p.windows[0].k1   = 2 / (high - low)
        p.windows[0].k2   = (high + low) / (high - low)
        for i, c in enumerate(self.pf.coef):
            p.coefs[i] = c
        return p


class PolynomialFit2D:
    def __init__(self, x_domain, y_domain, coefs):
        self.x_domain = x_domain
        self.y_domain = y_domain
        self.coefs    = coefs

    @staticmethod
    def from_domain_coefs(x_domain, y_domain, coefs):
        '''
        Given the x_domain, y_domain and a list of coefficients of the form:

            [x0y0, x0y1, x0y2, ..., x0yN,
             x1y0, x1y1, x1y2, ..., x1yN,
             ...
             xNy0, xNy1, xNy2, ..., xNyN]

        i.e. coefs[i*(N + 1) + j] is the coefficient of x**i * y**j, generate
        the fit polynomial for evaluation purposes.
        '''
        order = round(math.sqrt(len(coefs))) - 1
        return PolynomialFit2D(x_domain, y_domain,
                               numpy.reshape(coefs, (order + 1, order + 1)))

    @staticmethod
    def from_k1_k2_coefs(k1x, k2x, k1y, k2y, coefs):
        '''
        Given k1 and k2 coefficients as in PolynomialFit1D.from_k1_k2_coefs(),
        and a list of coefficients in the same form as
        PolynomialFit2D.from_domain_coefs(), generate the fit polynomial for
        evaluation purposes.
        '''
        low_x   = (k2x - 1) / k1x
        high_x  = (k2x + 1) / k1x
        low_y   = (k2y - 1) / k1y
        high_y  = (k2y + 1) / k1y
        return PolynomialFit2D.from_domain_coefs([low_x, high_x],
                                                 [low_y, high_y],
                                                 coefs)

    @staticmethod
    def from_poly_bstruct(p):
        '''
        Generate the fit polynomial from a make_poly_bstruct() btype class.
        '''
        assert p.nvars == 2
        order = p.order
        x_domain = (hex_to_double(p.windows[0].low),
                    hex_to_double(p.windows[0].high))
        y_domain = (hex_to_double(p.windows[1].low),
                    hex_to_double(p.windows[1].high))
        coefs = [hex_to_double(p.coefs[i]) for i in range((order + 1)**2)]
        return PolynomialFit2D.from_domain_coefs(x_domain, y_domain, coefs)

    @staticmethod
    def from_poly_efficient_bstruct_double(p):
        '''
        Generate the fit polynomial from a make_poly_efficient_bstruct_double()
        btype class.
        '''
        assert p.nvars == 2
        coefs = [p.coefs[i] for i in range((p.order + 1)**2)]
        return PolynomialFit2D.from_k1_k2_coefs(
                p.windows[0].k1, p.windows[0].k2,
                p.windows[1].k1, p.windows[1].k2,
                coefs)

    @staticmethod
    def _mapped(p, domain):
        l = domain[0]
        h = domain[1]
        return 2*(p - l)/(h - l) - 1

    def __call__(self, x, y):
        x = self._mapped(x, self.x_domain)
        y = self._mapped(y, self.y_domain)
        return numpy.polynomial.polynomial.polyval2d(x, y, self.coefs)

    @staticmethod
    def _polystr(coef):
        deg_x, deg_y = coef.shape
        s = '   |'
        for x in range(deg_x):
            if x == 0:
                p = '1'
            else:
                p = 'x%s' % superscript(x)
            s += ' %12s' % p
        l = '---+'
        for x in range(deg_x):
            l += ' ------------'
        s += '\n%s\n' % l
        for y in range(deg_y):
            if y == 0:
                p = '1'
            else:
                p = 'y%s' % superscript(y)
            s += '%-2s |' % p
            for x in range(deg_x):
                s += ' %12.5f' % coef[x][y]
            s += '\n'
        s += l
        return s

    def __repr__(self):
        return PolynomialFit2D._polystr(self.coefs) + (
            '\n : x%s -> [-1. 1.]\n : y%s -> [-1. 1.]' %
            (self.x_domain, self.y_domain))

    def to_poly_class_double_efficient(self, Ncoefs):
        cls               = make_poly_efficient_bstruct_double(2, Ncoefs)
        p                 = cls()
        low_x             = self.x_domain[0]
        high_x            = self.x_domain[1]
        low_y             = self.y_domain[0]
        high_y            = self.y_domain[1]
        p.nvars           = 2
        p.order           = self.coefs.shape[0] - 1
        p.windows[0].k1   = 2 / (high_x - low_x)
        p.windows[0].k2   = (high_x + low_x) / (high_x - low_x)
        p.windows[1].k1   = 2 / (high_y - low_y)
        p.windows[1].k2   = (high_y + low_y) / (high_y - low_y)
        for i, c in enumerate(self.coefs.flatten()):
            p.coefs[i] = float(c)
        return p
