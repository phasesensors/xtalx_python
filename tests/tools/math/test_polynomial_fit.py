# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import math
import struct
import unittest

import numpy

from xtalx.tools.math.polynomial_fit import (PolynomialFit1D,
                                             PolyWindow, PolyWindowDouble,
                                             PolyWindowEfficient,
                                             PolyWindowEfficientDouble,
                                             make_poly_bstruct,
                                             make_poly_bstruct_double,
                                             make_poly_efficient_bstruct,
                                             make_poly_efficient_bstruct_double)


# Each struct builder, with its window class and the names of the two
# window fields.
BUILDERS = [
    (make_poly_bstruct, PolyWindow, ('low', 'high')),
    (make_poly_bstruct_double, PolyWindowDouble, ('low', 'high')),
    (make_poly_efficient_bstruct, PolyWindowEfficient, ('k1', 'k2')),
    (make_poly_efficient_bstruct_double, PolyWindowEfficientDouble,
     ('k1', 'k2')),
    ]

# Builders whose window fields and coefficients are doubles rather than
# the raw bits of a double.
DOUBLE_BUILDERS = (make_poly_bstruct_double,
                   make_poly_efficient_bstruct_double)

# Windows to test with: a narrow one far from zero, like a sensor's
# frequency range, one straddling zero and the unit interval.
DOMAINS = [(262013.25, 262471.5), (-3.0, 5.0), (0.0, 1.0)]

# A cubic with distinct coefficients, so that a misplaced or dropped
# coefficient changes the result.
COEFS_1D = [25.1, 3.2, -0.04, 1.0e-3]


def k1_k2(low, high):
    return 2 / (high - low), (high + low) / (high - low)


def sample_points(low, high):
    return numpy.linspace(low, high, 7)


class TestPolyStructs(unittest.TestCase):
    '''
    The polynomial structs are stored on sensors, so they must pack
    little-endian whatever the host's byte order.
    '''
    def test_little_endian(self):
        for cls in (PolyWindow, PolyWindowDouble, PolyWindowEfficient,
                    PolyWindowEfficientDouble, make_poly_bstruct(2, 25),
                    make_poly_bstruct(1, 5), make_poly_bstruct_double(1, 5),
                    make_poly_efficient_bstruct(1, 5),
                    make_poly_efficient_bstruct(2, 25),
                    make_poly_efficient_bstruct_double(1, 5),
                    make_poly_efficient_bstruct_double(2, 25)):
            with self.subTest(cls=cls.__name__):
                self.assertEqual(cls._STRUCT.format[0], '<')


class TestPolyStructBuilders(unittest.TestCase):
    def test_size(self):
        # Two uint32 header fields, two 8-byte fields per window and one
        # 8-byte field per coefficient, with no padding.
        for builder, _, _ in BUILDERS:
            for Nvars, Ncoefs in ((1, 5), (2, 16), (2, 25)):
                with self.subTest(builder=builder.__name__, Nvars=Nvars,
                                  Ncoefs=Ncoefs):
                    cls = builder(Nvars, Ncoefs)
                    self.assertEqual(cls._STRUCT.size,
                                     8 + 16 * Nvars + 8 * Ncoefs)

    def test_cached(self):
        for builder, _, _ in BUILDERS:
            with self.subTest(builder=builder.__name__):
                cls = builder(1, 7)
                self.assertIs(builder(1, 7), cls)
                self.assertIsNot(builder(1, 8), cls)
                self.assertIsNot(builder(2, 7), cls)

    def test_separate_caches(self):
        classes = [builder(1, 9) for builder, _, _ in BUILDERS]
        self.assertEqual(len(set(classes)), len(classes))

    def test_windows(self):
        for builder, window_cls, (f1, f2) in BUILDERS:
            with self.subTest(builder=builder.__name__):
                p = builder(2, 5)()
                self.assertEqual(len(p.windows), 2)
                for w in p.windows:
                    self.assertIsInstance(w, window_cls)
                    self.assertTrue(hasattr(w, f1))
                    self.assertTrue(hasattr(w, f2))
                self.assertEqual(len(p.coefs), 5)

    def test_defaults(self):
        for builder, _, (f1, f2) in BUILDERS:
            with self.subTest(builder=builder.__name__):
                p = builder(2, 3)()
                self.assertEqual(p.nvars, 0xFFFFFFFF)
                self.assertEqual(p.order, 0xFFFFFFFF)
                if builder in DOUBLE_BUILDERS:
                    blank = 0.0
                else:
                    blank = 0xFFFFFFFFFFFFFFFF
                for w in p.windows:
                    self.assertEqual(getattr(w, f1), blank)
                    self.assertEqual(getattr(w, f2), blank)
                self.assertEqual(list(p.coefs), [blank] * 3)

    def test_layout(self):
        # Fields are packed in order: nvars, order, each window's two
        # fields, then the coefficients.
        for builder, _, (f1, f2) in BUILDERS:
            with self.subTest(builder=builder.__name__):
                if builder in DOUBLE_BUILDERS:
                    vals = [1.5, -2.25, 3.0e5, 4.125, 5.5, 6.75, 7.0]
                    fmt  = '<II7d'
                else:
                    vals = [0x0102030405060708 * (i + 1) for i in range(7)]
                    fmt  = '<II7Q'
                p = builder(2, 3)()
                p.nvars = 2
                p.order = 1
                setattr(p.windows[0], f1, vals[0])
                setattr(p.windows[0], f2, vals[1])
                setattr(p.windows[1], f1, vals[2])
                setattr(p.windows[1], f2, vals[3])
                for i in range(3):
                    p.coefs[i] = vals[4 + i]
                data = struct.pack(fmt, 2, 1, *vals)
                self.assertEqual(p.pack(), data)

                q = builder(2, 3).unpack(data)
                self.assertEqual(q.nvars, 2)
                self.assertEqual(q.order, 1)
                self.assertEqual(getattr(q.windows[0], f1), vals[0])
                self.assertEqual(getattr(q.windows[0], f2), vals[1])
                self.assertEqual(getattr(q.windows[1], f1), vals[2])
                self.assertEqual(getattr(q.windows[1], f2), vals[3])
                self.assertEqual(list(q.coefs), vals[4:])


class TestPolynomialFit1DEfficient(unittest.TestCase):
    def assertClose(self, actual, expected, rel=1e-9):
        self.assertTrue(math.isclose(actual, expected, rel_tol=rel,
                                     abs_tol=rel),
                        '%r != %r' % (actual, expected))

    def assertSamePoly(self, f, g, low, high):
        self.assertEqual(f.order, g.order)
        for x in sample_points(low, high):
            self.assertClose(f(x), g(x))

    def test_k1_k2_map_window(self):
        # k1*x - k2 maps the window [low, high] onto [-1, 1].
        for low, high in DOMAINS:
            with self.subTest(domain=(low, high)):
                k1, k2 = k1_k2(low, high)
                self.assertClose(k1 * low - k2, -1)
                self.assertClose(k1 * high - k2, 1)

    def test_from_k1_k2_coefs(self):
        for low, high in DOMAINS:
            with self.subTest(domain=(low, high)):
                k1, k2 = k1_k2(low, high)
                f = PolynomialFit1D.from_k1_k2_coefs(k1, k2, COEFS_1D)
                self.assertEqual(f.order, 3)
                self.assertClose(f.pf.domain[0], low, rel=1e-14)
                self.assertClose(f.pf.domain[1], high, rel=1e-14)
                self.assertEqual(list(f.pf.coef), COEFS_1D)
                self.assertSamePoly(
                    f, PolynomialFit1D.from_domain_coefs([low, high],
                                                         COEFS_1D),
                    low, high)
                for x in sample_points(low, high):
                    self.assertClose(
                        f(x), numpy.polynomial.polynomial.polyval(
                            k1 * x - k2, COEFS_1D))

    def test_to_poly_class_double_efficient(self):
        for low, high in DOMAINS:
            with self.subTest(domain=(low, high)):
                f = PolynomialFit1D.from_domain_coefs([low, high], COEFS_1D)
                p = f.to_poly_class_double_efficient(5)
                self.assertIsInstance(
                    p, make_poly_efficient_bstruct_double(1, 5))
                self.assertEqual(p.nvars, 1)
                self.assertEqual(p.order, 3)
                k1, k2 = k1_k2(low, high)
                self.assertClose(p.windows[0].k1, k1, rel=1e-15)
                self.assertClose(p.windows[0].k2, k2, rel=1e-15)
                self.assertEqual(list(p.coefs), COEFS_1D + [0.0])

    def test_to_poly_class_double_efficient_pack(self):
        # The packed form is the header, k1, k2 and then every coefficient
        # slot, with unused slots zeroed.
        low, high = DOMAINS[0]
        f = PolynomialFit1D.from_domain_coefs([low, high], COEFS_1D)
        p = f.to_poly_class_double_efficient(6)
        self.assertEqual(p.pack(),
                         struct.pack('<IIdd6d', 1, 3, p.windows[0].k1,
                                     p.windows[0].k2, *COEFS_1D, 0.0, 0.0))

    def test_to_poly_class_double_efficient_too_few_slots(self):
        f = PolynomialFit1D.from_domain_coefs([0.0, 1.0], COEFS_1D)
        with self.assertRaises(IndexError):
            f.to_poly_class_double_efficient(3)

    def test_to_poly_class_double_efficient_from_samples(self):
        X = numpy.linspace(-40.0, 125.0, 50)
        Y = 0.5 + 0.01 * X - 2.0e-5 * X**2
        f = PolynomialFit1D.from_samples(X, Y, order=2)
        p = f.to_poly_class_double_efficient(5)
        self.assertEqual(p.order, 2)
        for x in X:
            self.assertClose(
                numpy.polynomial.polynomial.polyval(
                    p.windows[0].k1 * x - p.windows[0].k2, list(p.coefs)),
                f(x))

    def test_from_poly_efficient_bstruct_double(self):
        for low, high in DOMAINS:
            with self.subTest(domain=(low, high)):
                f = PolynomialFit1D.from_domain_coefs([low, high], COEFS_1D)
                p = f.to_poly_class_double_efficient(4)
                g = PolynomialFit1D.from_poly_efficient_bstruct_double(p)
                self.assertSamePoly(f, g, low, high)
                self.assertEqual(list(g.pf.coef), COEFS_1D)

    def test_from_poly_efficient_bstruct_double_unpacked(self):
        for low, high in DOMAINS:
            with self.subTest(domain=(low, high)):
                f = PolynomialFit1D.from_domain_coefs([low, high], COEFS_1D)
                cls = make_poly_efficient_bstruct_double(1, 5)
                data = f.to_poly_class_double_efficient(5).pack()
                g = PolynomialFit1D.from_poly_efficient_bstruct_double(
                        cls.unpack(data))
                self.assertSamePoly(f, g, low, high)

    def test_from_poly_efficient_bstruct_double_unused_slots(self):
        # Only the first order + 1 coefficients belong to the polynomial;
        # whatever is in the remaining slots is ignored.
        low, high = DOMAINS[0]
        f = PolynomialFit1D.from_domain_coefs([low, high], COEFS_1D)
        p = f.to_poly_class_double_efficient(8)
        for i in range(4, 8):
            p.coefs[i] = math.nan
        g = PolynomialFit1D.from_poly_efficient_bstruct_double(p)
        self.assertEqual(list(g.pf.coef), COEFS_1D)
        self.assertSamePoly(f, g, low, high)

    def test_from_poly_efficient_bstruct_double_nvars(self):
        p = make_poly_efficient_bstruct_double(2, 4)()
        p.nvars = 2
        p.order = 1
        with self.assertRaises(AssertionError):
            PolynomialFit1D.from_poly_efficient_bstruct_double(p)


if __name__ == '__main__':
    unittest.main()
