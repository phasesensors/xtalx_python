# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import struct
import unittest

from xtalx.tools.math.polynomial_fit import (PolyWindow, PolyWindowDouble,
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


if __name__ == '__main__':
    unittest.main()
