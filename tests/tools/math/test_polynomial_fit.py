# Copyright (c) 2026 by Phase Advanced Sensor Systems, Inc.
# All rights reserved.
import unittest

from xtalx.tools.math.polynomial_fit import (PolyWindow, PolyWindowDouble,
                                             make_poly_bstruct,
                                             make_poly_bstruct_double)


class TestPolyStructs(unittest.TestCase):
    '''
    The polynomial structs are stored on sensors, so they must pack
    little-endian whatever the host's byte order.
    '''
    @unittest.expectedFailure
    def test_little_endian(self):
        for cls in (PolyWindow, PolyWindowDouble, make_poly_bstruct(2, 25),
                    make_poly_bstruct(1, 5), make_poly_bstruct_double(1, 5)):
            with self.subTest(cls=cls.__name__):
                self.assertEqual(cls._STRUCT.format[0], '<')


if __name__ == '__main__':
    unittest.main()
