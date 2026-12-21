#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

import unittest
from dronecan import driver
from dronecan.driver.common import AbstractDriver, CANFrame


class TestIOHookExceptions(unittest.TestCase):
    def setUp(self):
        self.driver = AbstractDriver()
        self.frame = CANFrame(0x123, bytearray(b'\x01\x02'), True)

    def test_hook_exceptions_are_caught_and_logged_by_default(self):
        def hook(direction, frame):
            raise RuntimeError('hook failure')

        self.driver.add_io_hook(hook)
        with self.assertLogs('dronecan.driver.common', level='ERROR') as logs:
            self.driver._rx_hook(self.frame)
        self.assertIn('Uncaught exception from CAN IO hook', logs.output[0])

    def test_hook_exceptions_can_propagate(self):
        def hook(direction, frame):
            raise RuntimeError('hook failure')

        self.driver.add_io_hook(hook, catch_exceptions=False)
        with self.assertRaises(RuntimeError):
            self.driver._rx_hook(self.frame)
        with self.assertRaises(RuntimeError):
            self.driver._tx_hook(self.frame)


if __name__ == '__main__':
    unittest.main()
