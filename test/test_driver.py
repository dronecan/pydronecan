#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

import unittest
from unittest.mock import Mock

import dronecan
from dronecan.driver.common import AbstractDriver, CANFrame
from dronecan.node import Node


class _StubDriver(AbstractDriver):
    def __init__(self, frames=None):
        super(_StubDriver, self).__init__()
        self._frames = list(frames or [])

    def receive(self, timeout=None):
        if not self._frames:
            return None
        frame = self._frames.pop(0)
        self._rx_hook(frame)
        return frame

    def send_frame(self, frame):
        self._tx_hook(frame)


class TestIOHookExceptions(unittest.TestCase):
    def setUp(self):
        self.driver = _StubDriver()
        self.frame = CANFrame(0x123, b'\x01\x02', False)

    def test_exception_caught_by_default(self):
        calls = []

        def failing_hook(direction, frame):
            raise OSError('disk full')

        def ok_hook(direction, frame):
            calls.append((direction, frame))

        self.driver.add_io_hook(failing_hook)
        self.driver.add_io_hook(ok_hook)

        with self.assertLogs('dronecan.driver.common', level='ERROR') as cm:
            self.driver._rx_hook(self.frame)

        self.assertTrue(any('disk full' in msg for msg in cm.output))
        self.assertEqual(calls, [(AbstractDriver.FRAME_DIRECTION_INCOMING, self.frame)])

    def test_exception_propagates_when_catch_exceptions_false(self):
        def failing_hook(direction, frame):
            raise OSError('disk full')

        self.driver.add_io_hook(failing_hook, catch_exceptions=False)

        with self.assertRaises(OSError) as ctx:
            self.driver._rx_hook(self.frame)
        self.assertIn('disk full', str(ctx.exception))

        with self.assertRaises(OSError) as ctx:
            self.driver.send_frame(self.frame)
        self.assertIn('disk full', str(ctx.exception))

    def test_exception_propagates_out_of_node_spin(self):
        dronecan.load_dsdl()
        driver = _StubDriver(frames=[self.frame])
        node = Node(driver)

        def failing_hook(direction, frame):
            raise OSError('disk full')

        driver.add_io_hook(failing_hook, catch_exceptions=False)

        with self.assertRaises(OSError) as ctx:
            node.spin(timeout=0.1)
        self.assertIn('disk full', str(ctx.exception))

    def test_hook_remover(self):
        cb = Mock()
        remover = self.driver.add_io_hook(cb, catch_exceptions=False)
        self.driver._rx_hook(self.frame)
        cb.assert_called_once_with(AbstractDriver.FRAME_DIRECTION_INCOMING, self.frame)

        cb.reset_mock()
        remover.remove()
        self.driver._rx_hook(self.frame)
        cb.assert_not_called()

    def test_raw_io_hook_defaults_to_catching(self):
        def failing_hook(direction, frame):
            raise RuntimeError('raw boom')

        self.driver._io_hooks.append(failing_hook)

        with self.assertLogs('dronecan.driver.common', level='ERROR') as cm:
            self.driver._tx_hook(self.frame)

        self.assertTrue(any('raw boom' in msg for msg in cm.output))


if __name__ == '__main__':
    unittest.main()
