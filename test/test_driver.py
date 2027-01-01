#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

import errno
import importlib.util
import io
import queue
import unittest
from functools import partial
from pathlib import Path
from unittest.mock import Mock, patch

from dronecan import driver

script = Path(__file__).resolve().parents[1] / 'tools' / 'dronecan_bridge.py'
spec = importlib.util.spec_from_file_location('dronecan_bridge', script)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


class TestBridge(unittest.TestCase):
    def test_warn_once_per_destination(self):
        sources = [Mock(), Mock()]
        classic, busy = Mock(), Mock()
        classic.send_frame.side_effect = driver.DriverError('classic CAN only')
        busy.send_frame.side_effect = queue.Full
        drivers = sources + [classic, busy]
        unwarned = dict(zip(drivers, ['a', 'b', 'can1', 'can2']))
        frame = driver.CANFrame(1, bytes(12), True, canfd=True)
        with patch('threading.Thread.start'), patch('sys.stderr', new_callable=io.StringIO) as stderr:
            for source in sources:
                source.receive.side_effect = [frame, frame]
                thread = bridge.BridgeThread(source, drivers, None, 'test', unwarned)
                with self.assertRaises(StopIteration):
                    thread.loop()
        warnings = stderr.getvalue().splitlines()
        self.assertEqual(len(warnings), 2)
        self.assertIn('can1', warnings[0])
        self.assertIn('classic CAN only', warnings[0])
        self.assertIn('can2', warnings[1])
        self.assertIn('transmit queue full', warnings[1])
        for dest in (classic, busy):
            self.assertEqual(dest.send_frame.call_count, 4)


@unittest.skipUnless(driver.SocketCAN, 'SocketCAN requires Linux')
class TestSocketCAN(unittest.TestCase):
    def test_bridge_warns_once_for_rejected_fd_writes(self):
        unwarned = {}
        warn = partial(bridge._warn_drop, unwarned)
        with patch('dronecan.driver.socketcan.get_socket') as get_socket:
            sock = get_socket.return_value
            sock.fileno.return_value = 0
            sock.send.side_effect = [OSError(errno.EINVAL, 'classic CAN only'),
                                     OSError(errno.EMSGSIZE, 'too long'), 16,
                                     OSError(errno.ENETDOWN, 'offline')]
            adapter = driver.SocketCAN('can0', on_unsupported_canfd=warn)
        self.addCleanup(adapter.close)
        unwarned[adapter] = 'can0'
        with patch('sys.stderr', new_callable=io.StringIO) as stderr:
            adapter.send(1, bytes(12), canfd=True)
            adapter.send(2, bytes(12), canfd=True)
            adapter.send(3, b'')
            feedback = adapter._write_feedback_queue
            self.assertEqual(feedback.get(timeout=1).id, 3)
            warn(adapter, queue.Full())
        warnings = stderr.getvalue().splitlines()
        self.assertEqual(len(warnings), 1)
        self.assertIn('can0', warnings[0])
        self.assertIn('CAN FD', warnings[0])
        adapter.send(4, bytes(12), canfd=True)
        self.assertEqual(feedback.get(timeout=1).errno, errno.ENETDOWN)


if __name__ == '__main__':
    unittest.main()
