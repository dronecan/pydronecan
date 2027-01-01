#
# Copyright (C) 2014-2015  UAVCAN Development Team  <uavcan.org>
#
# This software is distributed under the terms of the MIT License.
#
# Author: Ben Dyer <ben_dyer@mac.com>
#         Pavel Kirienko <pavel.kirienko@zubax.com>
#

import errno
import unittest
from unittest.mock import Mock, patch

from dronecan import driver


@unittest.skipUnless(driver.SocketCAN, 'SocketCAN requires Linux')
class TestSocketCAN(unittest.TestCase):
    def test_report_rejected_fd_writes(self):
        with patch('dronecan.driver.socketcan.get_socket') as get_socket:
            sock = get_socket.return_value
            sock.fileno.return_value = 0
            sock.send.side_effect = [OSError(errno.EINVAL, 'classic CAN only'), 16,
                                     OSError(errno.ENETDOWN, 'offline')]
            rejected = Mock()
            adapter = driver.SocketCAN('can0', on_unsupported_canfd=rejected)
        self.addCleanup(adapter.close)
        adapter.send(1, bytes(12), canfd=True)
        adapter.send(2, b'')
        adapter.send(3, bytes(12), canfd=True)
        feedback = adapter._write_feedback_queue
        self.assertEqual(feedback.get(timeout=1).id, 2)
        rejected.assert_called_once()
        self.assertEqual(feedback.get(timeout=1).errno, errno.ENETDOWN)


if __name__ == '__main__':
    unittest.main()
