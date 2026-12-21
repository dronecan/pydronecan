import socket
import threading
import time
import unittest

from dronecan.driver import socketcan
from dronecan.driver.common import CANFrame


class BlockingSocket:
    def __init__(self):
        self._sock, self._peer = socket.socketpair()
        self.sent = []
        self.blocked = threading.Event()
        self.release = threading.Event()
        self.first = True
        self.closed = False

    def fileno(self):
        return self._sock.fileno()

    def setsockopt(self, *args):
        pass

    def send(self, data):
        if self.first:
            self.first = False
            self.blocked.set()
            self.release.wait(5)
        self.sent.append(data)
        return len(data)

    def close(self):
        self.closed = True
        self._sock.close()
        self._peer.close()


class TestSocketCanClose(unittest.TestCase):
    def test_close_flushes_queue_and_drains_feedback(self):
        import dronecan.driver.socketcan as sc
        original = sc.get_socket
        fake = BlockingSocket()
        sc.get_socket = lambda ifname: fake
        try:
            driver = sc.SocketCAN('vcan0')
            seen = []
            driver.add_io_hook(lambda direction, frame: seen.append((direction, frame.id)))
            frames = [
                CANFrame(0x101, bytearray([1]), False),
                CANFrame(0x102, bytearray([2]), False),
                CANFrame(0x103, bytearray([3]), False),
            ]
            driver.send_frame(frames[0])
            self.assertTrue(fake.blocked.wait(2))
            driver.send_frame(frames[1])
            driver.send_frame(frames[2])
            closer = threading.Thread(target=driver.close)
            closer.start()
            deadline = time.time() + 2
            while not driver._writer_thread_should_stop and time.time() < deadline:
                time.sleep(0.005)
            fake.release.set()
            closer.join(5)
            self.assertFalse(closer.is_alive())
            self.assertEqual(len(fake.sent), 3)
            self.assertEqual([item[1] for item in seen], [0x101, 0x102, 0x103])
        finally:
            sc.get_socket = original


if __name__ == '__main__':
    unittest.main()
