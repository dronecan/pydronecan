"""DPC-20 transport tests using serial records from the Hitec bench."""
import random
import threading
import time
import unittest
from unittest.mock import patch

from dronecan import driver
from dronecan.driver import dpc20


VERSION = bytes.fromhex('04 33 1f')
CONFIG = bytes.fromhex('06 55 00 00 00 00 00 00 55 07 07')
STATUS = bytes.fromhex('04 15 f3 03 88 12 c2 0f 43 3c 00 00 80 75 0c 05')
STANDARD = bytes.fromhex('04 f0 07 00 00 71 c6 00 20 24 07 03 01 7d 0c 05')


class WriteTimeout(Exception):
    pass


class Port:
    def __init__(self):
        self.rx = bytearray()
        self.tx = []
        self.timeout = 0.15
        self.closed = False
        self.config = CONFIG

    def write(self, data):
        self.tx.append(data)
        if data == b'\x02VS\0\0\0\0\x03':
            self.rx.extend(VERSION)
        elif data == b'\x02?\x03':
            self.rx.extend(self.config)
        return len(data)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        data = bytes(self.rx[:size])
        del self.rx[:size]
        return data

    def close(self):
        self.closed = True

    def open(self):
        self.closed = False


class TestDPC20(unittest.TestCase):
    def setUp(self):
        self.port = Port()
        serial = patch.object(dpc20, 'serial')
        self.serial = serial.start()
        self.addCleanup(serial.stop)
        self.serial.Serial.return_value = self.port
        self.serial.SerialTimeoutException = WriteTimeout

    def connect(self):
        adapter = driver.make_driver('dpc20:/dev/ttyACM0', bitrate=1000000)
        self.addCleanup(adapter.close)
        return adapter

    def wait_for(self, condition):
        deadline = time.monotonic() + 5
        while not condition():
            self.assertLess(time.monotonic(), deadline)
            time.sleep(0.001)

    def stall_writes(self):
        """Block the next write until the returned event is set."""
        entered, release = threading.Event(), threading.Event()
        write = self.port.write

        def stalled_write(data):
            entered.set()
            release.wait(5)
            return write(data)

        self.port.write = stalled_write
        self.addCleanup(release.set)
        return entered, release

    def test_open_and_transmit(self):
        adapter = self.connect()
        self.assertEqual(self.serial.Serial.call_args[0], ('/dev/ttyACM0', 115200))
        self.assertTrue(self.port.dtr)
        self.assertFalse(self.port.rts)
        self.assertFalse(self.port.closed)
        query = b'\x02?\x03'
        version = b'\x02VS\0\0\0\0\x03'
        setup = bytes.fromhex('02 53 00 01 54 03 03')
        self.assertEqual(self.port.tx, [b':A:A:A', b'\x02XX\x03', version, setup] +
                         [query]*4 + [version, query, setup, query])
        events = []
        adapter.add_io_hook(lambda direction, frame: events.append((direction, frame.id)))
        adapter.send(0x100195fd, b'\xc0', extended=True)
        adapter.send(0x7f0, b'IF\0')
        adapter.close()  # sends the queued frames
        self.assertEqual(self.port.tx[-2:], [bytes.fromhex('02 42 fd 95 01 10 c0 a5 06 03'),
                                             bytes.fromhex('02 41 f0 07 49 46 00 c7 06 03')])
        self.assertEqual(events, [('tx', 0x100195fd), ('tx', 0x7f0)])
        self.assertTrue(self.port.closed)

    def test_startup_with_streaming_servo(self):
        # First 64 bytes received after S on an MD950, node 21. The last
        # CAN record straddles the setup and configuration read windows.
        burst = bytes.fromhex('0415f303887b270fe6ba000090740c050415f3038800000070030805'
                              '0415f303887b270fe6ba000091750c050415f3038800000071040805'
                              '0415f303887dd10f')
        remainder = dpc20._packet(bytes.fromhex('15f303887dd10fe6ba000092'), 4)[8:]
        write = self.port.write
        partial = False

        def streaming_write(data):
            nonlocal partial
            if partial:
                self.port.rx.extend(remainder)
                partial = False
            if data.startswith(b'\x02S'):
                self.port.rx.extend(burst)
                partial = True
            elif data in (dpc20.VERSION_QUERY, dpc20.CONFIG_QUERY):
                self.port.rx.extend(STATUS * 80)
                write(data)
                self.port.rx.extend(STANDARD)
                return len(data)
            return write(data)

        self.port.write = streaming_write
        adapter = self.connect()
        self.assertIsNone(adapter.receive(0))  # no replay of startup traffic
        self.port.rx.extend(STATUS)
        self.assertEqual(adapter.receive(0).id, 0x0803f315)

    def test_startup_requires_control_reply(self):
        for reply in (STATUS, STATUS + VERSION + CONFIG, CONFIG + CONFIG,
                      STATUS + CONFIG[:-3] + b'\x00\x07\x07', dpc20._packet(b'SET', 6)):
            with self.subTest(reply=reply):
                self.port.config = reply
                with self.assertRaises(driver.DriverError):
                    self.connect()
                self.assertTrue(self.port.closed)

    def test_startup_mid_report(self):
        # The read before the version query ends partway through a report.
        write = self.port.write

        def streaming_write(data):
            if data == b'\x02XX\x03':
                self.port.rx.extend(STATUS[:7])
            elif data == dpc20.VERSION_QUERY and len(self.port.tx) == 2:
                self.port.rx.extend(STATUS[7:] + STANDARD)
            return write(data)

        self.port.write = streaming_write
        self.assertIsNone(self.connect().receive(0))

    def test_retry_split_version_in_payload(self):
        report = dpc20._packet(STATUS[1:5] + VERSION + b'\x00', 4)
        write = self.port.write

        def streaming_write(data):
            if data == b'\x02XX\x03' and data not in self.port.tx:
                self.port.rx.extend(report[:5])
            elif data == dpc20.VERSION_QUERY and data not in self.port.tx:
                self.port.rx.extend(report[5:])
            return write(data)

        self.port.write = streaming_write
        adapter = self.connect()
        self.assertEqual(self.port.tx.count(b':A:A:A'), 2)
        self.assertIsNone(adapter.receive(0))

    def test_retry_missing_reply_once(self):
        write = self.port.write

        def missing_version(data):
            if data == dpc20.VERSION_QUERY and data not in self.port.tx:
                self.port.tx.append(data)
                return len(data)
            return write(data)

        self.port.write = missing_version
        self.port.config = CONFIG + CONFIG
        with self.assertRaisesRegex(driver.DriverError, 'Unexpected DPC-20 reply'):
            self.connect()
        self.assertEqual(self.port.tx.count(b':A:A:A'), 2)
        self.assertTrue(self.port.closed)

    def test_no_retry_on_serial_error(self):
        self.serial.Serial.side_effect = OSError('unavailable')
        with self.assertRaises(OSError):
            self.connect()
        self.serial.Serial.assert_called_once()
        self.serial.Serial.side_effect = None
        for method in ('read', 'write', 'open'):
            with self.subTest(method=method), patch.object(self.port, method, side_effect=OSError('unplugged')) as io:
                with self.assertRaises(OSError):
                    self.connect()
                io.assert_called_once()
        with patch.object(self.port, 'write', return_value=0) as write:
            with self.assertRaisesRegex(driver.DriverError, 'Short DPC-20 write'):
                self.connect()
            write.assert_called_once()

    def test_startup_ignores_stale_version(self):
        write = self.port.write

        def stale_write(data):
            if data == dpc20.VERSION_QUERY and len(self.port.tx) > 2:
                self.port.tx.append(data)  # no reply
                return len(data)
            count = write(data)
            if data == dpc20.CONFIG_QUERY and self.port.tx.count(data) == 4:
                self.port.rx.extend(VERSION)
            return count

        self.port.write = stale_write
        with self.assertRaises(driver.DriverError):
            self.connect()

    def test_startup_short_report_before_version(self):
        write = self.port.write

        def streaming_write(data):
            if data == dpc20.VERSION_QUERY and data in self.port.tx:
                self.port.rx.extend(dpc20._packet(STATUS[1:6], 4))
            return write(data)

        self.port.write = streaming_write
        self.assertIsNone(self.connect().receive(0))

    def test_version_followed_by_telemetry(self):
        # With the version prefix, the second report also matches a CAN trailer.
        reports = [dpc20._packet(bytes.fromhex('00 00 00 00 56 07 05 00 00'), 4),
                   bytes.fromhex('0480000000d607050000620905')]
        write = self.port.write

        def streaming_write(data):
            count = write(data)
            if data == dpc20.VERSION_QUERY:
                self.port.rx.extend(reports.pop(0))
            return count

        self.port.write = streaming_write
        self.assertIsNone(self.connect().receive(0))

    def test_ambiguous_version(self):
        # Both VERSION + partial CAN and CAN + VERSION fit until the next read.
        report = dpc20._packet(bytes.fromhex('80 00 00 00 d6 07 05') + VERSION, 4)
        prefix = VERSION + report[:-3]
        self.assertEqual(dpc20._packet_size(prefix, expected=VERSION), 0)
        self.assertEqual(dpc20._packet_size(prefix + STATUS, expected=VERSION), 11)
        self.assertEqual(dpc20._packet_size(VERSION + report, expected=VERSION), len(VERSION))

        adapter = self.connect()
        with patch.object(adapter, '_read_window', side_effect=[prefix, report[-3:]]) as read:
            adapter._exchange(dpc20.VERSION_QUERY, VERSION)
        self.assertEqual(read.call_count, 2)
        self.assertEqual(adapter._pending, report)

    def test_random_version_telemetry(self):
        rng = random.Random(20)
        write = self.port.write

        def streaming_write(data):
            self.port.rx.extend(remainder)
            remainder.clear()
            count = write(data)
            if data == dpc20.VERSION_QUERY:
                self.port.rx.extend(stream[:cut])
                remainder.extend(stream[cut:])
            return count

        self.port.write = streaming_write
        remainder = bytearray()
        with patch.object(dpc20.time, 'sleep', lambda delay: None):
            for _ in range(100):
                header = rng.randrange(0x80, 0xa0).to_bytes(4, 'little')
                payload = bytes(rng.randrange(256) for _ in range(rng.randrange(6)))
                # Make a false trailer across the reply and the first report.
                trailer = dpc20._packet(VERSION[1:] + b'\x04' + header + payload, 4)[-3:]
                report = dpc20._packet(header + payload + trailer, 4)
                stream = report + rng.choice([b'', STANDARD, STATUS])
                for cut in (len(stream), rng.randrange(1, len(stream))):
                    with self.subTest(stream=stream.hex(), cut=cut):
                        adapter = self.connect()
                        adapter.close()

    def test_startup_pending_report_before_version(self):
        write = self.port.write

        def streaming_write(data):
            count = write(data)
            if data == dpc20.CONFIG_QUERY and self.port.tx.count(data) == 4:
                self.port.rx.extend(dpc20._packet(STATUS[1:9], 4))
            return count

        self.port.write = streaming_write
        self.assertIsNone(self.connect().receive(0))

    def test_unexpected_version_after_final_config(self):
        write = self.port.write

        def extra_version(data):
            count = write(data)
            if data == dpc20.CONFIG_QUERY and self.port.tx.count(data) % 6 == 0:
                self.port.rx.extend(VERSION)
            return count

        self.port.write = extra_version
        with self.assertRaisesRegex(driver.DriverError, 'Unexpected DPC-20 reply'):
            self.connect()
        self.assertEqual(self.port.tx.count(dpc20.CONFIG_QUERY), 12)
        self.assertTrue(self.port.closed)

    def connect_with_pending(self, pending):
        write = self.port.write

        def streaming_write(data):
            count = write(data)
            if data == dpc20.CONFIG_QUERY and self.port.tx.count(data) == 6:
                self.port.rx.extend(pending)
            return count

        self.port.write = streaming_write
        return self.connect()

    def test_startup_report_split_after_setup(self):
        adapter = self.connect_with_pending(STATUS[:9])
        self.port.rx.extend(STATUS[9:] + STANDARD)
        self.assertEqual(adapter.receive(0.1).id, 0x7f0)
        self.assertIsNone(adapter.receive(0.01))

    def test_truncated_startup_report(self):
        adapter = self.connect_with_pending(STATUS[:9])
        self.assertIsNone(adapter.receive(0.01))
        self.port.rx.extend(STANDARD)
        self.assertEqual(adapter.receive(0).id, 0x7f0)

    def test_startup_report_containing_record(self):
        # Data which is itself a valid record, split from its start by setup.
        report = dpc20._packet(STATUS[1:5] + dpc20._packet(bytes([1, 0, 0, 0]), 4), 4)
        with patch.object(dpc20, 'time') as clock:
            clock.monotonic.return_value = 1
            adapter = self.connect_with_pending(report[:5])
            self.assertIsNone(adapter.receive(0))
        self.port.rx.extend(report[5:])
        self.assertIsNone(adapter.receive(0.02))
        self.port.rx.extend(STATUS)
        self.assertEqual(adapter.receive(0).id, 0x0803f315)

    def test_pace_usb_writes(self):
        adapter = self.connect()
        times = []
        write = self.port.write

        def timed_write(data):
            times.append(time.monotonic())
            return write(data)

        self.port.write = timed_write
        for _ in range(38):
            adapter.send(0x1e3015ff, bytes(8), extended=True)
        adapter.close()
        self.assertEqual(len(times), 38)
        for a, b in zip(times, times[1:]):
            self.assertGreaterEqual(b - a, 0.0029)

    def test_tx_queue_full(self):
        adapter = self.connect()
        entered, release = self.stall_writes()
        adapter.send(1, b'')
        self.assertTrue(entered.wait(5))
        for _ in range(dpc20.TX_QUEUE_SIZE):
            adapter.send(2, b'')
        with self.assertRaises(dpc20.TxQueueFullError):
            adapter.send(3, b'')

    def test_write_timeout(self):
        adapter = self.connect()
        entered, release = self.stall_writes()
        stalled_write = self.port.write

        def timeout_write(data):
            stalled_write(data)
            self.port.write = lambda data: self.port.tx.append(data) or len(data)
            raise WriteTimeout()

        self.port.write = timeout_write
        adapter.send(1, b'')
        self.assertTrue(entered.wait(5))
        adapter.send(2, b'')
        with self.assertLogs(dpc20.logger, level='WARNING'):
            release.set()
            self.wait_for(adapter._tx_queue.empty)
            time.sleep(0.01)
        adapter.send(3, b'')  # still running, without the stale frame
        adapter.close()
        self.assertEqual([data[2] for data in self.port.tx[-2:]], [1, 3])

    def test_close_full_queue_on_write_timeout(self):
        adapter = self.connect()
        entered, release = self.stall_writes()
        stalled_write = self.port.write

        def timeout_write(data):
            stalled_write(data)
            raise WriteTimeout()

        self.port.write = timeout_write
        adapter.send(1, b'')
        self.assertTrue(entered.wait(5))
        for _ in range(dpc20.TX_QUEUE_SIZE):
            adapter.send(2, b'')

        put = adapter._tx_queue.put

        def put_without_wait(item, block=True, timeout=None):
            try:
                put(item, block=False)
            finally:
                release.set()

        with patch.object(adapter._tx_queue, 'put', put_without_wait), self.assertLogs(dpc20.logger, level='WARNING'):
            adapter.close()
        self.assertFalse(adapter._tx_thread.is_alive())

    def test_write_failure(self):
        adapter = self.connect()

        def failed_write(data):
            raise OSError('unplugged')

        self.port.write = failed_write
        with self.assertLogs(dpc20.logger, level='ERROR'):
            adapter.send(1, b'')
            self.wait_for(lambda: not adapter._tx_thread.is_alive())
        with self.assertRaises(OSError):
            adapter.send(1, b'')
        with self.assertRaises(OSError):
            adapter.receive(0)

    def test_write_failure_during_receive(self):
        adapter = self.connect()
        entered, release = self.stall_writes()
        stalled_write = self.port.write

        def failed_write(data):
            stalled_write(data)
            raise OSError('unplugged')

        self.port.write = failed_write
        adapter.send(1, b'')
        self.assertTrue(entered.wait(5))
        with self.assertLogs(dpc20.logger, level='ERROR'), self.assertRaises(OSError):
            threading.Timer(0.05, release.set).start()
            adapter.receive()

    def test_send_after_close(self):
        adapter = self.connect()
        adapter.close()
        with self.assertRaises(driver.DriverError):
            adapter.send(1, b'')

    def test_send_during_close(self):
        adapter = self.connect()
        entered, release = self.stall_writes()
        adapter.send(1, b'')
        self.assertTrue(entered.wait(5))
        closing = threading.Thread(target=adapter.close)
        closing.start()
        try:
            self.wait_for(lambda: not adapter._tx_queue.empty())  # shutdown sentinel
            with self.assertRaises(driver.DriverError):
                adapter.send(2, b'')
        finally:
            release.set()
            closing.join(5)
        self.assertTrue(adapter._tx_queue.empty())

    def test_reject_invalid_configuration(self):
        with self.assertRaises(driver.DriverError):
            driver.make_driver('dpc20:COM3', bitrate=12345)
        self.serial.Serial.assert_not_called()
        self.port.config = VERSION  # out-of-order version reply
        with self.assertRaises(driver.DriverError):
            self.connect()
        self.assertTrue(self.port.closed)

    def test_fragmented_and_batched_reads(self):
        adapter = self.connect()
        events = []
        adapter.add_io_hook(lambda direction, frame: events.append((direction, frame.id)))
        for byte in STATUS[:-1]:
            self.port.rx.append(byte)
            self.assertIsNone(adapter.receive(0))
        self.port.rx.extend(STATUS[-1:] + STANDARD)
        a = adapter.receive(0)
        b = adapter.receive(0)
        self.assertEqual((a.id, a.extended, a.data), (0x0803f315, True, STATUS[5:13]))
        self.assertEqual((b.id, b.extended, b.data), (0x7f0, False, STANDARD[5:13]))
        self.assertEqual(events, [('rx', 0x0803f315), ('rx', 0x7f0)])
        self.assertIsNone(adapter.receive(0.01))

    def test_arrival_during_idle_check(self):
        adapter = self.connect()
        with patch.object(dpc20, 'time') as clock:
            clock.monotonic.return_value = 1
            self.port.rx.extend(STATUS[:8])
            self.assertIsNone(adapter.receive(0))

            def delayed_waiting(port):
                waiting = len(port.rx)
                port.rx.extend(STATUS[8:])
                clock.monotonic.return_value = 1.006
                return waiting

            with patch.object(Port, 'in_waiting', property(delayed_waiting)):
                self.assertIsNone(adapter.receive(0))
            self.assertEqual(adapter.receive(0).id, 0x0803f315)

    def test_resync(self):
        adapter = self.connect()
        bad = bytearray(STATUS)
        bad[-3] ^= 1
        self.port.rx.extend(b'\x00\x01' + bad + CONFIG + STATUS)
        with self.assertLogs(dpc20.logger, level='WARNING'):
            self.assertEqual(adapter.receive(0).id, 0x0803f315)
        self.assertIsNone(adapter.receive(0))

    def test_idle_after_bad_checksum(self):
        adapter = self.connect()
        bad = bytearray(STATUS)
        bad[-3] ^= 1
        with patch.object(dpc20, 'time') as clock:
            clock.monotonic.return_value = 1
            self.port.rx.extend(bad)
            self.assertIsNone(adapter.receive(0))
            self.assertFalse(adapter._pending)
            clock.monotonic.return_value = 1.01
            self.assertIsNone(adapter.receive(0))
            self.port.rx.extend(STANDARD)
            self.assertEqual(adapter.receive(0).id, 0x7f0)

    def test_resync_embedded_record(self):
        adapter = self.connect()
        embedded = dpc20._packet(bytes([1, 0, 0, 0]), 4)
        bad = bytearray(dpc20._packet(STATUS[1:5] + embedded, 4))
        bad[-3] ^= 1
        self.port.rx.extend(bad + STATUS + STANDARD[:-1])
        self.assertIsNone(adapter.receive(0))
        self.port.rx.extend(STANDARD[-1:])
        self.assertEqual(adapter.receive(0).id, 0x0803f315)
        self.assertEqual(adapter.receive(0).id, 0x7f0)
        self.assertIsNone(adapter.receive(0))

    def test_resync_bad_confirmation(self):
        adapter = self.connect()
        bad = bytearray(STANDARD)
        bad[-3] ^= 1
        with patch.object(dpc20, 'time') as clock:
            clock.monotonic.return_value = 1
            self.port.rx.extend(b'\x00' + STATUS + bad + STANDARD)
            self.assertIsNone(adapter.receive(0))
            self.assertEqual(adapter._pending, STANDARD)
            clock.monotonic.return_value = 1.01
            self.assertIsNone(adapter.receive(0))
            self.assertFalse(adapter._pending)
            self.port.rx.extend(STATUS)
            self.assertEqual(adapter.receive(0).id, 0x0803f315)

    def test_payload_imitates_trailer(self):
        adapter = self.connect()
        for data in (bytes.fromhex('93 04 05 11 22 33 44 c0'), bytes.fromhex('93 04 05 04 22 33 44 c0')):
            report = dpc20._packet(STATUS[1:5] + data, 4)
            for split in range(1, len(report)):
                for following in (b'', STATUS[:6], STATUS):
                    with self.subTest(data=data, split=split, following=following):
                        adapter._pending.clear()
                        self.port.rx.extend(report[:split])
                        self.assertIsNone(adapter.receive(0))
                        self.port.rx.extend(report[split:] + following)
                        self.assertEqual(adapter.receive(0).data, data)

    def test_short_frame_with_longer_match(self):
        adapter = self.connect()
        short = dpc20._packet(STATUS[1:5], 4)
        # The second record's data imitates a 12 byte trailer for the first.
        checksum = sum(short[1:] + STATUS[:5]) & 255
        second = dpc20._packet(STATUS[1:5] + bytes([checksum, 12, 5, 0]), 4)
        self.assertEqual(dpc20._matches(short + second), [8, 16])
        records = short + second
        for split in range(17, len(records) + 1):
            with self.subTest(split=split):
                self.port.rx.extend(records[:split])
                # The zero after the long match rules out that split.
                self.assertEqual(adapter.receive(0).data, b'')
                self.port.rx.extend(records[split:])
                self.assertEqual(adapter.receive(0.1).data, second[5:9])
        # With no continuation, the same prefix is a complete long frame.
        self.port.rx.extend(records[:16])
        self.assertIsNone(adapter.receive(0))
        self.assertEqual(adapter.receive(0.1).data, records[5:13])

    def test_false_record_spanning_two_frames(self):
        adapter = self.connect()
        # The apparent empty frame is followed by a valid-looking 0x072.
        data = bytes.fromhex('01 04 05 04 72 00 00 00')
        first = dpc20._packet(bytes.fromhex('01 00 00 00') + data, 4)
        second = dpc20._packet(bytes.fromhex('07 05 00 00'), 4)
        self.port.rx.extend(first + second[:3])
        self.assertIsNone(adapter.receive(0))
        self.port.rx.extend(second[3:])
        a = adapter.receive(0)
        b = adapter.receive(0.1)
        self.assertEqual((a.id, a.data, b.id, b.data), (1, data, 0x507, b''))
        self.assertIsNone(adapter.receive(0))

    def test_long_ambiguous_run(self):
        adapter = self.connect()
        short = dpc20._packet(bytes([1, 0, 0, 0]), 4)
        # Both a+b and b+a are valid records, as is short+a.
        a = bytes.fromhex('04 00 00 00 00 0f 0c 05')
        b = bytes.fromhex('04 6b 00 00 00 8f 0c 05')
        run = short + a + (b + a) * 32
        self.assertEqual(dpc20._packet_size(run), 0)
        self.assertEqual(dpc20._packet_size(run, idle=True), 16)
        self.assertEqual(dpc20._packet_size(run + b, idle=True), 8)
        self.assertEqual(dpc20._packet_size(run + VERSION, expected=VERSION), 16)

        self.port.rx.extend(short + a + (b + a) * (2 * dpc20.RX_LIMIT // 16))
        with self.assertLogs(dpc20.logger, level='WARNING'):
            self.assertIsNone(adapter.receive(0))
            self.assertIsNone(adapter.receive(0))
        self.assertFalse(adapter._pending)
        self.assertIsNone(adapter.receive(0.01))
        self.port.rx.extend(STATUS)
        self.assertEqual(adapter.receive(0).id, 0x0803f315)

    def test_random_streams(self):
        adapter = self.connect()
        rng = random.Random(20)

        def random_bytes(n):
            return bytes(rng.randrange(256) for _ in range(n))

        for _ in range(200):
            stream = bytearray()
            expected = []
            for _ in range(20):
                extended = rng.choice([False, True])
                can_id = rng.randrange(1 << (29 if extended else 11))
                header = (can_id | (extended << 31)).to_bytes(4, 'little')
                kind = rng.randrange(4)
                if kind == 0:
                    data = dpc20._packet(rng.randrange(2048).to_bytes(4, 'little'), 4)
                elif kind == 1:
                    data = dpc20._packet(header, 4)[-3:] + b'\x04' + rng.randrange(2048).to_bytes(4, 'little')
                elif kind == 2:
                    prefix = random_bytes(rng.randrange(6))
                    data = prefix + dpc20._packet(header + prefix, 4)[-3:] + random_bytes(5 - len(prefix))
                else:
                    data = random_bytes(rng.randrange(9))
                stream.extend(dpc20._packet(header + data, 4))
                expected.append((can_id, extended, data))

            actual = []
            while stream:
                size = rng.randint(1, 32)
                adapter._pending.extend(stream[:size])
                del stream[:size]
                while True:
                    frame = adapter._next_frame(idle=not stream)
                    if frame is None:
                        break
                    actual.append((frame.id, frame.extended, frame.data))
            self.assertEqual(actual, expected)
            self.assertFalse(adapter._pending)

    def test_receive_keeps_serial_timeout(self):
        adapter = self.connect()
        timeout = self.port.timeout
        self.assertIsNone(adapter.receive(0.01))
        self.assertEqual(self.port.timeout, timeout)
        self.port.rx.extend(dpc20._packet(STATUS[1:5], 4))
        self.assertEqual(adapter.receive(0.1).data, b'')
        self.assertEqual(self.port.timeout, timeout)

    def test_short_frames(self):
        adapter = self.connect()
        short = dpc20._packet(STATUS[1:5] + b'\x01', 4)
        self.port.rx.extend(short)
        self.assertEqual(adapter.receive(0.1).data, b'\x01')  # quiet line
        self.port.rx.extend(short + STATUS)
        self.assertEqual(adapter.receive(0).data, b'\x01')
        self.assertEqual(adapter.receive(0).data, STATUS[5:13])
        self.port.rx.extend(short + bytes(8))  # followed by noise
        self.assertEqual(adapter.receive(0).data, b'\x01')

    def test_resync_short_frame_on_quiet_bus(self):
        adapter = self.connect()
        short = dpc20._packet(STATUS[1:5], 4)
        self.port.rx.extend(STATUS[:5] + short)
        self.assertIsNone(adapter.receive(0.01))
        self.assertFalse(adapter._pending)
        self.port.rx.extend(STANDARD)
        self.assertEqual(adapter.receive(0).id, 0x7f0)

    def test_reject_invalid_frames(self):
        adapter = self.connect()
        for frame in (driver.CANFrame(2048, b'', False), driver.CANFrame(1 << 29, b'', True),
                      driver.CANFrame(10, bytes(9), True), driver.CANFrame(1, b'', True, canfd=True)):
            with self.assertRaises(driver.DriverError):
                adapter.send_frame(frame)


if __name__ == '__main__':
    unittest.main()
