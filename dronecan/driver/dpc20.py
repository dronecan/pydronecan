# Distributed under the MIT license. See LICENSE.
"""Hitec DPC-20 USB serial adapter for classic CAN (DPC-20 firmware 3.1)."""

import logging
import os
import queue
import threading
import time

from .common import AbstractDriver, CANFrame, DriverError, TxQueueFullError

try:
    import serial
except ImportError:
    serial = None

logger = logging.getLogger(__name__)

# Index in the Hitec DPC-CAN protocol 'S' command.
BITRATES = (1000000, 800000, 750000, 500000, 400000, 250000, 200000, 150000, 125000)
VERSION_QUERY = b'\x02VS\x00\x00\x00\x00\x03'
CONFIG_QUERY = b'\x02?\x03'

# USB write completion does not signal CAN TX completion. Use the inter-frame
# gap from successful DPC-20 bench updates.
TX_GAP = 0.003
# Holds a 38-frame DroneCAN file response, and bounds the delay to about 0.2 s.
TX_QUEUE_SIZE = 64
# A record split between USB reads continues within this time.
RX_IDLE = 0.005
# Bound lookahead and buffering on a continuously ambiguous stream.
RX_LIMIT = 4096


class _ReplyError(DriverError):
    pass


def _packet(body, start=2):
    return bytes([start]) + body + bytes([sum(body) & 255, len(body), start + 1])


def _valid_start(buf):
    if not buf or buf[0] not in (4, 6):
        return False
    if buf[0] == 4 and len(buf) >= 5:
        can_id = int.from_bytes(buf[1:5], 'little')
        return can_id <= 0x7ff or 0x80000000 <= can_id <= 0x9fffffff
    return True


def _matches(buf):
    """Possible sizes of the record at the start of buf, shortest first."""
    # Neither CAN reports (04/05) nor adapter reports (06/07) escape
    # delimiters in the payload. Match the trailer length and checksum.
    if not _valid_start(buf):
        return []
    return [size + 4 for size in range(4 if buf[0] == 4 else 1, min(12, len(buf) - 4) + 1)
            if (buf[size + 3] == buf[0] + 1 and buf[size + 2] == size and
                buf[size + 1] == sum(buf[1:size + 1]) & 255)]


def _splits(buf, expected, stale):
    """Possible record sizes and the reply still required after each split."""
    # Only CAN reports may precede the reply. The version reply itself
    # starts with 04 and can also be the prefix of a CAN report.
    splits = []
    if expected is None or (buf and buf[0] == 4):
        splits = [(n, expected) for n in _matches(buf)]
    if expected and stale <= 0 and buf.startswith(expected):
        splits.append((len(expected), b''))
    return splits


def _fits(buf, split, idle, stale):
    """Can this split account for the rest of the stream?"""
    # Each trailer gives the preceding record's length, so no two paths
    # can reach the same offset. Visit at most one offset per byte.
    offsets = [split]
    while offsets:
        pos, reply = offsets.pop()
        tail = buf[pos:pos + 16]
        if reply == b'' and tail and tail[0] != 4:
            continue  # Only CAN reports may follow a setup reply.
        if not reply and (not tail or (not idle and len(tail) < 16 and _valid_start(tail))):
            return True
        if tail:
            offsets.extend((pos + n, remaining) for n, remaining in _splits(tail, reply, stale - pos))
    return False


def _packet_size(buf, idle=False, expected=None, stale=0):
    """Size of the first record, 0 if incomplete, or None if invalid.

    Set idle when no more data is arriving. During setup, expected is
    the requested reply, or empty once it has been received.
    """
    if not expected and not idle and len(buf) < 16 and _valid_start(buf):
        return 0  # The first record itself may still grow.
    splits = _splits(buf, expected, stale)
    if len(splits) > 1:
        splits = [split for split in splits if _fits(buf, split, idle, stale)]
        if len(splits) > 1:
            return 0
    return splits[0][0] if splits else None


class DPC20(AbstractDriver):
    """Use dpc20:/dev/ttyACM0 or dpc20:COM3."""

    def __init__(self, device, bitrate=1000000, baudrate=115200, **kwargs):
        super().__init__()
        if serial is None:
            raise DriverError('DPC-20 requires pyserial')
        if not device or bitrate not in BITRATES:
            raise DriverError('DPC-20 requires a serial port and a supported CAN bitrate')
        self._pending = bytearray()
        self._discarding = False
        self._resync = False
        self._startup = 0  # pending bytes received during setup
        self._tx_queue = queue.Queue(TX_QUEUE_SIZE)
        self._tx_lock = threading.Lock()
        self._closed = False
        self._tx_error = None
        self._tx_thread = threading.Thread(target=self._tx_loop, name='dpc20_writer', daemon=True)
        options = {'exclusive': True} if os.name == 'posix' else {}
        self._port = serial.Serial(device, baudrate, timeout=0.15, write_timeout=1, **options)
        try:
            speed = BITRATES.index(bitrate)
            try:
                self._initialize(speed)
            except _ReplyError:
                # A split CAN payload can look like the first version reply.
                self._pending.clear()
                self._initialize(speed)
            # Changing the serial timeout reconfigures the port during writes.
            self._port.timeout = RX_IDLE
        except BaseException:
            self.close()
            raise
        self._tx_thread.start()

    def _write(self, data):
        if self._port.write(data) != len(data):
            raise DriverError('Short DPC-20 write')

    def _read_window(self, timeout=0.15):
        # A busy adapter can fill a USB packet long before the setup delay
        # expires. Drain the entire window without extending it on traffic.
        deadline = time.monotonic() + timeout
        data = bytearray()
        while timeout > 0:
            self._port.timeout = timeout
            chunk = self._port.read(1024)
            if not chunk:
                break
            data.extend(chunk)
            timeout = deadline - time.monotonic()
        return data

    def _exchange(self, request, expected, timeout=0.15, resync=False):
        buf = self._pending
        buf.extend(self._port.read(self._port.in_waiting))
        stale = len(buf)  # a reply cannot start before the request
        self._write(request)
        buf.extend(self._read_window(timeout))
        if resync:
            # The preceding reads can end partway through a CAN report.
            del buf[:stale]
            stale = 0
            while buf and not _matches(buf) and not buf.startswith(expected):
                del buf[0]
        while buf:
            size = _packet_size(buf, expected=expected, stale=stale)
            if size == 0 and expected and len(buf) < RX_LIMIT:
                # Two splits still fit. Give a partial report time to finish.
                extra = self._read_window(RX_IDLE)
                if extra:
                    buf.extend(extra)
                    continue
                size = _packet_size(buf, idle=True, expected=expected, stale=stale)
            if size and size == len(expected) and buf.startswith(expected):
                expected = b''
            elif size is None or buf[0] != 4:
                raise _ReplyError('Unexpected DPC-20 reply to %r: %s' % (request, buf[:16].hex()))
            elif size == 0:
                break
            # Drop setup traffic but retain incomplete reports between reads.
            del buf[:size]
            stale -= size
        if expected:
            raise _ReplyError('Missing DPC-20 reply to %r (expected %s)' % (request, expected.hex()))

    def _initialize(self, speed):
        # The DPC-20 needs a close/reopen and a DTR transition to leave
        # the programmer interface. VS and ? do not use packet framing.
        port = self._port
        port.rts = False
        port.dtr = False
        self._read_window()
        self._write(b':A:A:A')
        self._read_window()
        port.close()
        time.sleep(0.15)
        port.open()
        port.dtr = True
        self._read_window()
        self._write(b'\x02XX\x03')
        self._read_window()

        version = b'\x04\x33\x1f'
        setup = _packet(bytes([ord('S'), speed, 1]))
        # Firmware 3.1 returns sample index zero even when asked for 87.5%.
        config = _packet(b'U' + bytes([speed, 0, 0, 0, 0, 0]), 6)
        self._exchange(VERSION_QUERY, version, 0.5, resync=True)
        self._exchange(setup, b'')
        # After a USB handover some adapters lag by up to four replies.
        # Check the change of response type, then restore CAN forwarding.
        for _ in range(4):
            self._exchange(CONFIG_QUERY, config)
        self._exchange(VERSION_QUERY, version, 0.5)
        self._exchange(CONFIG_QUERY, config)
        self._exchange(setup, b'')
        self._exchange(CONFIG_QUERY, config)
        if self._pending == version:
            # A CAN report with the same prefix must finish before idle.
            self._pending.extend(self._read_window(RX_IDLE))
            if not _matches(self._pending):
                raise _ReplyError('Unexpected DPC-20 reply after final configuration: %s' % version.hex())
        self._startup = len(self._pending)
        self._last_rx = time.monotonic()

    def send_frame(self, frame):
        if frame.canfd or len(frame.data) > 8:
            raise DriverError('DPC-20 supports classic CAN only')
        if not 0 <= frame.id <= (0x1fffffff if frame.extended else 0x7ff):
            raise DriverError('Invalid CAN ID')
        if frame.extended:
            header = b'B' + frame.id.to_bytes(4, 'little')
        else:
            header = b'A' + frame.id.to_bytes(2, 'little')
        packet = _packet(header + bytes(frame.data))
        with self._tx_lock:
            if self._closed or not self._tx_thread.is_alive():
                raise self._tx_error or DriverError('DPC-20 is closed')
            try:
                self._tx_queue.put_nowait(packet)
            except queue.Full:
                raise TxQueueFullError()
        self._tx_hook(frame)

    def _tx_loop(self):
        while True:
            packet = self._tx_queue.get()
            if packet is None:
                return
            try:
                self._write(packet)
            except serial.SerialTimeoutException:
                logger.warning('DPC-20 write timed out, dropping queued frames')
                if self._drop_queued():
                    return
            except Exception as ex:
                logger.error('DPC-20 write failed: %r', ex)
                self._tx_error = ex
                return
            time.sleep(TX_GAP)

    def _drop_queued(self):
        """Empty the transmit queue. Returns True if close() was waiting."""
        try:
            while self._tx_queue.get_nowait() is not None:
                pass
            return True
        except queue.Empty:
            return False

    def _consume(self, size):
        """Remove pending bytes. Returns False if they began during setup."""
        live = self._startup <= 0
        del self._pending[:size]
        self._startup = max(0, self._startup - size)
        return live

    def _confirm_size(self, size, idle):
        """During resync a payload can look like a record. Check the next boundary."""
        if size == len(self._pending):
            if idle:
                # Drop the unconfirmed record at the end of the burst.
                self._consume(size)
            return 0
        following = _packet_size(self._pending[size:], idle)
        return size if following else following

    def _next_frame(self, idle):
        buf = self._pending
        if self._discarding:
            buf.clear()
            self._discarding = not idle
        while buf:
            size = _packet_size(buf, idle)
            if size and self._resync:
                size = self._confirm_size(size, idle)
            if size == 0:
                if len(buf) > RX_LIMIT:
                    # A read boundary need not be a record boundary.
                    logger.warning('Dropping ambiguous DPC-20 stream until idle')
                    self._discarding = True
                    self._resync = True
                    self._consume(len(buf))
                break
            if size is None:
                # Bad checksum or truncated USB record. Search for the next one.
                self._resync = True
                self._consume(1)
                continue
            self._resync = False
            start = buf[0]
            body = bytes(buf[1:size - 3])
            if not self._consume(size):
                continue
            if start == 6:
                logger.warning('DPC-20 report: %r', body)
                continue
            can_id = int.from_bytes(body[:4], 'little')
            return CANFrame(can_id & 0x7fffffff, body[4:], bool(can_id & 0x80000000))
        if idle:
            # The next burst starts on a record boundary.
            self._resync = False
        return None

    def receive(self, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        port = self._port
        first_read = True
        idle = False
        while True:
            if self._tx_error is not None:
                raise self._tx_error
            frame = self._next_frame(idle)
            if frame is not None:
                self._rx_hook(frame)
                return frame
            now = time.monotonic()
            waiting = port.in_waiting
            if (not waiting and not idle and (self._pending or self._resync or self._discarding)
                    and now - self._last_rx >= RX_IDLE):
                idle = True
                continue
            if deadline is not None:
                wait = deadline - now
                if wait <= 0 and not (first_read and waiting):
                    return None
                if not waiting and wait < RX_IDLE:
                    # Less than one serial read timeout remains.
                    time.sleep(wait)
                    waiting = port.in_waiting
                    if not waiting:
                        continue
            data = port.read(min(waiting, RX_LIMIT) or 1)
            if data:
                first_read = False
                idle = False
                self._last_rx = time.monotonic()
                self._pending.extend(data)

    def close(self):
        with self._tx_lock:
            if self._closed:
                return
            self._closed = True
        if self._tx_thread.is_alive():
            # Send what is queued, unless the port has stalled.
            try:
                self._tx_queue.put(None, timeout=1)
            except queue.Full:
                self._drop_queued()
                self._tx_queue.put_nowait(None)
            self._tx_thread.join(1)
        self._port.close()
