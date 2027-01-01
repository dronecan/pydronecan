#!/usr/bin/env python3
'''
bridge between two CAN interfaces
this can be used to bridge a hardware device with SLCAN to a SITL vcan0 environment
'''

import dronecan
import multiprocessing
import os
import queue
import time
import sys
import threading
from argparse import ArgumentParser
from functools import partial


class BridgeThread(object):
    def __init__(self, d, drivers, filter_nodeid, name, unwarned):
        self.d = d
        self.drivers = drivers
        self.unwarned = unwarned
        self.count = 0
        self.filter_nodeid = filter_nodeid
        if self.filter_nodeid:
            print("Filtering Node IDs: %s" % self.filter_nodeid)
        self.thd = threading.Thread(target=self.loop, name=name)
        self.thd.daemon = True
        self.thd.start()

    def loop(self):
        while True:
            frame = self.d.receive(timeout=0.1)
            if not frame:
                continue
            if self.filter_nodeid is not None:
                source_node_id = frame.id & 0x7F
                if source_node_id not in self.filter_nodeid:
                    continue
            self.count += 1
            for d in self.drivers:
                if d == self.d:
                    continue
                try:
                    d.send_frame(frame)
                except (dronecan.driver.common.DriverError, queue.Full) as ex:
                    _warn_drop(self.unwarned, d, ex)


def _warn_drop(unwarned, driver, ex):
    port = unwarned.pop(driver, None)
    if port is None:
        return
    if isinstance(ex, (dronecan.driver.common.TxQueueFullError, queue.Full)):
        reason = "transmit queue full"
    else:
        reason = str(ex) or type(ex).__name__
    print("Warning: %s dropped a frame (%s)" % (port, reason), file=sys.stderr)


def _check_workers(threads, drivers):
    # mcast and mavcan don't report the death of their IO process
    workers = [t.thd for t in threads] + [d.proc for d in drivers if hasattr(d, 'proc')]
    if not all(w.is_alive() for w in workers):
        print("Interface failed, exiting")
        sys.stdout.flush()
        # A normal exit can block on frames queued for a dead IO process.
        # Stop the other IO processes before bypassing daemon cleanup.
        for child in multiprocessing.active_children():
            if child.daemon:
                child.terminate()
        os._exit(1)


def main():
    # get command line arguments
    parser = ArgumentParser(description='CAN bridge - connect two CAN interfaces')
    parser.add_argument("--bitrate", default=1000000, type=int, help="CAN bit rate")
    parser.add_argument("ports", default=None, type=str, nargs='+', help="interfaces")
    parser.add_argument("--filter-nodeid", nargs='+', type=int, help="filter by node ID"
                        " (only forward messages from this node ID)")
    args = parser.parse_args()

    if len(args.ports) < 2:
        print("Must specify at least 2 ports to connect")
        sys.exit(1)

    drivers = []
    # All sources and asynchronous writers share one warning per destination.
    unwarned = {}
    warn = partial(_warn_drop, unwarned)

    for p in args.ports:
        try:
            d = dronecan.driver.make_driver(p, bitrate=args.bitrate, on_unsupported_canfd=warn)
            drivers.append(d)
            unwarned[d] = p
        except Exception as ex:
            print("Unable to connect to %s - %s" % (p, ex))
            sys.exit(1)
        print("Connected to %s" % p)

    threads = []
    for i in range(len(drivers)):
        d = drivers[i]
        threads.append(BridgeThread(d, drivers, args.filter_nodeid, "d%u" % i, unwarned))

    last_print = time.time()

    last_c = [0]*len(drivers)

    try:
        while True:
            time.sleep(1)
            _check_workers(threads, drivers)
            now = time.time()
            dt = now - last_print
            c = [t.count for t in threads]
            rates = []
            for i in range(len(drivers)):
                dcount = c[i] - last_c[i]
                rates.append("%.3f" % (dcount/dt))
            print("%s pkts/sec" % '/'.join(rates))
            last_print = now
            last_c = c[:]
    except KeyboardInterrupt:
        print("\nClosing")


if __name__ == '__main__':
    main()
