DroneCAN v1 stack in Python  [a fork of UAVCAN v0.9]
==========================


Python implementation of the [DroneCAN v1 protocol stack](http://dronecan.github.io).

DroneCAN is a lightweight protocol designed for reliable communication in aerospace and robotic applications via CAN bus.

## Documentation

* [DroneCAN v1 website](http://dronecan.github.io)
* [Pydronecan documentation and tutorials](http://dronecan.github.io/Implementations/Pydronecan/)

## Installation

Compatible Python versions are 2.7 and 3.3 and newer.
If the library is used with Python 3, which is recommended, it does not require any additional dependencies.
If Python 2.7 is used, additional dependencies are needed - refer to `setup.py` for more info.

```bash
pip install dronecan
```

## Hitec DPC-20

Install `pyserial` and use the explicit `dpc20:` prefix for the Hitec binary
protocol. A bare serial port selects another driver. For example, to bridge
classic CAN to multicast bus 0 at 1 Mbit/s, run

```sh
dronecan_bridge.py dpc20:/dev/ttyACM0 mcast:0
```

The servo can already be streaming when the bridge starts. The driver
discards CAN reports during setup and checks the programmer's replies.
The bridge forwards frames in **both directions**, including actuator
commands. Use an isolated network and stop other bridges on the same bus.
The driver uses the DPC-20 v3.1 startup exchange at 115200 baud. It checks
the CAN bitrate and reply order before forwarding. The driver spaces serial
CAN writes at least 3 ms apart to pace bursts such as firmware file responses.
This limits host transmission to about 333 frames/s. Up to 64 frames are queued,
and the bridge drops frames while the queue is full. Reception runs independently
in the bridge. The driver does not control servo power. If replies arrive out
of order, reconnect the programmer's USB cable with the servo off and restart
the bridge.

## Development

### Automatic deployment to PyPI

In order to deploy to PyPI via CI, do this:

1. Update the version number in `version.py`, e.g. `1.0.0`, and commit before proceeding.
2. Create a new tag with the same version number, e.g. `git tag -a 1.0.0 -m "My release 1.0.0"`
3. Push to master.

### Code style

Please follow the existing coding styles.

## History

Much of the development of this tool is based upon original work by
Pavel Kirienko and others from the UAVCAN Development Team. See
https://github.com/UAVCAN/pyuavcan/tree/legacy-v0 for contributors.
