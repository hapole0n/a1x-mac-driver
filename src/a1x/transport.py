"""The way to the bus, through python-can. Every transport is read-only until sending is switched on."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import can
import can.interfaces.pcan
import can.interfaces.slcan
import can.interfaces.virtual

NOMINAL_BITRATE = 1_000_000
DATA_BITRATE = 5_000_000
SAMPLE_POINT = 87.5
FD_LENGTHS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


@dataclass(frozen=True)
class Frame:
    """One frame with an 11-bit identifier."""

    id: int
    data: bytes
    fd: bool = True


class TransportError(RuntimeError):
    """The adapter or the bus does not work."""


class ReadOnlyError(TransportError):
    """Something tried to send although sending is switched off."""


class Transport(Protocol):
    """What the driver needs from a bus."""

    name: str
    read_only: bool

    def send(self, frame: Frame) -> None:
        """Sends one frame or raises."""

    def receive(self) -> Frame | None:
        """The next frame that has arrived, None if there is none. Does not wait."""

    def discard(self) -> bool:
        """Throws away frames that wait in the adapter and have not left yet. False if this kind of bus cannot do it."""

    def close(self) -> None:
        """Lets go of the adapter."""


def pad(data: bytes) -> bytes:
    """CAN FD knows only certain lengths: 60 bytes travel as 64, 10 as 12. The rest is filled with zeros."""
    size = next((n for n in FD_LENGTHS if n >= len(data)), None)
    if size is None:
        raise TransportError(f"a CAN FD frame has at most 64 bytes, got {len(data)}")
    return bytes(data).ljust(size, b"\0")


def fd_timing(clock: int = 80_000_000) -> can.BitTimingFd:
    """1 Mbit/s and 5 Mbit/s, both sampled at 87.5 %, as the arm needs it."""
    return can.BitTimingFd.from_sample_point(clock, NOMINAL_BITRATE, SAMPLE_POINT, DATA_BITRATE, SAMPLE_POINT)


class CanTransport:
    """Any bus of python-can. `read_only` is True until somebody sets it to False on purpose."""

    def __init__(self, bus: can.BusABC, name: str) -> None:
        self.bus = bus
        self.name = name
        self.read_only = True

    def send(self, frame: Frame) -> None:
        """Sends one frame. Raises `ReadOnlyError` while the transport is read-only."""
        if self.read_only:
            raise ReadOnlyError(f"{self.name} is read-only, 0x{frame.id:03x} was not sent")
        data = pad(frame.data) if frame.fd else frame.data
        message = can.Message(
            arbitration_id=frame.id, data=data, is_extended_id=False, is_fd=frame.fd, bitrate_switch=frame.fd
        )
        try:
            self.bus.send(message, timeout=0.005)
        except (can.CanError, OSError, ValueError) as e:
            raise TransportError(f"{self.name}: {e}") from e

    def receive(self) -> Frame | None:
        """The next data frame with an 11-bit identifier, error frames are skipped."""
        while True:
            try:
                m = self.bus.recv(timeout=0.0)
            except (can.CanError, OSError) as e:
                raise TransportError(f"{self.name}: {e}") from e
            if m is None:
                return None
            if not (m.is_error_frame or m.is_remote_frame or m.is_extended_id):
                return Frame(m.arbitration_id, bytes(m.data), m.is_fd)

    def discard(self) -> bool:
        """Throws away frames that wait in the adapter. False if there is no way to do it, as with SocketCAN.

        With the cable out nobody confirms a frame: the last targets wait, and an adapter sends them when it is back.
        pcan: `CAN_Reset`, which clears both queues of the channel according to the header of the vendor. slcan: the
        channel is closed and opened again. Neither has been tried on macOS.
        """
        try:
            if isinstance(self.bus, can.interfaces.pcan.PcanBus):
                if not self.bus.reset():
                    raise TransportError(f"{self.name}: the adapter did not clear its queues")
                return True
            if isinstance(self.bus, can.interfaces.slcan.slcanBus):
                self.bus.close()
                self.bus.open()
                return True
            return isinstance(self.bus, can.interfaces.virtual.VirtualBus)  # has no queue for sending
        except (can.CanError, OSError) as e:
            raise TransportError(f"{self.name}: {e}") from e

    def close(self) -> None:
        """Shuts the bus down."""
        self.bus.shutdown()


HELP = """pcan:PCAN_USBBUS1     adapter compatible with PCAN-USB FD, on macOS with the PCBUSB library of MacCAN
slcan:/dev/tty.usbmodem1  serial adapter whose firmware knows CAN FD at 5 Mbit/s
socketcan:can0        Linux, the interface must already be up with fd on
virtual:name          bus inside this program, for tests
sim                   the simulated arm"""


def open_transport(spec: str) -> CanTransport:
    """Opens `kind:channel`. The kinds are in `HELP`; `sim` is opened by `a1x.session`."""
    kind, _, channel = spec.partition(":")
    if kind == "gs_usb":
        raise TransportError(
            "gs_usb cannot be used: the A1X sends CAN FD frames, the Python package gs_usb has only classic CAN"
        )
    if kind not in {"pcan", "slcan", "socketcan", "virtual"} or not channel:
        raise TransportError(f"unknown bus '{spec}'. Possible:\n{HELP}")
    try:
        if kind == "pcan":
            bus = can.Bus(interface="pcan", channel=channel, timing=fd_timing())
        elif kind == "slcan":
            bus = can.Bus(interface="slcan", channel=channel, timing=fd_timing())
        elif kind == "socketcan":
            bus = can.Bus(interface="socketcan", channel=channel, fd=True)
        else:
            bus = can.Bus(interface="virtual", channel=channel, protocol=can.CanProtocol.CAN_FD)
    except (can.CanError, OSError, ImportError, ValueError, NameError) as e:
        raise TransportError(f"cannot open {spec}: {e}") from e
    return CanTransport(bus, spec)
