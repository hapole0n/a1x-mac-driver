import subprocess
import sys

import can.interfaces.pcan
import can.interfaces.slcan
import pytest

from a1x.transport import CanTransport, Frame, ReadOnlyError, TransportError, fd_timing, open_transport, pad


def test_bit_rates_and_sample_points():
    t = fd_timing()
    assert (t.nom_bitrate, t.data_bitrate) == (1_000_000, 5_000_000)
    assert (t.nom_sample_point, t.data_sample_point) == (87.5, 87.5)


@pytest.mark.parametrize(("size", "wire"), [(1, 1), (8, 8), (10, 12), (48, 48), (60, 64), (64, 64)])
def test_padding(size, wire):
    data = bytes(range(1, size + 1))
    assert pad(data) == data + bytes(wire - size)


def test_too_long():
    with pytest.raises(TransportError):
        pad(bytes(65))


def test_read_only_until_somebody_changes_it():
    a, b = open_transport("virtual:t1"), open_transport("virtual:t1")
    with pytest.raises(ReadOnlyError):
        a.send(Frame(0x050, bytes(60)))
    assert b.receive() is None
    a.read_only = False
    a.send(Frame(0x050, bytes([1] * 60)))
    a.send(Frame(0x053, b"\x01", fd=False))
    assert b.receive() == Frame(0x050, bytes([1] * 60 + [0] * 4), True)
    assert b.receive() == Frame(0x053, b"\x01", False)
    assert a.receive() is None
    a.close()
    b.close()


def test_discard_uses_the_way_of_each_adapter():
    """Without hardware: which calls of python-can are made. What the adapters then do is not tested."""
    calls = []

    class Pcan(can.interfaces.pcan.PcanBus):
        answer = True

        def __init__(self):
            pass

        def reset(self):
            calls.append("reset")
            return self.answer

        def __del__(self):
            pass

    class Slcan(can.interfaces.slcan.slcanBus):
        def __init__(self):
            pass

        def _write(self, string):
            calls.append(string)

        def __del__(self):
            pass

    pcan = Pcan()
    assert CanTransport(pcan, "pcan:x").discard() and calls == ["reset"]
    pcan.answer = False
    with pytest.raises(TransportError, match="did not clear"):
        CanTransport(pcan, "pcan:x").discard()
    calls.clear()
    assert CanTransport(Slcan(), "slcan:x").discard() and calls == ["C", "O"]
    assert not CanTransport(object(), "socketcan:can0").discard()  # python-can has nothing for it


def test_no_backend_is_loaded_before_it_is_needed():
    """python-can prints a warning when the slcan backend is loaded without pyserial."""
    code = "import sys, a1x.cli; print([m for m in sys.modules if m.startswith('can.interfaces.')])"
    assert subprocess.run([sys.executable, "-c", code], capture_output=True, text=True).stdout.strip() == "[]"


def test_gs_usb_is_refused_with_the_reason():
    with pytest.raises(TransportError, match="CAN FD"):
        open_transport("gs_usb:0")


@pytest.mark.parametrize("spec", ["", "pcan", "usb:1"])
def test_unknown_bus(spec):
    with pytest.raises(TransportError, match="unknown bus"):
        open_transport(spec)


def test_missing_adapter_is_a_clear_error():
    with pytest.raises(TransportError, match="cannot open"):
        open_transport("slcan:/dev/there-is-nothing")
