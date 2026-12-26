import pytest

from a1x.transport import Frame, ReadOnlyError, TransportError, fd_timing, open_transport, pad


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
