import struct
import pytest
from ins_d_qpvt.parser import parse_qpvt, QpvtSample, QPVT_PAYLOAD_LEN


def make_payload(q_ints, lat_i, lon_i, alt_i, ms):
    """按 QPVT 偏移构造一个 94 字节 payload。"""
    p = bytearray(QPVT_PAYLOAD_LEN)
    for i, v in enumerate(q_ints):
        struct.pack_into("<h", p, i * 2, v)      # q0..q3 @ byte0-7, int16
    struct.pack_into("<i", p, 32, lat_i)          # Latitude @ byte32-35, int32
    struct.pack_into("<i", p, 36, lon_i)          # Longitude @ byte36-39, int32
    struct.pack_into("<i", p, 40, alt_i)          # Altitude @ byte40-43, int32
    struct.pack_into("<I", p, 78, ms)             # ms_gps @ byte78-81, uint32
    return bytes(p)


def test_parse_qpvt_known_frame0():
    # 来自黄金参考 bin 第0帧的真实整数值
    payload = make_payload([5976, -111, 2, -8017], 416539259, 1234168079, 6849, 482373440)
    s = parse_qpvt(payload)
    assert s is not None
    assert s.q0 == pytest.approx(0.5976)
    assert s.q1 == pytest.approx(-0.0111)
    assert s.q2 == pytest.approx(0.0002)
    assert s.q3 == pytest.approx(-0.8017)
    assert s.lat == pytest.approx(41.6539259)
    assert s.lon == pytest.approx(123.4168079)
    assert s.alt == pytest.approx(68.49)
    assert s.ms_gps == 482373440


def test_parse_qpvt_negative_altitude_and_signed_int32():
    payload = make_payload([0, 0, 0, 10000], -900000000, -1700000000, -12345, 1)
    s = parse_qpvt(payload)
    assert s.lat == pytest.approx(-90.0)
    assert s.lon == pytest.approx(-170.0)
    assert s.alt == pytest.approx(-123.45)
    assert s.q3 == pytest.approx(1.0)


def test_parse_qpvt_wrong_length_returns_none():
    assert parse_qpvt(b"\x00" * 93) is None
    assert parse_qpvt(b"\x00" * 95) is None
    assert parse_qpvt(b"") is None
