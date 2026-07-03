import pytest
from ins_d_qpvt.parser import QpvtSample
from ins_d_qpvt.tum import is_valid, tum_line


def sample(**kw):
    base = dict(q0=0.1, q1=0.2, q2=0.3, q3=0.9,
                lat=41.65, lon=123.41, alt=68.0, ms_gps=1000)
    base.update(kw)
    return QpvtSample(**base)


def test_is_valid_accepts_normal():
    assert is_valid(sample()) is True


@pytest.mark.parametrize("kw", [
    dict(lat=91.0), dict(lat=-90.1), dict(lon=181.0), dict(lon=-180.1),
    dict(alt=10000.0), dict(alt=-10001.0), dict(ms_gps=0),
])
def test_is_valid_rejects_out_of_range(kw):
    assert is_valid(sample(**kw)) is False


def test_tum_line_origin_is_zero_position():
    o = sample(lat=41.65, lon=123.41, alt=68.0, ms_gps=2000)
    line = tum_line(o, o)                    # 原点自身 -> ENU (0,0,0)
    parts = line.split()
    assert len(parts) == 8
    t, e, n, u, qx, qy, qz, qw = map(float, parts)
    assert t == pytest.approx(2.0)           # ms_gps/1000
    assert e == pytest.approx(0.0, abs=1e-6)
    assert n == pytest.approx(0.0, abs=1e-6)
    assert u == pytest.approx(0.0, abs=1e-6)


def test_tum_line_quaternion_passthrough_q0_to_qw():
    o = sample()
    s = sample(q0=0.5976, q1=-0.0111, q2=0.0002, q3=-0.8017)
    qx, qy, qz, qw = map(float, tum_line(s, o).split()[4:8])
    assert (qx, qy, qz, qw) == pytest.approx((0.5976, -0.0111, 0.0002, -0.8017))


def test_tum_line_east_positive_for_east_offset():
    o = sample(lat=41.65, lon=123.41, alt=68.0)
    s = sample(lat=41.65, lon=123.42, alt=68.0)   # 经度增大 -> 向东
    e = float(tum_line(s, o).split()[1])
    assert e > 0
