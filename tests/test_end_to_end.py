import struct
from pathlib import Path
import pytest
from ins_d_qpvt.framing import FrameReader, HEADER, frame_checksum
from ins_d_qpvt.parser import parse_qpvt, QPVT_PAYLOAD_LEN

REPO = Path(__file__).resolve().parent.parent
BIN = REPO / "F2006610-2026-07-03-21-59-14.bin"
TXT = REPO / "F2006610-2026-07-03-21-59-14.txt"
BIN_HEADER_LEN = 128
N_FRAMES = 2205

# 黄金参考数据集包含设备真实 GPS 坐标,未纳入公开仓库(见 .gitignore)。
# 本地有这两个文件时跑零误差端到端验证;文件缺失(如公开仓库 clone)则自动跳过。
pytestmark = pytest.mark.skipif(
    not (BIN.exists() and TXT.exists()),
    reason="黄金参考 bin/txt 不在本地(未纳入公开仓库);跳过端到端验证",
)


def bin_payloads():
    """从 GUI bin(128字节头 + N×94)取出各帧纯 payload。"""
    data = BIN.read_bytes()
    body = data[BIN_HEADER_LEN:]
    return [body[i * QPVT_PAYLOAD_LEN:(i + 1) * QPVT_PAYLOAD_LEN]
            for i in range(len(body) // QPVT_PAYLOAD_LEN)]


def wrap_frame(payload, msg_id=0x58):
    n = len(payload)
    length = n + 6
    core = bytes([1, msg_id]) + struct.pack("<H", length) + payload
    return HEADER + core + struct.pack("<H", frame_checksum(core))


def txt_rows():
    """解析 GUI txt 数据表,返回 [(Lk0,Lk1,Lk2,Lk3,lat,lon,alt,ms_gps), ...]。"""
    lines = TXT.read_text(errors="ignore").splitlines()
    hi = next(i for i, l in enumerate(lines) if "Lk0" in l and "ms_gps" in l)
    rows = []
    for l in lines[hi + 1:]:
        parts = l.split()
        if len(parts) < 38:
            continue
        try:
            vals = [float(x) for x in parts]
        except ValueError:
            continue
        rows.append((vals[0], vals[1], vals[2], vals[3],
                     vals[17], vals[18], vals[19], vals[29]))
    return rows


def test_bin_has_expected_frame_count():
    assert len(bin_payloads()) == N_FRAMES


def test_framereader_roundtrips_all_bin_frames():
    """把每帧 payload 包成完整帧喂给 FrameReader,应无损解出全部。"""
    stream = b"".join(wrap_frame(p) for p in bin_payloads())
    r = FrameReader()
    out = r.feed(stream)
    assert len(out) == N_FRAMES
    assert r.bad_checksum_count == 0
    assert out[0][1] == bin_payloads()[0]


def test_bin_parse_matches_txt_golden():
    """bin 逐帧解析结果 == GUI txt 表格值(零误差)。"""
    payloads = bin_payloads()
    rows = txt_rows()
    assert len(rows) == len(payloads)
    for payload, (l0, l1, l2, l3, lat, lon, alt, ms) in zip(payloads, rows):
        s = parse_qpvt(payload)
        assert s.q0 == pytest.approx(l0, abs=1e-4)
        assert s.q1 == pytest.approx(l1, abs=1e-4)
        assert s.q2 == pytest.approx(l2, abs=1e-4)
        assert s.q3 == pytest.approx(l3, abs=1e-4)
        assert s.lat == pytest.approx(lat, abs=1e-7)
        assert s.lon == pytest.approx(lon, abs=1e-7)
        assert s.alt == pytest.approx(alt, abs=1e-2)
        assert s.ms_gps == int(ms)
