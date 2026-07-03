"""QPVT payload 字段解析(纯函数,小端)。"""
import struct
from dataclasses import dataclass

QPVT_PAYLOAD_LEN = 94


@dataclass
class QpvtSample:
    q0: float
    q1: float
    q2: float
    q3: float
    lat: float
    lon: float
    alt: float
    ms_gps: int


def parse_qpvt(payload: bytes) -> "QpvtSample | None":
    """解析一个 QPVT payload;长度非 94 返回 None。"""
    if len(payload) != QPVT_PAYLOAD_LEN:
        return None
    q0, q1, q2, q3 = (v / 10000.0 for v in struct.unpack_from("<4h", payload, 0))
    lat = struct.unpack_from("<i", payload, 32)[0] / 1e7
    lon = struct.unpack_from("<i", payload, 36)[0] / 1e7
    alt = struct.unpack_from("<i", payload, 40)[0] / 100.0
    ms_gps = struct.unpack_from("<I", payload, 78)[0]
    return QpvtSample(q0, q1, q2, q3, lat, lon, alt, ms_gps)
