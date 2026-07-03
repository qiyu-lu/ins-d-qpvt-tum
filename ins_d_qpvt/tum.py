"""有效性过滤 + TUM 行格式化(ENU via pymap3d,四元数原样透传)。"""
import pymap3d as pm
from ins_d_qpvt.parser import QpvtSample


def is_valid(s: QpvtSample) -> bool:
    return (-90.0 <= s.lat <= 90.0
            and -180.0 <= s.lon <= 180.0
            and abs(s.alt) < 10000.0
            and s.ms_gps > 0)


def tum_line(s: QpvtSample, origin: QpvtSample) -> str:
    """一行 TUM:timestamp east north up qx qy qz qw。"""
    east, north, up = pm.geodetic2enu(
        s.lat, s.lon, s.alt, origin.lat, origin.lon, origin.alt
    )
    t = s.ms_gps / 1000.0
    return (f"{t:.6f} {east:.6f} {north:.6f} {up:.6f} "
            f"{s.q0:.6f} {s.q1:.6f} {s.q2:.6f} {s.q3:.6f}")
