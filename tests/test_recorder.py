from datetime import datetime
from pathlib import Path
from ins_d_qpvt.parser import QpvtSample
from ins_d_qpvt.recorder import Recorder, session_filename, status_line


def s(lat=41.65, lon=123.41, alt=68.0, ms=1000, q=(0.1, 0.2, 0.3, 0.9)):
    return QpvtSample(q[0], q[1], q[2], q[3], lat, lon, alt, ms)


def test_session_filename_format():
    name = session_filename(datetime(2026, 7, 3, 21, 59, 14))
    assert name == "gt_20260703_215914.tum"


def test_recorder_writes_only_when_recording(tmp_path):
    rec = Recorder()
    rec.write(s())                              # 未开始录制 -> 不写
    assert rec.current_path is None
    path = rec.start(str(tmp_path), datetime(2026, 7, 3, 21, 59, 14))
    rec.write(s(ms=1000))                        # 第一有效帧 = 原点
    rec.write(s(lon=123.42, ms=1020))
    rec.stop()
    assert rec.written == 2
    lines = Path(path).read_text().splitlines()
    assert len(lines) == 2
    # 第一行为原点 -> ENU 约 0
    e0 = float(lines[0].split()[1])
    assert abs(e0) < 1e-6
    # 第二行经度东移 -> east>0
    assert float(lines[1].split()[1]) > 0


def test_recorder_skips_invalid_frames(tmp_path):
    rec = Recorder()
    rec.start(str(tmp_path), datetime(2026, 7, 3, 21, 59, 14))
    rec.write(s(lat=999.0))                       # 非法 -> 跳过,也不设原点
    rec.write(s(ms=5000))                          # 首个有效帧 -> 原点
    rec.stop()
    assert rec.written == 1


def test_status_line_contains_key_fields():
    rec = Recorder()
    line = status_line(49.9, 100, 0, 3, s(), rec)
    assert "49.9" in line
    assert "IDLE" in line or "REC" in line
