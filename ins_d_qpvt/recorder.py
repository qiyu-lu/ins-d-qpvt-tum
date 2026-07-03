"""录制会话管理与状态行格式化。"""
import os
from datetime import datetime
from ins_d_qpvt.parser import QpvtSample
from ins_d_qpvt.tum import is_valid, tum_line


def session_filename(now: datetime) -> str:
    return now.strftime("gt_%Y%m%d_%H%M%S.tum")


class Recorder:
    def __init__(self):
        self.recording = False
        self.current_path = None
        self.written = 0
        self._fh = None
        self._origin = None

    def start(self, outdir: str, now: datetime) -> str:
        os.makedirs(outdir, exist_ok=True)
        self.current_path = os.path.join(outdir, session_filename(now))
        self._fh = open(self.current_path, "w", encoding="utf-8")
        self.recording = True
        self.written = 0
        self._origin = None
        return self.current_path

    def write(self, s: QpvtSample) -> None:
        if not self.recording or not is_valid(s):
            return
        if self._origin is None:
            self._origin = s
        self._fh.write(tum_line(s, self._origin) + "\n")
        self._fh.flush()
        self.written += 1

    def stop(self) -> None:
        if self._fh is not None:
            self._fh.close()
            self._fh = None
        self.recording = False


def status_line(fps, total_valid, bad, resync, last, rec) -> str:
    state = "REC " + (rec.current_path or "") if rec.recording else "IDLE"
    pos = (f"lat={last.lat:.7f} lon={last.lon:.7f} alt={last.alt:.2f}"
           if last is not None else "no-data")
    return (f"[{state}] fps={fps:.1f} valid={total_valid} "
            f"bad_ck={bad} resync={resync} written={rec.written} | {pos}")
