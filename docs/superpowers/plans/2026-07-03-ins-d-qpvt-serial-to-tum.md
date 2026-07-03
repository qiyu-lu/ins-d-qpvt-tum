# INS-D QPVT 串口实时转 TUM Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 从 INS-D 设备串口实时读取带帧头/校验的 QPVT 帧,解析后按键分段录制为 TUM 真值轨迹文件,输出与既有验证过的离线真值数值一致。

**Architecture:** 纯 Python 包 `ins_d_qpvt/`,拆成三个可离线单测的纯逻辑模块(帧同步 `framing`、字段解析 `parser`、TUM 输出 `tum`),外加一个薄的 CLI 入口 `ins_d_qpvt_tum.py` 负责串口读取、按键录制控制、状态显示。单线程读-解析-写-显示循环。

**Tech Stack:** Python 3.12、pyserial(串口)、pymap3d(geodetic2enu)、pytest(测试)、struct(小端二进制解析)。

## Global Constraints

- 全部二进制字段小端序(little-endian)。
- QPVT payload 长度固定 **94** 字节。
- 四元数**原样透传**:TUM 的 `qx qy qz qw = q0 q1 q2 q3`(不做 scalar-first 重排)。
- ENU 使用 `pymap3d.geodetic2enu`,原点 = 每段录制第一个有效帧的经纬高。
- TUM 时间戳 = `ms_gps / 1000`(秒);每行 8 列 `timestamp east north up qx qy qz qw`,浮点格式 `.6f`。
- 有效性过滤:`-90 ≤ lat ≤ 90` 且 `-180 ≤ lon ≤ 180` 且 `abs(alt) < 10000` 且 `ms_gps > 0`。
- 黄金参考测试数据:仓库根目录 `F2006610-2026-07-03-21-59-14.bin`(128 字节文件头 + 2205×94 字节纯 payload)与 `...txt`(GUI 导出,38 列;列索引 Lk0-3=0..3, Latitude=17, Longitude=18, Altitude=19, ms_gps=29)。
- 帧结构:`[AA 55][type(1)][id(1)][length(2,LE)][payload(n)][checksum(2,LE)]`,其中 `length = n+6`,总帧长 `= length + 2 = n+8`。checksum 覆盖范围是 type 到 payload 末字节(不含 checksum 两字节),即 `frame[2:length]`;`checksum = sum(frame[2:length]) & 0xFFFF`,checksum 两字节位于 `frame[length:length+2]`,payload 为 `frame[6:length]`。

---

### Task 1: 项目脚手架与依赖

**Files:**
- Create: `ins_d_qpvt/__init__.py`
- Create: `tests/__init__.py`
- Create: `requirements.txt`
- Create: `pytest.ini`
- Create: `.gitignore`

**Interfaces:**
- Consumes: 无
- Produces: 可导入的包 `ins_d_qpvt`,可运行的 `pytest`。

- [ ] **Step 1: 创建包与测试目录占位文件**

`ins_d_qpvt/__init__.py`:
```python
"""INS-D QPVT 串口实时转 TUM 工具包。"""
```

`tests/__init__.py`:
```python
```

- [ ] **Step 2: 创建 requirements.txt**

`requirements.txt`:
```
pyserial>=3.5
pymap3d>=3.0
pytest>=7.0
```

- [ ] **Step 3: 创建 pytest.ini**

`pytest.ini`:
```ini
[pytest]
testpaths = tests
python_files = test_*.py
addopts = -v
```

- [ ] **Step 4: 创建 .gitignore**

`.gitignore`:
```
__pycache__/
*.pyc
gt_out/
*.tum
```

- [ ] **Step 5: 安装依赖(pymap3d 当前未装)**

Run: `pip install pymap3d pyserial pytest`
Expected: `Successfully installed pymap3d-... pyserial-... `(pytest 已在)
验证: `python3 -c "import pymap3d, serial, pytest; print('deps ok')"`
Expected: `deps ok`

- [ ] **Step 6: 运行空测试套件确认 pytest 正常**

Run: `cd /home/slam/ins-d/ins-d && python3 -m pytest`
Expected: `no tests ran`(退出码 5,正常——尚无测试)

- [ ] **Step 7: Commit**

```bash
git add ins_d_qpvt/__init__.py tests/__init__.py requirements.txt pytest.ini .gitignore
git commit -m "chore: 项目脚手架与依赖"
```

---

### Task 2: QPVT 字段解析器 `parser.py`

**Files:**
- Create: `ins_d_qpvt/parser.py`
- Test: `tests/test_parser.py`

**Interfaces:**
- Consumes: 无(纯函数)。
- Produces:
  - 常量 `QPVT_PAYLOAD_LEN = 94`
  - `@dataclass class QpvtSample` 字段:`q0: float, q1: float, q2: float, q3: float, lat: float, lon: float, alt: float, ms_gps: int`
  - `parse_qpvt(payload: bytes) -> QpvtSample | None`(长度非 94 返回 `None`)

- [ ] **Step 1: 写失败测试**

`tests/test_parser.py`:
```python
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
```

- [ ] **Step 2: 运行测试确认失败**

Run: `python3 -m pytest tests/test_parser.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'ins_d_qpvt.parser'`

- [ ] **Step 3: 写最小实现**

`ins_d_qpvt/parser.py`:
```python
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
```

- [ ] **Step 4: 运行测试确认通过**

Run: `python3 -m pytest tests/test_parser.py -v`
Expected: PASS(3 passed)

- [ ] **Step 5: Commit**

```bash
git add ins_d_qpvt/parser.py tests/test_parser.py
git commit -m "feat: QPVT payload 字段解析器"
```

---

### Task 3: 帧同步器 `framing.py`

**Files:**
- Create: `ins_d_qpvt/framing.py`
- Test: `tests/test_framing.py`

**Interfaces:**
- Consumes: 无。
- Produces:
  - 常量 `HEADER = b"\xaa\x55"`
  - `frame_checksum(core: bytes) -> int`(`core` = 从 byte2 到 payload 末字节,即 type/id/length/payload)
  - `class FrameReader`:
    - `feed(self, data: bytes) -> list[tuple[int, bytes]]` 返回本次喂入后新解出的校验通过帧列表 `(msg_id, payload)`
    - `bad_checksum_count: int`、`resync_bytes: int` 计数器属性

- [ ] **Step 1: 写失败测试**

`tests/test_framing.py`:
```python
import struct
import pytest
from ins_d_qpvt.framing import FrameReader, HEADER, frame_checksum


def make_frame(payload, msg_type=1, msg_id=0x58):
    """把 payload 包成一个完整合法帧。"""
    n = len(payload)
    length = n + 6
    core = bytes([msg_type, msg_id]) + struct.pack("<H", length) + payload
    ck = frame_checksum(core)
    return HEADER + core + struct.pack("<H", ck)


def test_single_valid_frame():
    payload = bytes(range(94))
    r = FrameReader()
    out = r.feed(make_frame(payload))
    assert len(out) == 1
    msg_id, got = out[0]
    assert msg_id == 0x58
    assert got == payload


def test_two_frames_in_one_feed():
    r = FrameReader()
    out = r.feed(make_frame(bytes(94)) + make_frame(bytes([1] * 94)))
    assert len(out) == 2
    assert out[1][1] == bytes([1] * 94)


def test_frame_split_across_feeds():
    r = FrameReader()
    frame = make_frame(bytes(94))
    assert r.feed(frame[:10]) == []          # 不足一帧,暂不产出
    out = r.feed(frame[10:])
    assert len(out) == 1


def test_garbage_prefix_resyncs():
    r = FrameReader()
    out = r.feed(b"\x00\x11\xaa\x99" + make_frame(bytes(94)))
    assert len(out) == 1
    assert r.resync_bytes > 0


def test_bad_checksum_dropped_and_recovers():
    r = FrameReader()
    bad = bytearray(make_frame(bytes(94)))
    bad[-1] ^= 0xFF                          # 破坏 checksum 高字节
    good = make_frame(bytes([7] * 94))
    out = r.feed(bytes(bad) + good)
    assert len(out) == 1                     # 坏帧丢弃,好帧仍恢复
    assert out[0][1] == bytes([7] * 94)
    assert r.bad_checksum_count >= 1


def test_checksum_value():
    core = bytes([1, 0x58]) + struct.pack("<H", 100) + bytes(94)
    assert frame_checksum(core) == (1 + 0x58 + 100) & 0xFFFF
```

- [ ] **Step 2: 运行测试确认失败**

Run: `python3 -m pytest tests/test_framing.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'ins_d_qpvt.framing'`

- [ ] **Step 3: 写最小实现**

`ins_d_qpvt/framing.py`:
```python
"""字节流帧同步:AA 55 帧头 + length + checksum,含自恢复。"""
import struct

HEADER = b"\xaa\x55"
MAX_FRAME_LEN = 512     # length 字段合理上限;超过即视为伪帧头,立即重新同步(QPVT length=100)


def frame_checksum(core: bytes) -> int:
    """core = 从 byte2(type)到 payload 末字节;返回算术和低16位。"""
    return sum(core) & 0xFFFF


class FrameReader:
    def __init__(self):
        self._buf = bytearray()
        self.bad_checksum_count = 0
        self.resync_bytes = 0

    def feed(self, data: bytes) -> list:
        """喂入新字节,返回本次新解出的 (msg_id, payload) 列表。"""
        self._buf.extend(data)
        out = []
        while True:
            # 1) 找帧头
            i = self._buf.find(HEADER)
            if i < 0:
                # 无帧头:保留最后 1 字节(可能是半个帧头 AA)
                if len(self._buf) > 1:
                    self.resync_bytes += len(self._buf) - 1
                    del self._buf[:-1]
                break
            if i > 0:
                self.resync_bytes += i
                del self._buf[:i]           # 丢弃帧头前垃圾
            # 2) 需要至少 6 字节读 length
            if len(self._buf) < 6:
                break
            length = struct.unpack_from("<H", self._buf, 4)[0]
            total = length + 2              # 总帧长 = length + 2(加 checksum 两字节)
            if length < 6 or length > MAX_FRAME_LEN:
                # 非法长度(过小或过大),跳过这个帧头立即重找,避免长时间等待
                self.resync_bytes += 2
                del self._buf[:2]
                continue
            # 3) 等待完整帧
            if len(self._buf) < total:
                break
            frame = bytes(self._buf[:total])
            core = frame[2:length]          # type/id/length/payload(不含 checksum)
            ck_read = struct.unpack_from("<H", frame, length)[0]
            if frame_checksum(core) == ck_read:
                msg_id = frame[3]
                payload = frame[6:length]
                out.append((msg_id, payload))
                del self._buf[:total]
            else:
                # 4) 校验失败:丢弃这个帧头,重新搜索
                self.bad_checksum_count += 1
                self.resync_bytes += 2
                del self._buf[:2]
        return out
```

- [ ] **Step 4: 运行测试确认通过**

Run: `python3 -m pytest tests/test_framing.py -v`
Expected: PASS(6 passed)

- [ ] **Step 5: Commit**

```bash
git add ins_d_qpvt/framing.py tests/test_framing.py
git commit -m "feat: AA55 帧同步器与 checksum 校验"
```

---

### Task 4: TUM 输出 `tum.py`

**Files:**
- Create: `ins_d_qpvt/tum.py`
- Test: `tests/test_tum.py`

**Interfaces:**
- Consumes: `ins_d_qpvt.parser.QpvtSample`。
- Produces:
  - `is_valid(s: QpvtSample) -> bool`
  - `tum_line(s: QpvtSample, origin: QpvtSample) -> str`(返回不含换行的一行,8 列 `.6f`,四元数原样透传 q0..q3)

- [ ] **Step 1: 写失败测试**

`tests/test_tum.py`:
```python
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
```

- [ ] **Step 2: 运行测试确认失败**

Run: `python3 -m pytest tests/test_tum.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'ins_d_qpvt.tum'`

- [ ] **Step 3: 写最小实现**

`ins_d_qpvt/tum.py`:
```python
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
```

- [ ] **Step 4: 运行测试确认通过**

Run: `python3 -m pytest tests/test_tum.py -v`
Expected: PASS(全部 passed)

- [ ] **Step 5: Commit**

```bash
git add ins_d_qpvt/tum.py tests/test_tum.py
git commit -m "feat: TUM 行格式化与有效性过滤"
```

---

### Task 5: 端到端黄金参考测试(bin ↔ txt 零误差)

**Files:**
- Test: `tests/test_end_to_end.py`

**Interfaces:**
- Consumes: `framing.FrameReader`、`parser.parse_qpvt`、`tum.tum_line`。
- Produces: 无(纯验证)。用仓库根的真实 bin/txt 验证「串口帧流路径」与既有黄金真值逐字段一致。

- [ ] **Step 1: 写端到端测试**

`tests/test_end_to_end.py`:
```python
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
```

- [ ] **Step 2: 运行测试确认通过**

Run: `python3 -m pytest tests/test_end_to_end.py -v`
Expected: PASS(3 passed)。若 `test_bin_parse_matches_txt_golden` 失败,说明字节偏移或列索引有误——停下核对,不要跳过。

- [ ] **Step 3: 运行全套测试**

Run: `python3 -m pytest`
Expected: 全部 PASS(Task 2-5 全部测试)。

- [ ] **Step 4: Commit**

```bash
git add tests/test_end_to_end.py
git commit -m "test: bin↔txt 端到端黄金参考零误差验证"
```

---

### Task 6: CLI 主程序(串口读取 + 按键分段录制 + 状态显示)

**Files:**
- Create: `ins_d_qpvt/recorder.py`
- Create: `ins_d_qpvt_tum.py`
- Test: `tests/test_recorder.py`

**Interfaces:**
- Consumes: `parser.parse_qpvt`、`parser.QpvtSample`、`tum.is_valid`、`tum.tum_line`、`framing.FrameReader`。
- Produces:
  - `recorder.session_filename(now: datetime) -> str` → `"gt_YYYYmmdd_HHMMSS.tum"`
  - `recorder.Recorder`:管理「未录制/录制中」状态、每段原点、写入。
    - `start(outdir: str, now: datetime) -> str`(开新文件,返回路径)
    - `write(s: QpvtSample) -> None`(录制中且有效才写;首个有效帧设原点)
    - `stop() -> None`
    - 属性 `recording: bool`、`current_path: str | None`、`written: int`
  - `recorder.status_line(fps, total_valid, bad, resync, last: QpvtSample | None, rec: "Recorder") -> str`
  - `ins_d_qpvt_tum.py` 的 `main()`(串口循环 + 键盘)

- [ ] **Step 1: 写 recorder 失败测试**

`tests/test_recorder.py`:
```python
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
```

- [ ] **Step 2: 运行测试确认失败**

Run: `python3 -m pytest tests/test_recorder.py -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'ins_d_qpvt.recorder'`

- [ ] **Step 3: 写 recorder 实现**

`ins_d_qpvt/recorder.py`:
```python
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
```

- [ ] **Step 4: 运行测试确认通过**

Run: `python3 -m pytest tests/test_recorder.py -v`
Expected: PASS(全部 passed)

- [ ] **Step 5: 写 CLI 主程序**

`ins_d_qpvt_tum.py`:
```python
#!/usr/bin/env python3
"""INS-D QPVT 串口实时转 TUM。

用法:
  python3 ins_d_qpvt_tum.py [--port /dev/ttyUSB0] [--baud 115200] [--outdir gt_out]

运行时按键:
  回车 或 s : 开始/停止录制(每段一个 gt_*.tum)
  q         : 退出(会先安全关闭当前录制)
"""
import argparse
import select
import sys
import termios
import time
import tty
from datetime import datetime

import serial

from ins_d_qpvt.framing import FrameReader
from ins_d_qpvt.parser import parse_qpvt, QPVT_PAYLOAD_LEN
from ins_d_qpvt.tum import is_valid
from ins_d_qpvt.recorder import Recorder, status_line


def read_key():
    """非阻塞读一个按键;无输入返回 None。"""
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1)
    return None


def main():
    ap = argparse.ArgumentParser(description="INS-D QPVT 串口实时转 TUM")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--outdir", default="gt_out")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0)
    reader = FrameReader()
    rec = Recorder()

    total_valid = 0
    last_sample = None
    win_count = 0
    last_status = time.time()
    fps = 0.0
    first_frame_deadline = time.time() + 1.0
    self_check_done = False

    print(f"打开 {args.port} @ {args.baud};回车/s 开始或停止录制,q 退出。")

    old = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while True:
            data = ser.read(4096)
            if data:
                for _msg_id, payload in reader.feed(data):
                    if len(payload) != QPVT_PAYLOAD_LEN:
                        continue
                    s = parse_qpvt(payload)
                    if s is None or not is_valid(s):
                        continue
                    last_sample = s
                    total_valid += 1
                    win_count += 1
                    rec.write(s)

            key = read_key()
            if key in ("\r", "\n", "s"):
                if rec.recording:
                    path = rec.current_path
                    n = rec.written
                    rec.stop()
                    print(f"\n[录制结束] {path}  共 {n} 帧")
                else:
                    path = rec.start(args.outdir, datetime.now())
                    print(f"\n[开始录制] {path}")
            elif key == "q":
                break

            now = time.time()
            if now - last_status >= 1.0:
                fps = win_count / (now - last_status)
                win_count = 0
                last_status = now
                line = status_line(fps, total_valid, reader.bad_checksum_count,
                                   reader.resync_bytes, last_sample, rec)
                print("\r" + line + " " * 8, end="", flush=True)

            if (not self_check_done) and now >= first_frame_deadline:
                self_check_done = True
                if total_valid == 0:
                    print("\n[自检] 1 秒内未收到有效 QPVT 帧:"
                          "请确认波特率(--baud)、串口(--port)与设备是否在输出。")

            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        if rec.recording:
            rec.stop()
            print(f"\n[退出前保存] {rec.current_path}")
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        ser.close()
        print("\n已退出。")


if __name__ == "__main__":
    main()
```

- [ ] **Step 6: 语法/导入冒烟检查(不接设备)**

Run: `python3 -c "import ast; ast.parse(open('ins_d_qpvt_tum.py').read()); print('syntax ok')"`
Expected: `syntax ok`
Run: `python3 ins_d_qpvt_tum.py --help`
Expected: 打印 usage,包含 `--port`、`--baud`、`--outdir`

- [ ] **Step 7: 运行全套测试**

Run: `python3 -m pytest`
Expected: 全部 PASS。

- [ ] **Step 8: Commit**

```bash
git add ins_d_qpvt/recorder.py ins_d_qpvt_tum.py tests/test_recorder.py
git commit -m "feat: CLI 主程序——串口读取、按键分段录制、状态显示"
```

---

### Task 7: 使用文档与现场联调清单

**Files:**
- Create: `README.md`

**Interfaces:**
- Consumes: 无。
- Produces: 使用说明 + 现场步骤。

- [ ] **Step 1: 写 README.md**

`README.md`:
```markdown
# INS-D QPVT 串口实时转 TUM

从 Inertial Labs INS-D 设备串口实时读取 QPVT 帧,按键分段录制为 TUM 真值轨迹。

## 安装

    pip install -r requirements.txt

## 运行

    python3 ins_d_qpvt_tum.py --port /dev/ttyUSB0 --baud 115200 --outdir gt_out

运行时按键:

- 回车 或 `s`:开始 / 停止录制(每段生成一个 `gt_YYYYmmdd_HHMMSS.tum`)
- `q`:退出(退出前会安全关闭正在录制的文件)

TUM 每行:`timestamp east north up qx qy qz qw`
- `timestamp = ms_gps / 1000`(秒)
- 位置为 ENU,原点 = 每段第一个有效帧的经纬高(pymap3d.geodetic2enu)
- 四元数原样透传 `q0 q1 q2 q3 -> qx qy qz qw`

## 现场联调清单

1. 接好串口,确认设备上电、处于 Continuous QPVT 输出。
2. 运行程序;若启动 1 秒内提示「未收到有效 QPVT 帧」,先核对 `--baud`(GUI 里设的 115200,可能被改)与 `--port`(`ls /dev/ttyUSB*`)。
3. 状态行 fps 应约等于设备数据率(本设备 50Hz);`bad_ck`/`resync` 应保持很低。
4. 与 SLAM 采集同步:开始采集时按回车录制,结束时再按一下停止。
5. 用 evo 检查轨迹与姿态方向是否合理:`evo_traj tum gt_out/gt_*.tum --plot`。

## 测试

    python3 -m pytest

含用黄金参考 bin/txt 做的端到端零误差验证。
```

- [ ] **Step 2: Commit**

```bash
git add README.md
git commit -m "docs: 使用说明与现场联调清单"
```

---

## Self-Review

**Spec coverage:**
- §3 连接/波特率/自检 → Task 6(`--port/--baud`、1 秒自检提示)、Task 7(联调清单)。✅
- §4 帧协议 → Task 3(FrameReader/checksum)。✅
- §4 QPVT 偏移 → Task 2(parse_qpvt)。✅
- §5.3 ENU / §2 四元数透传 → Task 4(tum_line)。✅
- §5.4 TUM 格式/时间戳 → Task 4。✅
- §5.5 按键分段录制 → Task 6(Recorder + main 键盘)。✅
- §5.6 状态显示 1Hz → Task 6(status_line + main 限流)。✅
- §2/§10 黄金参考零误差 → Task 5。✅
- §9 依赖(pymap3d 需装)→ Task 1 Step 5。✅

**Placeholder scan:** 无 TBD/TODO;每个代码步骤含完整代码。✅

**Type consistency:** `QpvtSample` 字段 `q0..q3/lat/lon/alt/ms_gps` 在 parser/tum/recorder/e2e 中一致;`FrameReader.feed -> list[(msg_id, payload)]` 在 framing/e2e/main 中一致;`Recorder.start/write/stop/recording/current_path/written` 在 recorder 测试与 main 中一致。✅

**已知非阻塞项(spec §11):** 波特率现场确认、四元数参考系一致性——均在 README 联调清单中以 evo 验证,不改变实现。
