import struct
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


def test_oversized_length_resyncs_immediately():
    # 伪帧头后跟一个过大的 length 字段,不应卡住等待;应立即重新同步到后面的好帧
    bogus = HEADER + bytes([1, 0x58]) + struct.pack("<H", 60000) + b"\x00" * 4
    good = make_frame(bytes([9] * 94))
    r = FrameReader()
    out = r.feed(bogus + good)
    assert len(out) == 1
    assert out[0][1] == bytes([9] * 94)
