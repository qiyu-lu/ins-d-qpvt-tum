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
                # 非法长度(过小或过大),跳过这个帧头立即重找,避免长时间等待伪帧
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
