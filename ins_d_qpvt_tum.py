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
    ser = None
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0)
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
            print(f"\n[退出前保存] {rec.current_path}  共 {rec.written} 帧")
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        if ser is not None:
            ser.close()
        print("\n已退出。")


if __name__ == "__main__":
    main()
