#!/usr/bin/env python3
"""TUM 轨迹查看器 —— 俯视图(East–North)快速确认真值是否真实。

独立进程,只读 .tum 文件,不影响录制。

用法:
  录完即看:  python3 watch_tum.py gt_out/gt_XXXX.tum
  边录边看:  python3 watch_tum.py --outdir gt_out --follow

跟随模式会自动盯住 --outdir 里最新的 gt_*.tum,每 --interval 秒重画一次。
关闭窗口或 Ctrl-C 退出。
"""
import argparse
import math
import os
import sys

from ins_d_qpvt.tumview import read_tum_xy, newest_tum


def path_stats(e, n):
    """返回(累计路径长, 起止直线位移),单位米。"""
    if len(e) < 2:
        return 0.0, 0.0
    length = sum(math.hypot(e[i + 1] - e[i], n[i + 1] - n[i])
                 for i in range(len(e) - 1))
    disp = math.hypot(e[-1] - e[0], n[-1] - n[0])
    return length, disp


def draw(ax, path):
    """在给定坐标轴上画 East–North 俯视轨迹(读文件 + 重绘)。"""
    t, e, n, u = read_tum_xy(path)
    ax.clear()
    name = os.path.basename(path)
    if not e:
        ax.set_title(f"{name}: no data yet")
        return
    ax.plot(e, n, "-", lw=1.0, color="tab:blue")
    ax.plot(e[0], n[0], "o", color="tab:green", ms=8, label="start")
    ax.plot(e[-1], n[-1], "o", color="tab:red", ms=8, label="current/end")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best")
    length, disp = path_stats(e, n)
    dur = t[-1] - t[0]
    ax.set_title(f"{name}   frames={len(e)}   dur={dur:.1f}s   "
                 f"path={length:.2f}m   disp={disp:.2f}m")


def main():
    ap = argparse.ArgumentParser(
        description="TUM 轨迹俯视查看器(East–North);--follow 边录边看")
    ap.add_argument("file", nargs="?", default=None,
                    help="指定 .tum 文件;省略则用 --outdir 里最新的 gt_*.tum")
    ap.add_argument("--outdir", default="gt_out",
                    help="跟随/自动选择最新文件的目录(默认 gt_out)")
    ap.add_argument("--follow", action="store_true",
                    help="持续刷新,边录边看")
    ap.add_argument("--interval", type=float, default=0.5,
                    help="跟随模式刷新间隔秒(默认 0.5)")
    args = ap.parse_args()

    import matplotlib.pyplot as plt

    def resolve():
        return args.file if args.file else newest_tum(args.outdir)

    if not args.follow:
        path = resolve()
        if not path or not os.path.exists(path):
            print(f"找不到 TUM 文件(file={args.file} outdir={args.outdir})")
            sys.exit(1)
        fig, ax = plt.subplots(figsize=(7, 7))
        draw(ax, path)
        fig.tight_layout()
        plt.show()
        return

    plt.ion()
    fig, ax = plt.subplots(figsize=(7, 7))
    print(f"跟随模式:每 {args.interval}s 刷新最新的 gt_*.tum;关闭窗口或 Ctrl-C 退出。")
    try:
        while plt.fignum_exists(fig.number):
            path = resolve()
            if path and os.path.exists(path):
                draw(ax, path)
            else:
                ax.clear()
                ax.set_title(f"waiting for gt_*.tum in {args.outdir} ...")
            fig.canvas.draw_idle()
            plt.pause(args.interval)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
