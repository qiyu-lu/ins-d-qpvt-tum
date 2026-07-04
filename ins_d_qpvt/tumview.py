"""TUM 轨迹查看器的纯逻辑:读取列 + 定位最新文件(不含绘图)。"""
import glob
import os


def read_tum_xy(path):
    """读 TUM 文件,返回 (t, e, n, u) 四个 list。

    跳过空行、以 # 开头的注释,以及列数不足或无法转成浮点的行。
    """
    ts, es, ns, us = [], [], [], []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            if len(parts) < 4:
                continue
            try:
                t, e, n, u = (float(parts[0]), float(parts[1]),
                              float(parts[2]), float(parts[3]))
            except ValueError:
                continue
            ts.append(t)
            es.append(e)
            ns.append(n)
            us.append(u)
    return ts, es, ns, us


def newest_tum(outdir):
    """返回 outdir 下最新(mtime 最大)的 gt_*.tum 路径;没有则 None。"""
    files = glob.glob(os.path.join(outdir, "gt_*.tum"))
    if not files:
        return None
    return max(files, key=os.path.getmtime)
