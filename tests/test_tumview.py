import time
from ins_d_qpvt.tumview import read_tum_xy, newest_tum


def test_read_tum_xy_parses_columns(tmp_path):
    f = tmp_path / "a.tum"
    f.write_text(
        "489078.060000 -0.000000 0.000000 0.000000 0.6926 0.0256 0.0059 0.7208\n"
        "489078.080000 0.100000 -0.200000 0.030000 0.7251 0.0192 0.0058 0.6884\n"
    )
    t, e, n, u = read_tum_xy(str(f))
    assert t == [489078.06, 489078.08]
    assert e == [-0.0, 0.1]
    assert n == [0.0, -0.2]
    assert u == [0.0, 0.03]


def test_read_tum_xy_skips_blank_and_malformed(tmp_path):
    f = tmp_path / "b.tum"
    f.write_text(
        "# a comment line\n"
        "\n"
        "489078.060000 1.0 2.0 3.0 0 0 0 1\n"
        "not enough cols\n"
        "bad x y z 0 0 0 1\n"
        "489078.080000 4.0 5.0 6.0 0 0 0 1\n"
    )
    t, e, n, u = read_tum_xy(str(f))
    assert t == [489078.06, 489078.08]
    assert e == [1.0, 4.0]
    assert n == [2.0, 5.0]


def test_read_tum_xy_empty_file(tmp_path):
    f = tmp_path / "empty.tum"
    f.write_text("")
    assert read_tum_xy(str(f)) == ([], [], [], [])


def test_newest_tum_returns_most_recent(tmp_path):
    old = tmp_path / "gt_20260101_000000.tum"
    new = tmp_path / "gt_20260102_000000.tum"
    old.write_text("1 0 0 0 0 0 0 1\n")
    time.sleep(0.01)
    new.write_text("2 0 0 0 0 0 0 1\n")
    # 用 mtime 判定,与文件名时间戳无关
    import os
    os.utime(old, (1, 1))
    os.utime(new, (2, 2))
    assert newest_tum(str(tmp_path)) == str(new)


def test_newest_tum_ignores_non_gt_and_empty_dir(tmp_path):
    assert newest_tum(str(tmp_path)) is None
    (tmp_path / "notes.txt").write_text("x")
    (tmp_path / "other.tum").write_text("1 0 0 0 0 0 0 1\n")  # 不匹配 gt_*.tum
    assert newest_tum(str(tmp_path)) is None
