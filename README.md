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

## 实时/离线查看轨迹(可选)

`watch_tum.py` 是一个**独立进程、只读 `.tum` 文件**的俯视图查看器,用于快速确认真值是否真实。因为只读文件、和录制程序完全解耦,**不会影响录制、不会丢帧**。

    # 录完即看(指定文件)
    python3 watch_tum.py gt_out/gt_20260703_235100.tum

    # 边录边看(另开一个终端,自动盯住 gt_out 里最新的 gt_*.tum,默认 0.5s 刷新)
    python3 watch_tum.py --outdir gt_out --follow

显示 East–North 俯视轨迹、起点/当前点,标题给出帧数、时长、累计路径长、起止直线位移。关闭窗口或 Ctrl-C 退出。

> 提示:室内无 GNSS 固定时,轨迹多为缓慢惯性漂移,形状"像在动"但不可当真值——判断可信度应以 GNSS 解算状态为准。

## 现场联调清单

1. 接好串口,确认设备上电、处于 Continuous QPVT 输出。
2. 运行程序;若启动 1 秒内提示「未收到有效 QPVT 帧」,先核对 `--baud`(GUI 里设的 115200,可能被改)与 `--port`(`ls /dev/ttyUSB*`)。
3. 状态行 fps 应约等于设备数据率(本设备 50Hz);`bad_ck`/`resync` 应保持很低。
4. 与 SLAM 采集同步:开始采集时按回车录制,结束时再按一下停止。
5. 用 evo 检查轨迹与姿态方向是否合理:`evo_traj tum gt_out/gt_*.tum --plot`。

## 测试

    python3 -m pytest

含用黄金参考 bin/txt 做的端到端零误差验证。
