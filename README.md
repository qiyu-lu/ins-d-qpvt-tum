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
