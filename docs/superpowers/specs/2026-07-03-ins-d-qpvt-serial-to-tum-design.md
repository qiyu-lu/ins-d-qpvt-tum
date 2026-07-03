# INS-D QPVT 串口实时转 TUM —— 设计文档

日期: 2026-07-03
状态: 已确认,待实现

## 1. 目标

从 Inertial Labs INS-D 组合导航设备**实时读取串口 QPVT 数据流**,解析后转成 **TUM 格式轨迹文件**,用作 SLAM 算法的真值(ground truth)。录制时机由使用者**手动按键控制**,使真值段与 SLAM 数据采集段对齐,避免后期裁剪时间。

输出的 TUM 结果必须与既有的、已验证的离线真值(师兄的 GT + `qpvt_to_tum.py` 的输出)**在约定和数值上保持一致**。

## 2. 背景与既有资产

- 之前基于 Inertial Labs SDK 的 ROS1 包 (`ins_logger_ros`) 经测试数据不准确,已弃用。
- 使用者自行实现的帧解析逻辑,已用设备录的 `.bin`(2205 帧)对照官方 GUI 转出的 txt 验证:四元数、经纬度、高度、时间**零误差**。
- 既有离线脚本 `qpvt_to_tum.py`(Windows,GUI txt → TUM)的输出与师兄的真值一致,是本程序输出约定的**权威参考**。

### 关键一致性约定(来自 `qpvt_to_tum.py`)

- **四元数原样透传**: `qx=q0(Lk0)`, `qy=q1(Lk1)`, `qz=q2(Lk2)`, `qw=q3(Lk3)`。不做 scalar-first 重排。
- **ENU**: `pymap3d.geodetic2enu`,原点 = 每段录制的第一帧经纬高。
- **时间戳**: `ms_gps / 1000`(秒)。
- **有效性过滤**: `-90 ≤ lat ≤ 90`、`-180 ≤ lon ≤ 180`、`|alt| < 10000`、`t_ms > 0`;不合格帧丢弃。

## 3. 连接方式

- **串口**(设备与电脑直连)。设备端口 `/dev/ttyUSB0`(当前系统仅此一个,已确认可访问,用户在 `dialout` 组)。
- 波特率:Windows GUI 中设为 **115200**,但现场可能变化 → 程序 `--baud` 可配,默认 115200。
- 设备为 Continuous 模式,假定上电自动持续输出 QPVT;程序只需打开串口读取,不主动发命令。
- 启动后自检:探测约 1 秒,统计有效帧数;若为 0,提示「可能波特率不符或设备未输出」。

## 4. 帧协议(Inertial Labs INS ICD rev 2.74)

实时串口流为**带帧头和校验的完整帧**(区别于 GUI 存的 `.bin` 纯 payload 序列)。全部小端序。

| 字段 | 位置 | 说明 |
| --- | --- | --- |
| 帧头 | byte0–1 | `0xAA 0x55` |
| message type | byte2 | 输出 = 1 |
| message id | byte3 | QPVT 对应 id |
| message length | byte4–5 | uint16 小端 = payload 长度 n + 6 |
| payload | byte6 起 | QPVT payload,长度 94 |
| checksum | 末 2 字节 | byte2 到 payload 末字节的算术和,取低 16 位,小端 |

### QPVT payload 字段偏移(payload 内,长度须 = 94)

| 字段 | 偏移 | 类型 | 换算 |
| --- | --- | --- | --- |
| q0–q3 | byte0–7 | 4 × int16 | ÷ 10000 |
| Latitude | byte32–35 | int32 | ÷ 1e7(度) |
| Longitude | byte36–39 | int32 | ÷ 1e7(度) |
| Altitude | byte40–43 | int32 | ÷ 100(米) |
| ms_gps | byte78–81 | uint32 | 毫秒 |

## 5. 架构与组件(单一职责,可独立测试)

### 5.1 `FrameReader` —— 帧同步
- 打开串口,持续把字节读入滚动缓冲区。
- 扫描 `AA 55` 帧头 → 读 `msgtype/msgid/length` → 按 length 截取完整帧 → 校验 checksum。
- 校验或长度不符时:丢弃一个字节,重新搜索帧头(抗噪、抗错位、自恢复)。
- 产出:校验通过的 payload 字节串。

### 5.2 `parse_qpvt(payload) -> dict | None`
- 校验 `len(payload) == 94`。
- 按 §4 偏移用 `struct`(小端)解出 q0–q3、lat、lon、alt、ms_gps 并换算。
- 返回结构化字段;非法长度返回 `None`。

### 5.3 ENU 转换
- `pymap3d.geodetic2enu(lat, lon, alt, lat0, lon0, alt0)`。
- 每段录制开始时,用该段第一帧(通过有效性过滤的)经纬高作为 `(lat0, lon0, alt0)`。

### 5.4 TUM 写入器
- 每行: `timestamp east north up qx qy qz qw`,浮点 `.6f`。
- `timestamp = ms_gps / 1000`。四元数按 §2 约定原样透传。
- 逐行写、逐行 flush(带缓冲),保证掉电/中断也不丢已写行。

### 5.5 录制控制器(按键分段)
- 全程实时读串口 + 显示状态;「写不写文件」由按键控制。
- 回车(或 `s`)开始 → 新建 `gt_YYYYmmdd_HHMMSS.tum` 并逐帧写入;再按一下停止并关闭文件。
- 可录多段,每段一个独立文件。`q` 或 Ctrl-C 退出(退出时若在录制中,先安全关闭当前文件)。

### 5.6 状态显示
- 限流每秒 1 次,只读计数器(零帧级开销):
  - 实时帧率(有效帧/秒)、累计有效帧、坏校验/丢弃帧数
  - 最新 Lat/Lon/Alt
  - 录制状态、当前文件名、本段已写帧数

## 6. 数据流

```
串口字节流
  → FrameReader(帧同步 + checksum)
  → parse_qpvt(字段提取 + 换算)
  → 有效性过滤(lat/lon/alt/t_ms)
  → [录制中?] 否 → 仅更新状态计数
                 是 → geodetic2enu(原点=本段首帧) → 写 TUM 行
  → 状态显示(1 Hz 限流)
```

## 7. 不丢帧设计

- 115200 下每帧完整约 102 字节,峰值 ~110 帧/秒 ≈ 11.5 KB/s;OS 串口输入缓冲(≥4KB)可缓存 ~300ms,远大于一次打印耗时。
- 状态打印限流 1 Hz 且只读计数器;帧的 TUM 行一到即写。
- 单线程读-解析-写-显示循环即可满足,实时显示与录制互不阻塞。

## 8. CLI

```
python ins_d_qpvt_tum.py [--port /dev/ttyUSB0] [--baud 115200] [--outdir <目录>]
```

- `--port` 默认 `/dev/ttyUSB0`
- `--baud` 默认 `115200`
- `--outdir` 默认当前目录(或 `./gt_out`)

运行时按键:回车/`s` 开始/停止录制;`q`/Ctrl-C 退出。

## 9. 依赖

- Python 3(系统为 3.12.3)
- `pyserial`(已装,3.5)
- `pymap3d`(需 `pip install pymap3d`,与既有 GT 流程一致)

## 10. 测试策略

- **单元测试**(离线,不接设备):
  - `FrameReader`:构造合法帧、坏 checksum 帧、错位/垃圾字节前缀,验证帧同步与自恢复。
  - `parse_qpvt`:用已验证的 `.bin`(2205 帧 payload 序列)逐帧解析,比对既有 GUI/txt 结果零误差。
  - 端到端:给 `.bin` 的 payload 序列包上 `AA 55`+length+checksum 合成完整帧流,喂给 `FrameReader`→`parse_qpvt`→TUM,与 `qpvt_to_tum.py` 对同一数据的输出逐行比对(时间、ENU、四元数一致)。
- **现场联调**:接 `/dev/ttyUSB0`,自检帧率,录一小段,用 evo 画轨迹与姿态确认方向合理。

## 11. 待现场确认(非阻塞)

- 波特率现场是否仍为 115200(自检会提示)。
- 四元数所在参考系与 ENU 位置的一致性:按既定约定原样透传即可满足与现有 GT 的一致;若后续 evo 显示姿态方向异常,再单独排查(不改变本设计)。
