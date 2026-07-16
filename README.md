# ESP32-S3 平衡小车摄像头循迹模块

本项目是摄像头侧独立工程，运行于 ESP32-S3 + GC2145。当前版本包含相机采集、黑线识别、目标轮速差计算、I2C v2、参数 HTTP API、UDP 图传和电脑 PyQt 上位机。手机网页图传在当前调试阶段暂时关闭，以优先保证电脑端连接质量。

主板工程不属于本仓库。本项目只输出：

`delta_speed_target_mmps = v_right_target - v_left_target`

主板负责平衡、速度环、差速环、电机、安全和丢线后的执行策略。

## 保留的标定

重写没有改变已经完成的标定：

- 分辨率：320×240。
- 内参重投影误差：约 0.158 px。
- 黑线零点：`x_zero=145.425 px`。
- 安装零线角度：`theta_zero=0.71616°`。
- [vision_calibration.h](include/config/vision_calibration.h) 是固件读取的标定配置。
- [intrinsic_calibration.json](tools/calibration/output/intrinsic_calibration.json) 和 [track_alignment.json](tools/calibration/output/track_alignment.json) 是原始结果。
- 平地单应性只用于验证，不参与循迹控制。

运行参数存入 NVS 时不会覆盖这些标定数据。

## 数据链路

```text
GC2145 RGB565
    │
    ├─ 最新帧缓冲 ─→ 黑线多路径识别 ─→ 直道/弯道/S弯状态机
    │                                      │
    │                                      └─→ I2C v2 目标轮速差
    │
    └─ 调试画面缓冲 ─→ 独立JPEG任务 ─→ UDP v2 / PyQt
```

图传变慢时只丢弃旧调试图，不会积压旧帧，也不会阻塞视觉和 I2C。

## 网络与接口

| 项目 | 默认值 |
| --- | --- |
| 相机热点 | `ESP32S3-B10` |
| 密码 | `12345678` |
| 相机地址 | `192.168.4.1` |
| 参数 API（电脑端按需使用） | HTTP 80 |
| PyQt UDP 图像 | 8888 |
| PyQt UDP 订阅 | 8889 |
| I2C 地址 | `0x42` |
| I2C SDA/SCL | GPIO47 / GPIO48 |

## 电脑上位机

安装依赖后运行：

```powershell
./venv_host/Scripts/python.exe -m pip install -r tools/requirements.txt
./venv_host/Scripts/python.exe tools/host_pyqt.py
```

新版上位机只包含摄像头功能：

- UDP 原图、黑色掩膜和路径叠加画面。
- FPS、丢帧、CRC 和组帧时间。
- `valid`、路径质量、直道/弯道/S弯状态。
- 近、中、远中心与误差。
- 原始、前馈和最终目标转差。
- 参数临时应用、设备回读、NVS 保存、恢复默认和预设导入导出。

参数下发成功以设备返回的新 `revision` 和完整实际参数为准，界面不会把本地输入误认为设备已生效。

## 手机网页

当前固件已临时禁用手机网页与 `/frame`，浏览器访问根地址返回 404 属于预期。保留网页源文件，但本阶段只使用电脑端 `tools/host_pyqt.py`。

## 默认转差策略

- 直道横向死区：±5 px。
- 直道航向死区：±2.5°。
- 直道转差上限：±25 mm/s。
- 直道滤波时间：200 ms。
- 弯道进入/退出确认：80/250 ms。
- 弯道转差增长时间常数：40 ms（数值越小，向目标转差增长越快）。
- 参考速度 0.15 m/s 时：
  - 持续大弯前馈 100 mm/s。
  - 连续 S 弯前馈 83 mm/s。
- 视觉附加修正上限：20 mm/s。
- 总目标转差上限：120 mm/s。

弯道进入不再由黑线偏离标定零线的距离决定。近/中/远路径的斜率变化明显，或远段与近段保持同向且持续变陡达到“弯道进入确认”时间后，才启用弯道前馈。直线即使不在画面几何中心，也只执行受直道上限约束的小幅纠偏。

PyQt 的 UDP v2 图像帧同时携带该帧对应的 `valid、path_state、final dv、设备采集时间`；连接后自动写入 `tools/log/camera_tracking_*.csv`。HTTP 仅在读取或下发参数时使用，短暂 HTTP 超时不会清空同帧循迹数据。

camera 不再使用瞬时公式 `visual_dv + K×(visual_dv-measured_dv)`。左右轮编码器速度只用于计算平均实际速度并缩放弯道前馈，避免主板差速环的动态和编码器噪声反灌到视觉给定。

## 文档

- [Camera固件与双端上位机使用手册](doc/Camera固件与双端上位机使用手册.md)
- [循迹转差参数调节指南](doc/循迹转差参数调节指南.md)
- [摄像头循迹通信与标定手册](doc/摄像头循迹通信与标定手册.md)
- [项目概括和调试问题](doc/项目概括和调试问题.md)
