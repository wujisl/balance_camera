# ESP32-S3 平衡小车摄像头赛道识别

> 主板 Wi-Fi 平衡调试已集成：电脑连接 `BALANCE-CAR` 后，可在 PyQt 上位机“主板调试”页查看实时 IMU、调整角度 PID/速度 PI，并通过原有安全状态机启动或停止平衡。见 [主板 Wi-Fi 平衡调试操作手册](doc/主板WiFi平衡调试操作手册.md)。该热点与摄像头热点独立，单无线网卡不能同时连接两者。

基于 **ESP32-S3-WROOM-1U-N8R8**、Hiwonder ESP32-CAM carrier board V1.0 和 **GC2145** 摄像头的 PlatformIO 工程。项目在 ESP32-S3 上完成黑线白底赛道的基础检测，并提供 HTTP/UDP 图传与 PyQt 上位机，用于实时观察、记录和标定算法参数。

当前目标是先稳定获得赛道中线、前瞻点和偏角；后续可将 `VisionResult` 接入平衡小车的转向/控制闭环。

## 当前功能

- 初始化 GC2145 DVP 摄像头，采集 QVGA（默认 320×240）RGB565 图像。
- 在 ESP32-S3 端进行灰度化、ROI 二值化和逐行赛道线扫描。
- 支持 CLAHE 对比度增强、Otsu 自动阈值、3×3 高斯滤波和 3×3 形态学清理。
- 从近端向远端连续跟踪同一条黑线，结合位置连续性与线宽过滤干扰；再以局部中心线平滑和前瞻行插值计算前瞻点与偏角。
- 对中线、前瞻点和偏角做可选指数平滑，减少控制输入抖动。
- 将原图或处理结果软件编码为 JPEG，通过 HTTP MJPEG、HTTP 单帧和 UDP 分包流回传。
- 提供 PyQt5 上位机：显示图像/FPS/UDP 丢包统计、保存快照、实时下发图传与视觉参数。

> GC2145 在当前使用的 `esp32-camera` 驱动中不支持直接输出 JPEG，因此摄像头以 RGB565 采集，再使用 `frame2jpg()` 软件编码回传。

## 硬件与开发环境

| 项目 | 配置 |
| --- | --- |
| 主控 | ESP32-S3-WROOM-1U-N8R8（8 MB Flash、8 MB OPI PSRAM） |
| 载板 | Hiwonder ESP32-CAM carrier board V1.0 |
| 摄像头 | GC2145，2 MP，8-bit DVP，SCCB 地址 `0x3C` |
| 固件框架 | Arduino + PlatformIO（`espressif32`） |
| 调试串口 | CH340 UART，默认 `COM5`，115200 baud |
| 供电 | 建议 5 V / 2 A 及以上 |

`include/camera_pins.h` 中保存了当前的 GPIO 映射与分辨率开关。接线或载板版本变更时，请优先按实际原理图核对这些定义。

## 工作流程

```text
GC2145（RGB565）
        │
        ▼
ESP32-S3 采集帧
        │
        ▼
vision_process()
灰度化 → 可选 CLAHE/滤波 → ROI 二值化 → 连续扫线 → 局部中心线/平滑
        │                         │
        │                         └─ VisionResult：center_x / target_x / angle_deg
        ▼
原图或可视化 RGB565 → 软件 JPEG 编码
        │
        ├─ HTTP：浏览器 MJPEG / 单帧 JPEG
        └─ UDP：PyQt 上位机接收、显示和参数下发
```

## 工程结构

```text
.
├─ platformio.ini                 # PlatformIO、Flash/PSRAM、串口配置
├─ src/
│  ├─ app/main.cpp                # 摄像头初始化、启动 HTTP/UDP/I2C 服务
│  ├─ vision/                     # 赛道检测与视觉 I2C 从机
│  └─ transport/                  # HTTP/UDP 与早期 TCP 图传模块
├─ include/
│  ├─ camera_pins.h               # GC2145 GPIO 与 QVGA/QQVGA 配置
│  ├─ vision_algorithm.h          # VisionParams / VisionResult 接口
│  └─ http_image_server.h         # HTTP/UDP 服务接口及命令说明
├─ tools/
│  ├─ host_pyqt.py                # PyQt5 上位机
│  └─ requirements.txt            # 上位机 Python 依赖
└─ doc/                           # 硬件资料、调试记录和方案说明
```

## 编译与烧录

1. 使用 VS Code 的 PlatformIO 打开本目录。
2. 根据实际电脑端口修改 [`platformio.ini`](platformio.ini) 的 `upload_port` 和 `monitor_port`（当前为 `COM5`）。
3. 确认板卡供电、GC2145 排线和串口连接正常。
4. 在 PlatformIO 中执行 Build、Upload 和 Monitor。

工程默认使用：

- `board = esp32-s3-devkitc-1`
- `board_build.arduino.memory_type = qio_opi`
- `-DBOARD_HAS_PSRAM`
- `PIXFORMAT_RGB565`、双帧缓冲、PSRAM 帧缓冲

首次测试帧率或网络稳定性时，可在 [`include/config/camera_pins.h`](include/config/camera_pins.h) 中启用 `CAMERA_USE_QQVGA`，切换为 160×120。分辨率改变后必须重新做相机标定。

## 图像查看与上位机

固件启动后会创建 Wi-Fi AP：

| 项目 | 默认值 |
| --- | --- |
| SSID | `ESP32S3-B10` |
| 密码 | `12345678` |
| 网关 | `192.168.4.1` |
| HTTP | `80` |
| UDP 图像流 | `8888` |
| UDP 命令 | `8889` |

电脑连接该 AP 后，可直接访问：

- `http://192.168.4.1/`：浏览器 MJPEG 实时画面
- `http://192.168.4.1/stream`：MJPEG 流
- `http://192.168.4.1/frame`：单帧 JPEG

运行上位机：

```powershell
# 如尚未安装依赖
.\venv_host\Scripts\python.exe -m pip install -r tools\requirements.txt

# 启动上位机
.\venv_host\Scripts\python.exe tools\host_pyqt.py
```

在上位机中选择“UDP 裸二进制”模式并启动后，工具会自动下发当前视觉参数。UDP 每包包含 16 字节小端帧头：`magic`（`UDPC`）、`frame_id`、`pkt_id`、`pkt_cnt`、`payload_len`、`reserved`；图像负载为 JPEG，单包最大 1400 B。

## 赛道识别模块

入口为 `vision_process(const camera_fb_t*, uint8_t*, const VisionParams*, VisionResult*)`。输入是一帧 RGB565 图像，输出缓冲用于调试可视化，`VisionResult` 用于后续控制。

| 输出字段 | 含义 |
| --- | --- |
| `found` | 本帧是否至少找到一条有效行线段 |
| `center_x` | ROI 有效行中线的平均横坐标；未找到为 `-1` |
| `line_left` / `line_right` | 最后一个有效行的线段边界 |
| `valid_rows` | 找到有效线段的扫描行数 |
| `target_x` | 局部中心线在前瞻行的横坐标；无效为 `-1` |
| `angle_deg` | 近端中心线指向前瞻点的局部偏角（度） |

针对 23 cm–1.1 m 视距的默认参数为：`R=60,236`、`Y=112`、`W=2,64`、`G=130`、`S=82`、`D=4`、`H=5`；默认启用受质量约束的稳定 Otsu、3×3 高斯滤波和形态学清理。它们是保守起点，需按实拍标记点继续标定。

### 回传画面模式

| `M` | 模式 | 用途 |
| --- | --- | --- |
| `0` | 原图 | 核对画面方向、曝光与安装位置 |
| `1` | 处理可视化 | 绿色掩膜、红色行中线、蓝色平均中线、白色 ROI、黄色局部中心线/前瞻点 |
| `2` | 二值图 | 检查阈值与形态学清理效果 |
| `3` | Sobel 边缘图 | 排查反光、边界和纹理干扰 |
| `4` | CLAHE 增强灰度图 | 检查对比度增强效果 |
| `5` | 原始灰度图 | 为阈值选择提供基准 |

### UDP 参数命令

命令为以换行结尾的 ASCII 文本；PyQt 上位机已封装这些命令。

| 命令 | 参数 | 说明 |
| --- | --- | --- |
| `Q=40` | 10–100 | JPEG 质量 |
| `I=5` | 0–1000 ms | 每帧发送后的让出时间 |
| `N=2` | 0–30 | 每 N 个视觉帧编码并回传调试图；`0` 关闭图传 |
| `M=1` | 0–5 | 回传画面模式 |
| `T=100` | 0–255 | 黑线灰度阈值 |
| `R=120,240` | `y1,y2` | ROI 行范围 |
| `Y=112` | 0–239 | 前瞻行，用于局部中心线前瞻点 |
| `W=3,320` | `min,max` | 有效线段宽度范围 |
| `G=100` | 0–200 | CLAHE 强度 ×100；大于 100 时启用增强 |
| `O=1` | 0/1 | 启用稳定 Otsu 自动阈值 |
| `L=60,150` | `min,max` | Otsu 合法阈值范围 |
| `J=6` | 1–50 | Otsu 单帧最大阈值变化量 |
| `A=25` | 1–100 | Otsu 阈值平滑系数 ×100 |
| `P=5,300` | `min,max` | Otsu 前景占比范围（单位 0.1%，`5=0.5%`） |
| `E=80` | 0–255 | Sobel 阈值 |
| `F=1` | 0/1 | 3×3 高斯平滑 |
| `C=1` | 0/1 | 3×3 形态学清理 |
| `S=90` | 1–100 | 输出指数平滑系数；100 表示不平滑 |
| `D=3` | 0–30 | 连续扫线允许的最大断行数 |
| `H=5` | 0–60 | 失线后保持最近有效结果的最大帧数 |

## 推荐调参顺序

1. 选 `M=0`，先确认相机朝向、赛道在画面中的位置和曝光正常。
2. 选 `M=5`，观察黑线与背景的灰度差异，调整 `R`，再以 `T=80–120` 为起点试阈值。
3. 选 `M=2`，用 `W` 过滤与赛道线宽不匹配的阴影和噪点。
4. 光照不稳定时，先试 `G=150`，再比较 `O=1` 与固定阈值的稳定性。
5. 噪点或反光较多时开启 `F=1`、`C=1`；以 `M=1` 观察红色中线和黄色局部中心线是否贴合、连续。
6. 控制量抖动时逐步将 `S` 从 `100` 调低到 `70–90`。数值越小，历史帧权重越大、响应也越慢。

## 注意事项

- `camera_pins.h` 的 GPIO 定义必须与实际载板匹配；摄像头初始化失败时优先核对该文件和供电。
- GC2145 的 RGB565 帧缓冲按高字节在前解析；视觉模块已按此字节序完成灰度转换和叠加绘制。
- HTTP/UDP 图传用于调试标定。比赛部署时，建议直接消费 `VisionResult`，关闭或降低图传频率以减少 CPU、PSRAM 和 Wi-Fi 负担。
- 当前 AP 密码为开发默认值；在开放场地调试前请修改 `src/transport/http_image_server.cpp` 中的 Wi-Fi 配置。
- UDP 上位机采用“只显示最新帧”的机制，避免 GUI 解码或绘制较慢时积压旧帧。默认 JPEG 质量为 `30`、图传间隔为 `N=2`；需要最高调试帧率时设为 `N=1`，比赛运行时设为 `N=0`。

## 参考资料

- [项目概括与调试问题](doc/项目概括和调试问题.md)
- [快速传输方案分析](doc/快速传输方案分析.md)
- [摄像头与硬件资料](doc/)
- [摄像头循迹通信与标定手册](doc/摄像头循迹通信与标定手册.md)
- [相机标定与轮速差测试](doc/相机标定与轮速差测试.md)

## 安装标定与比赛运行

建议将镜头安装在车体纵向中心线上，固定支架后再做软件调参。以 QVGA、ROI `60–236`、前瞻行 `112` 为起点，画面底部应覆盖车头前约半个车长，ROI 上缘应保留约 2–3 个车长的前瞻距离；画面不要长期包含大面积纸外地面或桌边。

标定顺序：先用 `M=0` 校正画面方向与横滚，再用 `M=5` 确认黑线/白纸灰度差，用 `M=4` 在 `G=120–150` 间检查 CLAHE 效果，随后以 `M=2` 检查掩膜、以 `M=1` 检查红色连续中线、黄色局部中心线与青色搜索带。最后在直线、S 弯、急弯、折痕/阴影干扰下记录机械高度、俯角、ROI 和全部视觉参数。

正式比赛时，ESP32 应每帧运行视觉算法，但关闭或降低 JPEG 图传频率。I2C v2 由主板每 20 ms 写入编码器左右实测线速度，相机返回固定 24 字节的地面几何和目标轮速差 `delta_speed_target_mmps = v_right_target-v_left_target`。未标定、失线或主板状态超时均返回无效帧和零差速；差速环执行逻辑不属于本相机工程。

## 提示词
我主板I2C测试通信没有问题，但是设计小车控制的成员重新修改了main.cpp的全部逻辑，发生冲突就先覆盖掉我先前的加入mian.cpp的内容了。现在请你给主板项目加上完整的I2C逻辑，我们希望采用卡尔曼滤波进行位姿估计调整小车。但只是计算循迹逻辑，不要控制另一个·成员的电机部分。并将新的改动和逻辑记录在主板程序的doc\交接手册\摄像头I2C连接与循迹逻辑.md中
