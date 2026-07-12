# 视觉模块与主板 I2C 通信操作手册

## 1. 接线

相机 ESP32-S3 是 I2C 从机，地址为 `0x42`；主板 ESP32-S3 是 I2C 主机。

| 信号 | 相机模块 | 主板示例 | 说明 |
| --- | --- | --- | --- |
| SDA | GPIO47（扩展接口 IO47） | GPIO1 | 双向数据线 |
| SCL | GPIO48（扩展接口 IO48） | GPIO2 | 时钟线 |
| GND | GND | GND | 必须共地 |
| 电平 | 3.3 V | 3.3 V | 禁止接入 5 V I2C 电平 |

在 SDA、SCL 上只保留**一组**约 4.7 kΩ 上拉至 3.3 V 的电阻。主板 GPIO1/2 定义位于平级 `balance_car` 工程的 `include/config/board_pins.h`；若主板已占用它们，只修改该处的视觉 I2C 引脚定义。不要使用相机 GPIO4/5，它们已连接 GC2145 SCCB。

## 2. 读取规则

- 总线频率：400 kHz。
- 主板每 20 ms（50 Hz）直接从地址 `0x42` 读取 16 字节。
- 相机端始终保存最新视觉结果；主板读取不到新帧时会得到相同的 `sequence`，这不是通信故障。
- `CRC-8/ATM`：多项式 `0x07`，初值 `0x00`，覆盖前 15 字节。

## 3. 16 字节数据包

| 字节 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `magic` | `uint8` | 固定 `0xA5` |
| 1 | `version` | `uint8` | 当前为 `1` |
| 2–3 | `sequence` | `uint16` LE | 每帧视觉结果递增 |
| 4 | `flags` | 位图 | bit0=`found`，bit1=`is_held`，bit2=`target_valid` |
| 5–6 | `center_error_permille` | `int16` LE | 中线相对图像中心，`-1000~1000` |
| 7–8 | `target_error_permille` | `int16` LE | 前瞻点相对图像中心，`-1000~1000` |
| 9–10 | `angle_cdeg` | `int16` LE | 局部航向角，单位 0.01° |
| 11 | `valid_rows` | `uint8` | 连续有效扫描行数 |
| 12 | `missed_frames` | `uint8` | 连续失线帧数 |
| 13 | `threshold_used` | `uint8` | 当前实际二值阈值 |
| 14 | `reserved` | `uint8` | 固定为 0 |
| 15 | `crc8` | `uint8` | 前 15 字节 CRC |

## 4. 主板运行

主板通信已集成到平级 [`balance_car`](../../balance_car/) 工程：

1. 按上表接线并确认两端共地。
2. 若需要，修改 `balance_car/include/config/board_pins.h` 中的 `kVisionI2cPins`。
3. 用 PlatformIO 打开 `balance_car` 工程并烧录主板。
4. 烧录相机工程后，串口应显示 `I2C vision slave: addr=0x42 SDA=47 SCL=48 400000Hz`。
5. 主板串口每获得新序号会打印 `found`、`held`、前瞻误差、角度、有效行和阈值。

控制侧应在 `found=0` 时减速/停车；`is_held=1` 表示短时使用上一帧有效结果，应限制控制量突变。推荐使用 `target_error_permille` 与 `angle_cdeg` 合成转向量。

## 5. 调试与故障排查

1. 相机上位机选择 `M=1`，确认红色中线和黄色局部中心线正常；串口每秒应出现 `[I2C] seq=...`。
2. 主板串口中序号持续递增、CRC 无错误，表示通信正常。
3. 遮挡黑线：相机端先出现 `held=1`，超过保持帧数后主板应读到 `found=0`。
4. 若持续 `read/CRC failed`：检查 SDA/SCL 是否交叉、两端 GND、3.3 V 上拉、地址 `0x42` 与 400 kHz 设置。
5. 若序号不变：确认相机不是 `M=0` 原图模式，且图像抓帧任务正在运行；可暂设 `N=0` 排除 JPEG/UDP 图传负载。
