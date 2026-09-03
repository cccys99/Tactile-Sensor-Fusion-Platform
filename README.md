# 触觉传感器融合平台

面向三指仿生触觉传感器的 STM32F407 + FreeRTOS 数据采集平台。系统在每根手指上集成 4 个 BMP580 压力传感器和 1 个 MPU6050 IMU，以统一时间基准完成压力与惯性数据采集，并通过串口发送至 PC 端保存和监测。

## 当前版本

本仓库当前为基于数据帧和消息队列优化后的 RTOS 版本：

- `SensorTask` 使用 `vTaskDelayUntil()` 按 **5 ms 周期（200 Hz）**执行采集；
- 每个采样周期产生一份完整的多模态数据帧，包含 12 路压力和 3 路 IMU 数据；
- `TxTask` 从消息队列取帧，封装为定长二进制协议后由 UART DMA 非阻塞发送；
- PC 端采集工具在保存前执行传感器、时序、CRC 和 MCU 健康计数器预检查。

实际实验中应以 PC 端预检查结果、时间戳间隔、序号连续性及错误标志为准。只有传感器错误位图为零的帧，才表示对应传感器数据读取成功。

## 硬件配置

| 项目 | 配置 |
| --- | --- |
| MCU | STM32F407 |
| 手指数 | 3 |
| 压力传感器 | 12 × BMP580（每指 4 个） |
| IMU | 3 × MPU6050（每指 1 个） |
| 压力传感器总线 | SPI1 / SPI2 |
| IMU 总线 | I2C1 / I2C2 / I2C3，400 kHz |
| 数据链路 | UART1 + DMA，1,000,000 bps |

## 软件架构

```text
BMP580 + MPU6050
        │
        ▼
SensorTask（高优先级，5 ms）
  读取传感器、记录时间戳和健康状态
        │  MultiModalFrame_t
        ▼
FreeRTOS Message Queue（深度 8）
        │
        ▼
TxTask（普通优先级）
  封装 WireFrameV1_t、计算 CRC-16
        │
        ▼
UART1 DMA ─────────► PC 解析与 CSV 存储
```

采集任务不再执行 `printf` 或等待串口逐字节发送，因此串口传输的耗时不会阻塞下一次 5 ms 采集。消息队列在这里是两个任务之间的缓冲区：采集任务按值写入完整结构体，发送任务按值取出完整结构体；队列满时记录溢出计数，而不会静默覆盖旧数据。

## 二进制数据帧

串口采用 `WireFrameV1_t` 定长帧（154 Bytes）。一帧对应一个采样时刻，主要字段如下：

| 字段组 | 用途 |
| --- | --- |
| `magic`、`version`、`frame_size` | 帧头识别、协议版本与长度校验 |
| `timestamp_ms`、`sequence` | 采集时间戳与连续序号，用于计算采样间隔和检测丢帧 |
| `bmp_error_mask`、`imu_error_mask` | 标记本帧中读取失败的 BMP580 / MPU6050 |
| 健康计数器 | 记录采集周期超时、队列溢出和 UART DMA 异常 |
| `pressure_pa`、`accel_g`、`gyro_dps` | 12 路压力、3 组加速度和 3 组角速度数据 |
| `crc16` | CRC-16 校验，供 PC 端检测串口传输错误 |

## 编译与运行

1. 使用 Keil MDK 打开 `MDK-ARM/MultiModal_Sensor_RTOS_Core.uvprojx`，编译并烧录固件。
2. 在 PC 端安装 Python 依赖：

   ```powershell
   python -m pip install pyserial
   ```

3. 可先验证本地解析器：

   ```powershell
   python tools\collect_binary_3finger.py --self-test
   ```

4. 连接串口后启动采集（将 `COM4` 改为实际端口）：

   ```powershell
   python tools\collect_binary_3finger.py --port COM4 --output capture_001.csv
   ```

工具会先进行约 2 秒预检查，检查通过后按 Enter 才会创建 CSV 并开始保存；`Ctrl+C` 停止采集并输出帧数、平均周期、CRC 错误和 MCU 健康计数器统计。由于串口输出是二进制协议，请使用上述脚本而不是普通串口终端查看数据。

## 目录说明

| 路径 | 说明 |
| --- | --- |
| `Core/Src/task_sensor.c` | 200 Hz 传感器采集任务 |
| `Core/Src/task_tx.c` | 队列取帧、协议封装和 UART DMA 发送任务 |
| `Core/Inc/sys_def.h` | 采样周期、帧格式、队列和协议常量 |
| `Core/Src/mpu6050.c` | MPU6050 初始化和实时读取驱动 |
| `tools/collect_binary_3finger.py` | PC 端预检查、二进制解析、在线告警与 CSV 存储工具 |
| `MultiModal_Sensor_RTOS_Core.ioc` | STM32CubeMX 工程配置 |

## 数据有效性提示

该版本会显式报告 BMP / IMU 读取异常，而不会把异常伪装成正常数据。若预检查提示某根手指的 IMU 异常，或采集中持续出现对应错误位图，应停止该次实验并先排查传感器供电、I2C 地址/连线以及传感器与封装之间的机械接触。
