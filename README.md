# 触觉传感器融合平台 (Tactile Sensor Fusion Platform)

## 硬件配置
- **MCU**: STM32F4/H7 (按需修改型号)
- **外设总线**: 
    - SPI1/2: 12x BMP580 压力阵列
    - I2C1/2/3: 3x MPU6050 运动捕捉
- **波特率**: 1,000,000 bps (1 Mbps)

## 软件架构
- **RTOS**: FreeRTOS
- **调度策略**: 
    - `SensorTask` (Priority: High): 采集核心，轮询触发数据读取。
    - `TxTask` (Priority: Normal): 通信核心，通过 `osThreadFlags` 事件驱动。
- **发送机制**: UART1 + DMA (非阻塞模式，通过 TxCpltCallback 唤醒)。

## 当前性能指标
- **采样频率**: ~40Hz (Cycle time ~24ms)
- **延迟分布**: 
    - IO 采集: ~18ms (主要瓶颈)
    - 数据处理与发送: ~5ms
    - 调度与上下文切换: ~1ms
- **状态**: 稳定运行，无崩溃，数据同步性好。

## TODO (后续优化方向)
1. 将传感器 IO 改为 DMA 异步采集。
2. 实现二进制串口传输协议以消除 sprintf 耗时。
