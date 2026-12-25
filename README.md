# CH32V307 实验 3：ADC 多通道采集、DMA 传输与 UART 综合实验

本项目为 CH32V307VCT6 单片机实验三的完整源码与测试记录。程序使用 ADC1 双通道扫描采集 PA0、PA1 两路模拟电压，通过 DMA1_Channel1 循环搬运到内存，再由 TIM6 定时抽样和滑动窗口滤波，最后经 UART1 周期输出到上位机，并支持串口命令交互。

## 功能简介

- ADC1 双通道扫描：Rank1 = CH0（PA0 / ADC1_IN0），Rank2 = CH1（PA1 / ADC1_IN1），12 位分辨率，连续转换。
- ADCCLK 为 12 MHz，采样时间 239.5 周期，单通道转换约 21 μs，双通道一轮约 42 μs。
- DMA1_Channel1 工作于循环模式，半字传输，BufferSize = 2，将 `ADC1->RDATAR` 的结果按顺序写入 `g_adc_dma_buf[0..1]`。
- TIM6 产生 1 ms 节拍，每 10 ms 取一组 CH0/CH1 样本放入长度为 16 的环形窗口。
- 防脉冲干扰平均滤波：去掉窗口内最大值和最小值后求平均。
- UART1 参数为 115200-8-N-1，默认每 500 ms 输出一行采样值和电压。
- 串口命令：`HELP`、`STATUS`、`PAUSE`、`RESUME`、`PERIOD`、`FILTER`、`WIN`、`RESET`。

## 硬件连接

| 信号 | CH32V307 引脚 | 说明 |
| --- | --- | --- |
| CH0 模拟输入 | PA0（ADC1_IN0） | 接扩展板电位器 1 中间抽头（0～3.3 V） |
| CH1 模拟输入 | PA1（ADC1_IN1） | 接扩展板电位器 2 中间抽头（0～3.3 V） |
| UART1_TX | PA9 | 接 WCH-Link / USB 转串口 RXD |
| UART1_RX | PA10 | 接 WCH-Link / USB 转串口 TXD |
| GND | GND | 与调试器 / 串口模块共地 |

## 工程与烧录

- 开发环境：MounRiver Studio 3
- 芯片型号：CH32V307VCT6
- 工程名：`CH32V307_Exp3`
- 将 `main.c` 添加到工程的 `User` 目录并参与编译，即可生成固件。
- `CH32V307_Exp3.hex` 为已验证的烧录文件，可使用 WCH-Link 下载。
- `serial_log.txt` 为串口实测记录，包含启动横幅、采样输出、指令测试和滤波统计。

## 串口输出示例

```text
#0001 T=0.559s | CH0 raw=2305 filt=2303 1.856V | CH1 raw=2040 filt=2040 1.644V
#0002 T=1.059s | CH0 raw=2301 filt=2302 1.855V | CH1 raw=2041 filt=2040 1.644V
#0003 T=1.559s | CH0 raw=2299 filt=2301 1.854V | CH1 raw=2040 filt=2040 1.644V
```

## 主要串口命令

| 命令 | 作用 |
| --- | --- |
| `HELP` | 显示命令列表 |
| `STATUS` | 查看 ADC、DMA、滤波和输出状态 |
| `PAUSE` / `RESUME` | 暂停 / 恢复周期输出 |
| `PERIOD <100~5000>` | 设置输出周期，单位 ms |
| `FILTER ON\|OFF` | 开启 / 关闭滤波值显示 |
| `WIN <4~32>` | 设置滑动窗口长度 |
| `RESET` | 清空滤波窗口 |

## 目录结构

```text
.
├── main.c                 # 实验三完整源码
├── CH32V307_Exp3.hex      # 编译生成的烧录固件
├── serial_log.txt         # 串口实测记录
└── README.md              # 项目说明
```