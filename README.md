# 🦾 STM32 二自由度舵机云台（蓝牙无线控制）

**STM32 2-DOF Servo Gimbal with Bluetooth Remote Control**

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-blue)
![Servo](https://img.shields.io/badge/Servo-2--DOF%20Pan--Tilt-green)
![Link](https://img.shields.io/badge/Wireless-HC--05%20Bluetooth-orange)
![License](https://img.shields.io/badge/License-MIT-yellow)

基于 STM32F103C8T6 的二自由度舵机云台，通过一对 HC-05 蓝牙模块实现无线遥控。支持 **MPU6050 姿态控制**、**双电位器控制**、**红外/蜂鸣器外设控制** 三种模式，接收端 OLED 实时显示角度与模式。

```mermaid
flowchart LR
    A[发送端 STM32<br/>MPU6050 / 电位器 / 按键] -->|HC-05 蓝牙 115200| B[接收端 STM32]
    B --> C[水平舵机 PA0]
    B --> D[俯仰舵机 PA1]
    B --> E[OLED 状态显示]
    B --> F[红外 / 蜂鸣器]
```

## 功能

- **三种控制模式**
  - `MODE_SERVO_CONTROL`：MPU6050 姿态控制，倾斜发送端即可转动云台
  - `MODE_POT_CONTROL`：双电位器直接调节两轴角度
  - `MODE_DEVICE_CONTROL`：按键控制红外发射与蜂鸣器
- **无线主从配对**：两片 HC-05 一主一从，波特率 115200
- **平滑跟随**：按偏差大小分档步长（1.5°–10°），带 0.5° 死区，减少抖动
- **状态显示**：接收端 OLED 显示当前模式与舵机角度
- **双端源码**：发送端、接收端两个独立 Keil 工程

## 硬件清单

| 器件 | 型号 | 数量 | 说明 |
|---|---|---|---|
| 主控 | STM32F103C8T6 最小系统板 | 2 | 发送端 + 接收端 |
| 蓝牙 | HC-05 | 2 | 一主一从，115200 8N1 |
| 姿态传感器 | MPU6050 | 1 | 发送端，I²C |
| 舵机 | SG90 / MG90S | 2 | 水平 + 俯仰 |
| 显示 | 0.96" OLED SSD1306 | 2 | I²C |
| 电位器 | 10 kΩ | 2 | 发送端角度输入 |
| 按键 | 轻触开关 | 3 | 模式切换/外设控制 |
| 红外 | 红外发射管 | 1 | 接收端 |
| 蜂鸣器 | 有源蜂鸣器 | 1 | 接收端 |

## 接线表

### 发送端

| 模块 | 信号 | STM32 引脚 |
|---|---|---|
| MPU6050 | SCL / SDA | PB10 / PB11 |
| OLED | SCL / SDA | PB8 / PB9 |
| 蓝牙 HC-05 | TX / RX | PA10 / PA9 |
| 电位器 1 / 2 | 模拟输入 | PA0 / PA1 |
| 按键 | KEY1–KEY3 | PA3 / PA4 / PA5 |

### 接收端

| 模块 | 信号 | STM32 引脚 |
|---|---|---|
| 蓝牙 HC-05 | TX / RX | PA10 / PA9 |
| OLED | SCL / SDA | PB8 / PB9 |
| 水平舵机 | PWM | PA0 |
| 俯仰舵机 | PWM | PA1 |
| 模式指示灯 | LED1–LED3 | PA2 / PA3 / PA4 |
| 蜂鸣器 | 控制 | PA5 |
| 红外发射 | 控制 | PA6 |

## 通信协议

| 帧类型 | 帧头 | 内容 | 帧尾 |
|---|---|---|---|
| 模式切换 | `0xBB` | `0x00` 姿态 / `0x01` 外设 / `0x02` 电位器 | `0xEE` |
| 外设指令 | `0xCC` | `0x01` 红外开 / `0x02` 红外关 / `0x03` 蜂鸣器开 / `0x04` 蜂鸣器关 | `0x33` |

## 编译与烧录

1. Keil MDK 5 打开 `firmware/gimbal-tx/Project.uvprojx` 与 `firmware/gimbal-rx/Project.uvprojx`。
2. 分别编译、烧录到两块 STM32F103C8T6。
3. 用 AT 指令把两片 HC-05 配成一主一从，波特率统一 **115200**。
4. 上电后接收端 OLED 显示模式，按发送端 KEY 切换。

## 目录结构

```
stm32-servo-gimbal/
├── firmware/
│   ├── gimbal-tx/     # 发送端：MPU6050 + 电位器 + 按键
│   └── gimbal-rx/     # 接收端：双舵机 + OLED + 红外/蜂鸣器
└── README.md
```

## 常见问题

- **云台抖动**：增大 `ANGLE_DEAD_ZONE`，或降低 MPU6050 的滤波系数。
- **蓝牙连不上**：确认一主一从、波特率 115200、配对码一致。
- **舵机不动**：检查 PA0/PA1 的 PWM 与共地；舵机单独 5 V 供电。
- **模式切不动**：按键为非阻塞扫描，确认 PA3–PA5 上拉。

## English Summary

A two-axis STM32F103 servo gimbal remotely controlled over a paired HC-05 Bluetooth link. Three modes: MPU6050 motion tracking, dual-potentiometer direct control, and IR/buzzer device control. Sender and receiver firmware are provided as separate Keil projects.

## 致谢

发送端/接收端工程基于 **江协科技** 的 STM32 教学模板编写，业务逻辑与通信协议为在此基础上修改。原工程注释中的作者抖音/B 站 ID 保留未改动。

## License

MIT License，版权归 段睿（DR20061116）所有；第三方模板与库保留其原始许可。
