# XIAO CAN Balance Car · STM32F103 电机驱动固件

[English](README.md) · **简体中文**

本仓库提供 XIAO CAN Balance Car 的单轴无刷电机驱动固件，工程使用 STM32CubeIDE。驱动板由 **STM32F103C6T6**、**DRV8313** 三相驱动芯片和 **AS5600** 磁编码器组成。

主控通过 **1 Mbit/s 经典 CAN** 下发运动命令，参数可通过 CAN 或 **115200 baud、8N1 串口**配置。同一总线上的驱动板使用不同的节点号。固件支持电压式力矩、速度、位置和棘轮模式。

## 1. 硬件

| 器件 | 型号 | 说明 |
|------|------|------|
| 主控 | STM32F103C6T6 | 32 KB Flash，10 KB RAM，HSI/2 x16 PLL = 64 MHz |
| 驱动 | DRV8313PWPR | 三个半桥，EN1/2/3 并联到 `DRV_EN` |
| 编码器 | AS5600 | 12 位磁编码器，I2C 地址 0x36 |
| CAN 收发器 | TJA1050 | 1 Mbit/s，板上 120 Ω 终端电阻 |
| 供电 | 电机 12 V，逻辑 3.3 V | `MOTOR_VOLTAGE_LIMIT` 默认 6.9 V |

### 引脚分配

| 引脚 | 信号 | 功能 |
|------|------|------|
| PA0 | TIM2_CH1 | DRV8313 IN1 |
| PA1 | TIM2_CH2 | DRV8313 IN2 |
| PA2 | TIM2_CH3 | DRV8313 IN3 |
| PA3 | KEY | 用户按键，内部上拉，低有效 |
| PA4 | DRV_EN | DRV8313 使能（EN1/EN2/EN3），高有效 |
| PA9 | USART1_TX | 调试串口 TX |
| PA10 | USART1_RX | 调试串口 RX |
| PA11 | CAN_RX | TJA1050 RXD |
| PA12 | CAN_TX | TJA1050 TXD |
| PA13 | SWDIO | 调试 |
| PA14 | SWCLK | 调试 |
| PB6 | I2C_SCL | 软件 I2C，接 AS5600 |
| PB7 | I2C_SDA | 软件 I2C，接 AS5600 |
| PC13 | LED | 状态灯，低电平点亮 |

### 时钟与时序

* 系统时钟 64 MHz（HSI/2 = 4 MHz，PLL x16）；AHB 64 MHz，APB1 32 MHz，APB2 64 MHz。
* TIM2：PSC = 0，ARR = 1280 → **49.96 kHz** PWM，三个通道 PWM1 模式。
* 控制环以 1 ms 为目标节拍，估速和 PI 积分使用实际经过时间。FOC 在取得有效编码器采样后更新。

* CAN：预分频 2，BS1 = 11 TQ，BS2 = 4 TQ，SJW = 1 TQ → 16 TQ → **1 Mbit/s**；
  使能 NART（发送失败不占用邮箱），使能 ABOM（自动退出 bus-off）。
* 串口：115200 8N1，中断收发，RX 缓冲 256 字节，TX 缓冲 512 字节。

---

## 2. 目录结构

```text
CAN_BLDC_Driver/
|-- Core/
|   |-- Inc/            main.h、gpio.h、tim.h、can.h、usart.h、i2c.h、
|   |                   stm32f1xx_hal_conf.h、stm32f1xx_it.h
|   |-- Src/            main.c、gpio.c、tim.c、can.c、usart.c、i2c.c、
|   |                   stm32f1xx_hal_msp.c、stm32f1xx_it.c、
|   |                   system_stm32f1xx.c、syscalls.c、sysmem.c
|   `-- Startup/        startup_stm32f103c6tx.s
|-- Drivers/            CMSIS + STM32F1xx_HAL_Driver（原厂代码，未修改）
|-- User/
|   |-- FOC/            foc_utils、FOCMotor、BLDCMotor（调制与状态机）
|   |-- Encoder/        MagneticSensor（AS5600 驱动）
|   |-- MotorDriver/    drv8313（PWM / 使能 BSP）
|   |-- Communication/  can_protocol（CAN 组帧、节点地址）
|   |-- Storage/        FlashStorage（参数存储块）
|   `-- Application/    motor_app、calibration、safety、app_config、app_types
|-- CAN_BLDC_Driver.ioc  CubeMX 引脚/外设描述（仅作参考）
|-- STM32F103C6TX_FLASH.ld
|-- README.md、README_CN.md
```

分层约定：`Application` 可以调用 `FOC` / `Encoder` / `MotorDriver` /
`Communication` / `Storage`；下层不会反向调用应用层，只通过 `motor_app.h`
中声明的小接口交互。

---

## 3. 使用 STM32CubeIDE 构建

1. 克隆或下载本仓库。
2. 在 STM32CubeIDE 中选择 **File → Import → General → Existing Projects into Workspace**，指向仓库根目录。
3. 导入 `CAN_BLDC_Driver` 工程，选择 **Debug**，然后执行 **Project → Build Project**。
4. 在 `Debug/` 目录找到生成的 ELF 文件。文件名取决于导入的工程名。

工程使用 `STM32F103x6` 器件宏和 `-Os` 优化。[链接脚本](STM32F103C6TX_FLASH.ld)将应用区限制在 30 KiB，并将 Flash 最后两页留给设置。

[CAN_BLDC_Driver.ioc](CAN_BLDC_Driver.ioc)记录外设和引脚配置。构建固件时使用仓库提供的 BSP 和应用层源码。

## 4. 首次上电

1. 不接电机上电，打开串口（115200 8N1，CR/LF），用 `INFO` 查看节点号和极对数。
2. 断电接上电机。确保转子可自由转动，再上电执行 `CAL`。出现 `CAL: OK` 时，方向和电角度零点已经写入 Flash。
3. 功率级关闭时用 `MODE` 选择模式，再用 `EN 1` 使能。`T 1.5`、`V 20`、`P 1.57` 和 `R 1.57` 会选择并使能对应模式，目标依次是 1.5 V、20 rad/s、1.57 rad 和 1.57 rad。

无论 Flash 中保存的默认模式是什么，**复位后功率级始终是关闭的**。

---

## 5. 运行模式

| 值 | 模式 | 目标单位 | 行为 |
|----|------|----------|------|
| 0 | `DISABLED` | - | q 轴电压强制为 0，功率级关闭 |
| 1 | `TORQUE` | V | `voltage.q = target`，直接力矩控制 |
| 2 | `VELOCITY` | rad/s | 转速环 PI（带积分限幅） |
| 3 | `POSITION` | rad | 角度 P → 速度指令 → 速度环 PI（串级） |
| 4 | `RATCHET` | rad | 每隔 `ratchet_step` 一个弹簧-阻尼棘轮格点 |

`app_types.h` 中还预留了 `MOTOR_MODE_VELOCITY_OPEN` / `POSITION_OPEN`，暂未在
串口和 CAN 中开放。

所有运动模式均要求已完成标定且 AS5600 数据有效。力矩模式的目标值为 q 轴电压，单位为伏特。

---

## 6. 串口命令

不区分大小写，参数用空格分隔，以 CR 或 LF 结束，支持退格。

| 命令 | 说明 |
|------|------|
| `HELP` / `?` | 命令列表 |
| `INFO` | 固件、节点号、极对数、标定、限幅、增益、Flash 状态 |
| `STATUS` | 模式、使能、故障、状态字、角度、转速、目标、uq |
| `MODE <0-4>` | 在功率级关闭时选择模式（也接受 `OFF/TORQUE/VELOCITY/POSITION/RATCHET`） |
| `EN <0\|1>` | 使能 / 关闭功率级 |
| `T <V>` | 力矩模式，设置目标电压 |
| `V <rad/s>` | 速度模式，设置目标转速 |
| `P <rad>` | 位置模式，设置目标角度 |
| `R <rad>` | 棘轮模式，移动格点 |
| `STOP` | 停机并锁存，使用 `CLR` 解除 |
| `CAL` | 执行对齐标定 |
| `ZERO` | 在功率级关闭时将当前角度设为零点 |
| `CLR` | 清除锁存故障 |
| `SAVE` | 参数与设备配置写入 Flash |
| `DEFAULTS` | 停机并将出厂默认设置写入 Flash |
| `ID <1-127> [SAVE]` | 修改 CAN 节点地址 |
| `ID?` | 打印节点地址 |
| `POLE <n> [SAVE]` | 设置极对数（1..64） |
| `LIMIT <V> <rad/s> [SAVE]` | 电压 / 转速限幅 |
| `GAIN <kp> <ki> <pos_kp> [SAVE]` | 速度环 PI 与位置环 P |
| `RATCHET <deg> <刚度> <阻尼> [SAVE]` | 棘轮步距角与弹簧参数 |
| `REBOOT` | `NVIC_SystemReset()` |

按键 PA3：短按等效 `STOP`，长按 3 s 等效 `CAL`。

### LED（PC13）

| 现象 | 含义 |
|------|------|
| 常亮 | 功率级已使能 |
| 500 ms 闪烁 | 待机心跳（未使能） |
| 100 ms 闪烁 | 存在锁存故障 |

---

## 7. CAN 协议

经典帧（11 位 ID），8 字节数据，小端，参数范围见 `app_config.h`。

| ID 范围 | 方向 | 用途 |
|---------|------|------|
| `0x000` | 主机 → 全部 | 广播停机并锁存 |
| `0x100` / `0x200` | 主机 → 节点 | 兼容 SimpleFOC 的力矩广播（节点 1-4 / 5-8），仅当 `legacy_enable` 开启 |
| `0x300 + 节点号` | 主机 → 节点 | 命令帧 |
| `0x400 + 节点号` | 节点 → 主机 | 周期反馈（每 10 ms） |
| `0x100 + 节点号`（1–8） | 节点 → 主机 | 旧协议反馈（启用兼容时每 2 ms） |
| `0x500 + 节点号` | 双向 | 配置请求 / 应答 |

命令和配置帧校验和为 d[0] ^ d[1] ^ d[2] ^ d[4] ^ d[5] ^ d[6] ^ d[7]，存放在 d[3]。校验错误的命令帧会丢弃，配置帧返回 CAN_ACK_BAD_CHECKSUM。

### 7.1 命令帧 `0x300 + 节点号`（典型 100 Hz）

| 字节 | 内容 |
|------|------|
| 0 | 模式（0..4） |
| 1 | 标志：0x01 使能、0x02 保存、0x04 清故障、0x08 标定、0x10 置零 |
| 2 | 序号，反馈帧会原样回传 |
| 3 | 校验和 |
| 4..7 | `float32` 目标值，单位由模式决定 |

首次启动运动的命令需置使能标志。有效的 CAN 运动命令刷新 500 ms 看门狗。超时后进入 DISABLED，置 STATUS_OFFLINE，q 轴电压归零，并关闭功率级。后续有效使能命令可以恢复。模式 0 加 SAVE 标志用于停机并保存。SET_MODE 只选择模式。

### 7.2 反馈帧 `0x400 + 节点号`（每 10 ms）

| 字节 | 内容 |
|------|------|
| 0 | 当前模式 |
| 1 | 状态位：0x01 使能、0x02 已标定、0x04 故障、0x08 离线、0x10 运动中、0x20 传感器正常、0x40 标定中 |
| 2 | 故障位：0x01 传感器、0x02 驱动、0x04 过流、0x08 堵转、0x10 预留、0x20 标定、0x40 过压、0x80 停机锁存 |
| 3 | 最近一次被接受的序号 |
| 4..5 | 角度，`int16`，0.01 rad，越界时饱和 |
| 6..7 | 转速，`int16`，0.1 rad/s |

### 7.3 配置帧 `0x500 + 节点号`

请求与应答共用同一 ID。

| 字节 | 请求 | 应答 |
|------|------|------|
| 0 | 命令码 | `命令码 \| 0x80` |
| 1 | 参数 0 | 状态（0 = OK） |
| 2 | 参数 1 | 回显值 |
| 3 | 校验和 | 校验和 |
| 4..7 | 参数负载 | 0 |

| 命令 | 码 | 参数 |
|------|----|------|
| `SET_ID` | 0x01 | `d[1]` 新地址（1..127），`d[2]` = 1 表示持久化 |
| `SET_MODE` | 0x02 | `d[1]` 模式，`d[2]` = 1 表示持久化 |
| `SAVE` | 0x03 | 无 |
| `FACTORY_RESET` | 0x04 | 无，100 ms 后复位 |
| `REBOOT` | 0x05 | 无，100 ms 后复位 |
| `SET_LIMITS` | 0x06 | `u16 d[1..2]` = 电压 × 100，`u16 d[4..5]` = 转速 × 10，`d[6]` = 1 时保存 |
| `SET_GAINS` | 0x07 | `s16 d[1..2]` = kp x100，`s16 d[4..5]` = ki x10，`d[6]` = pos_kp × 10，`d[7]` = 1 时保存 |
| `SET_RATCHET` | 0x08 | `u16 d[1..2]` = 步距 x1000 rad，`u16 d[4..5]` = 刚度 x100，`d[6]` = 阻尼 × 100，`d[7]` = 1 时保存 |
| `ZERO` | 0x09 | 无 |
| `CALIBRATE` | 0x0A | `d[1] = 0x5A`、`d[2] = 0xA5` 作为安全码 |
| `CLEAR_FAULT` | 0x0B | 无 |
| `SET_POLES` | 0x0C | `d[1]` 极对数（1..64），`d[2]` = 1 表示持久化 |

应答状态：0 成功、1 地址非法、2 校验错、3 参数非法、4 Flash 失败、5 忙或条件不满足。

### 7.4 改地址

```text
主机 → 0x501  01 05 01 05 00 00 00 00   将节点号改为 5 并保存
节点 → 0x501  81 00 05 84 00 00 00 00   从旧地址返回应答
```

改址成功后，应答仍从旧地址发送。若持久化失败，节点继续使用旧地址。

### 7.5 兼容旧上位机

legacy_enable 默认开启。1–8 号节点接收 0x100 或 0x200 的电压指令，字节偏移为 2 * ((节点号 - 1) % 4)，数据为有符号 16 位整数，单位 mV。兼容节点在总线允许时每 2 ms 发送 0x100 + 节点号 的 8 字节反馈。前 4 字节为有符号多圈转角 x1000，接着 2 字节为有符号转速 x10，最后 2 字节为零。

---

## 8. Flash 布局

| 区域 | 地址 | 大小 | 内容 |
|------|------|------|------|
| 应用程序 | 0x08000000 | 30 KiB | 固件 |
| 设置日志 | 0x08007800、0x08007C00 | 两个 1 KiB 页 | 电机参数和节点配置 |

功率级关闭后才能写设置。每条记录有校验和及提交标记。写入中断后可继续使用上一条已提交记录。从 1.0 升级时保留旧节点号和调参值，电角度零点需重新 CAL。需要保留旧设置时，烧录只擦写应用区。

---

## 9. 安全设计

* 运行模式须有有效标定和健康的 AS5600。对齐电压为配置限幅的 60%，标定期间仍可由 CAN、串口或按键停机。
* CPU 异常处理会拉低 DRV_EN。独立看门狗在主循环卡死后复位，复位后保持停机锁存，直至执行 CLR。
* 串口 STOP、短按按键与 CAN 广播 0x000 会锁存停机。用 CLR 或 CAN_CFG_CLEAR_FAULT 解除，再发送新的运动指令。MODE 0 和 EN 0 执行普通停机。
* AS5600 检查 I²C 线路、磁场状态和角度。无效采样抑制调制，连续 50 ms 无有效采样后锁存传感器故障。
* 电压限幅为 0.5 V 至 Vbus/sqrt(3)，12 V 供电时上限约 6.93 V。可设转速限幅是 1–400 rad/s。本板为电压控制。驱动、过流、过压状态位为预留。

## 10. 调试建议

* `MOTOR_POLE_PAIRS_DEFAULT` 默认 7（2804 云台电机）。如果电角度明显不对
  （电机抖动不转），先用 `POLE` 确认极对数。
* 速度环：先加大 `kp` 直到响应干脆，再用 `ki` 消除稳态误差。默认
  0.30 / 12.0 适用于 2804 + 6.9 V 限幅。
* 位置环：`pos_kp` 是角度 P 增益，输出为速度指令，3..8 rad/s per rad 比较合适。
* 棘轮：`刚度`（V/rad）与 `阻尼`（V/(rad/s)）构成虚拟棘轮，4.0 / 0.04 配
  15° 步距手感接近机械棘轮。
* `APP_VEL_LPF_ALPHA`（0.25）用于权衡转速估算的噪声与相位滞后。

## 许可证与参考资料

GPL-3.0 许可文本见 [LICENSE](LICENSE)，源码来源及修改说明见 [NOTICE.md](NOTICE.md)。

- [上游 STM32 FOC 固件与 CAN 协议](https://github.com/Skythinker616/foc-wheel-legged-robot/tree/master/stm32-foc)
- [立创 SimpleFOC103 驱动板](https://oshwhub.com/skythinker/simplefoc103)
