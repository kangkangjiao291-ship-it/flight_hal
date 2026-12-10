# j_Flight — 基于 STM32F103 的四轴无人机

一套从零手写的四轴飞行器代码：**飞控端（Flight_hal）+ 遥控器端（remote_hal）** 两个独立的 STM32 工程，主控都是 STM32F103C8T6，跑 FreeRTOS，用自己定帧格式的 2.4G 半双工无线链路通信。

姿态解算用 MPU6050 六轴数据 + 四元数互补滤波，控制用串级 PID，定高用 VL53L1X 激光测距，电机是四路 PWM + 有刷电机，电源由 IP5305T 移动电源方案供电（MCU 模拟按键开关机）。

> ⚠️ 这是学习/验证性质的自制飞控，不是商品级产品。代码里没有失效保护冗余、没有地理围栏、没有低电量强制降落。**第一次试飞请务必拆桨或固定机体调参，不要在人员密集处上电起飞。**

---

## 目录

- [1. 仓库结构](#1-仓库结构)
- [2. 硬件平台](#2-硬件平台)
- [3. 软件分层](#3-软件分层)
- [4. FreeRTOS 任务划分](#4-freertos-任务划分)
- [5. 状态机](#5-状态机)
- [6. 无线通信协议](#6-无线通信协议)
- [7. 控制算法](#7-控制算法)
- [8. 引脚与外设分配](#8-引脚与外设分配)
- [9. 编译与烧录](#9-编译与烧录)
- [10. 上手操作流程](#10-上手操作流程)
- [11. 已知问题与改进方向](#11-已知问题与改进方向)

---

## 1. 仓库结构

```
j_Flight/
├── Flight_hal/                    # 飞控端工程（STM32F103C8T6）
│   ├── Flight_hal.ioc             # CubeMX 配置（6.11.1 生成）
│   ├── Core/
│   │   ├── Inc/                   # HAL 生成的引脚/外设头文件（main.h 里有全部引脚宏）
│   │   └── Src/                   # main.c、gpio.c、tim.c、spi.c、i2c.c、adc.c、usart.c…
│   ├── MDK-ARM/
│   │   ├── Flight_hal.uvprojx     # Keil 工程（实际编译入口）
│   │   ├── application/           # 应用层：任务、飞行控制、数据收发
│   │   ├── common/                # 通用层：PID、滤波、IMU 解算、调试串口、协议枚举
│   │   ├── interface/             # 硬件接口层：电机、LED、MPU6050、SI24R1、电池 ADC、IP5305T
│   │   │   └── fix_height/        # VL53L1X 官方 Ultra Lite Driver + 平台适配
│   │   ├── freertos/              # FreeRTOS 源码（含 portablr/port.c、heap_4.c）
│   │   └── RTE/                   # Keil RTE 配置
│   └── Drivers/                   # STM32F1 HAL 库 + CMSIS
├── remote_hal/                    # 遥控器端工程（STM32F103C8T6）
│   ├── remote_hal.ioc
│   ├── Core/                      # 同上，ADC 走 DMA 四通道
│   └── MDK-ARM/
│       ├── remote_hal.uvprojx     # Keil 工程
│       ├── application/           # 任务、摇杆/按键处理、打包发送、OLED 显示
│       ├── common/                # 调试串口、小工具
│       ├── interface/             # 摇杆、按键、SI24R1、IP5305T
│       │   └── oled/              # OLED 驱动 + 字库
│       └── freertos/              # 同一份 FreeRTOS 源码
├── FreeRTOSv202212.01/            # FreeRTOS 官方原始包（未参与编译，备查）
├── stm32_无人机.eprj2              # 另一套 IDE 的工程索引（SQLite 格式），日常不用
└── stm32_无人机.eprj_backup
```

> 日常开发只认两个 `.uvprojx`。根目录那两个 `.eprj2` 是别的工具留下的工程库，删了不影响编译。

---

## 2. 硬件平台

| 项目 | 飞控端 | 遥控器端 |
|---|---|---|
| 主控 | STM32F103C8T6（Cortex-M3，64KB Flash / 20KB RAM，LQFP48） | 同左 |
| 时钟 | HSE 8MHz × PLL9 = 72MHz，APB1 36MHz，APB2 72MHz | 同左 |
| 姿态传感器 | MPU6050（I2C1，±2g / ±2000°/s） | — |
| 测距 | VL53L1X（I2C2，地址 0x52，XSHUT 复位） | — |
| 无线 | SI24R1（nRF24L01 兼容，SPI1，2Mbps，CH40，7dBm） | 同左 |
| 输入 | — | 4 路模拟摇杆（ADC + DMA）+ 6 个按键 |
| 输出 | 4 路 PWM（TIM1/TIM2/TIM3/TIM4），18kHz，占空比 0~1000 | 0.96" OLED（软件 SPI） |
| 电源 | IP5305T 方案，MCU 用 GPIO 模拟按键开机/双击关机 | 同左 |
| 电池检测 | ADC1_IN9（PB1），分压比 1/2 | — |
| 调试串口 | USART2，115200 | USART1，115200 |

---

## 3. 软件分层

两个工程结构一致，从下往上四层，不要跨层调用：

1. **Core**（CubeMX 生成）：HAL 初始化、中断向量、`main()`。改引脚/外设请回 `.ioc` 重新生成，别手改这些文件。
2. **interface**（硬件接口层）：一个外设一个文件，向上只暴露 `int_xxx_xxx()` 这类函数，不管业务逻辑。换硬件只改这一层。
3. **common**（通用算法/配置层）：PID、滤波、IMU 解算、调试打印、状态枚举。纯算法，不碰 GPIO。
4. **application**（应用层）：FreeRTOS 任务、状态机、数据打包解析。业务逻辑全在这里。

`main()` 只做三件事：初始化外设 → `INT_SI24R1_Init()` → `App_freeRTOS_Start()`，之后进 `while(1) { __WFI(); }` 空转省电，所有逻辑交给任务。

---

## 4. FreeRTOS 任务划分

FreeRTOS 是**手动集成**的（源码放在 `MDK-ARM/freertos/`，没有走 CubeMX），内核版本 FreeRTOSv202212.01，`heap_4`，堆 12KB，Tick 1000Hz，5 级优先级，抢占式调度。

### 飞控端

| 任务 | 优先级 | 周期 | 职责 |
|---|---|---|---|
| `com_task` | 4 | 10ms | 收遥控数据 → 处理链路状态/关机/飞行状态 → 回传电池电压 |
| `power_task` | 4 | 10s 或任务通知 | 每 10s 拉一次 IP5305T 电源键防止自动关机；收到通知则执行关机 |
| `motor_task` | 3 | 6ms | 读 MPU6050 → 算欧拉角 → 串级 PID → 混控 → 写 4 路 PWM |
| `led_task` | 1 | 100ms | 前两灯显示链路，后两灯显示飞行状态 |

任务间通信全用**直接任务通知**，没有用队列和信号量：

- 遥控器发来关机指令 → `com_task` 里 `xTaskNotifyGive(power_task_handle)` → 电源任务被唤醒即关机。没通知时 `ulTaskNotifyTake` 超时返回 0，走"重新开机保持"分支。
- 进入 `FAIL` 状态后电机逐周期降速，降到 0 时 `motor_task` 通知 `com_task`，`com_task` 用 `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)` 卡住，等这个通知到了才把状态切回 `idle`。

### 遥控器端

| 任务 | 优先级 | 周期 | 职责 |
|---|---|---|---|
| `power_task` | 4 | 10s | 同上，保持供电 |
| `com_task` | 3 | 10ms | 打包 17 字节发出去，再切接收等飞控回传电压 |
| `key_task` | 2 | 20ms | 扫按键：微调、关机、定高、长按校准 |
| `joystick_task` | 2 | 20ms | ADC 摇杆值换算 0~1000、减零偏、加微调、限幅 |
| `oled_task` | 1 | 200ms | 刷屏：图标、信道、电压、四通道条形图 |

摇杆任务和按键任务同优先级且都写 `Remote_data`，所以摇杆处理里用 `taskENTER_CRITICAL()` 包住，`com_task` 清零 `shutdown/fix_height` 时用 `portENTER_CRITICAL()`，避免打包到一半被改。

---

## 5. 状态机

### 5.1 飞行状态（`FLIGHT_STATUS`，定义在 `common/com_config.h`）

```
        解锁成功
  idle ──────────► normal ◄──────► FIX_height
   ▲                 │  │              │
   │                 │  └── 遥控失联 ───┤
   │                 └──── 遥控失联 ────┘
   │                        │
   └──── 电机降到 0 ◄──── FAIL
```

| 状态 | 电机输出 | 后两灯 |
|---|---|---|
| `idle` | 强制 4 路 PWM = 0 | 0.5s 慢闪 |
| `normal` | 油门 + 三轴 PID 混控 | 0.2s 快闪 |
| `FIX_height` | 同上 + 定高 PID | 常亮 |
| `FAIL` | 每 6ms 各减 2，减到 0 才回 idle | 全灭 |

### 5.2 油门解锁状态机（`THR_STATUS`）

防误触设计，必须按顺序做完才解锁，中途松手会退回 `FREE`：

1. `FREE` → 油门推到 **≥900** 进 `max`，记时间；
2. `max` → 油门回落到 <900 时检查：高位**停留超过 1s** 才进 `leave_max`，不足 1s 直接退回 `FREE`；
3. `leave_max` → 油门拉到 **≤100** 进 `min`，记时间；
4. `min` → 低油门**保持超过 1s** 才进 `unlock`（期间油门回到 100 以上就退回 `FREE`）；
5. `unlock` → 飞行状态 `idle → normal`，同时把油门状态机复位成 `FREE`。

### 5.3 链路判定

`com_task` 每 10ms 调一次 `App_receive_data()`，返回值 0 = 收包校验通过，1 = 失败。连续失败达到 `MAX_RETRY_COUNT`（10 次，即约 100ms）就置 `REMOTE_DISCONNECTED`，飞行中直接进 `FAIL` 缓慢停桨。成功收到一包立即恢复 `REMOTE_CONNECTED` 并清零计数。

---

## 6. 无线通信协议

SI24R1 配置：地址 `0x0A 0x01 0x05 0x0E 0x01`（5 字节），射频信道 40（2.440GHz），速率 2Mbps，发射功率 7dBm，16 位 CRC，自动应答开启，自动重发 10 次，载荷固定 17 字节。**两端配置必须完全一致，改一端等于断链。**

帧格式（遥控 → 飞控，大端）：

| 字节 | 字段 | 说明 |
|---|---|---|
| 0 | `'J'` (0x4A) | 帧头 1，兼作寻址标识，防止收到别的设备数据 |
| 1 | `'h'` (0x68) | 帧头 2 |
| 2 | `'K'` (0x4B) | 帧头 3 |
| 3~4 | `thr` | 油门，0~1000 |
| 5~6 | `yaw` | 偏航，500 为中位 |
| 7~8 | `pit` | 俯仰，500 为中位 |
| 9~10 | `rol` | 横滚，500 为中位 |
| 11 | `shutdown` | 1 = 请求关机（遥控端发完立即清零，单次触发） |
| 12 | `fix_height` | 1 = 切换定高开/关（同样单次触发） |
| 13~16 | `sum` | 字节 0~12 的累加和，大端 32 位 |

飞控侧校验顺序：先查 `strlen` 非 0（`memset` 后没收到数据则全 0）→ 查 3 字节帧头 → 查 4 字节校验和。任一不过直接返回 1，不会污染 `remote_data`。

回传方向（飞控 → 遥控）没有帧结构，直接把 `sprintf("%.2f", 电池电压)` 得到的 ASCII 字符串（如 `"3.98"`）作为 17 字节载荷发出去，遥控端 `post_buff` 直接当字符串丢给 OLED 显示。所以电压回传上限受 17 字节缓冲限制，别往这里塞别的格式。

半双工时序：两端平时都在 RX（`ce_High`），谁发谁切 TX 发完立刻切回 RX。飞控是**收到包才回传**，遥控是**发完立刻等回包**，靠 10ms 的固定周期错开，撞包概率靠自动重发兜住。

---

## 7. 控制算法

### 7.1 姿态解算（`common/com.imu.c`）

Mahony 互补滤波 + 四元数，一阶龙格库塔更新，`dt = 0.006`（对应 6ms 控制周期）：

- 陀螺仪：`4000/65536`（即 2000/32768）换算成 °/s，对应 ±2000°/s 量程；
- 加速度：与四元数推出的重力方向做叉积，`Kp = 0.8`、`Ki = 0.0003` 补偿陀螺零漂；
- 输出：`pit = asin(...)`、`rol = atan2f(...)`，`yaw` 直接对 Z 轴角速度积分（角速度绝对值 <0.5°/s 时视为噪声不积分，防止静止漂移）。

解算前有两道预处理（`com_filter.c`）：

- **角速度**走一阶低通，`alpha = 0.15`（越小越平滑，但相位滞后越大）；
- **加速度**走卡尔曼（`Q = 0.02`、`R = 0.543`），因为加速度抖动比陀螺严重得多。

### 7.2 串级 PID（`App_flight.c`）

外环角度、内环角速度，外环输出直接当内环目标值。积分项和微分项都按 `PID_PERIOD = 0.006` 折算。

| 环 | 参数 | Kp | Ki | Kd |
|---|---|---|---|---|
| 俯仰外环 | `pit_pid` | -7.0 | 0 | 0 |
| 俯仰内环（Y 角速度） | `gyro_y_pid` | 3.0 | 0 | 0.5 |
| 横滚外环 | `rol_pid` | -7.0 | 0 | 0 |
| 横滚内环（X 角速度） | `gyro_x_pid` | 3.0 | 0 | 0.5 |
| 偏航外环 | `yaw_pid` | -3.0 | 0 | 0 |
| 偏航内环（Z 角速度） | `gyro_z_pid` | -5.0 | 0 | 0 |
| 定高 | `fix_height_pid` | -0.6 | 0 | -0.2 |

摇杆量程映射：`desire = (摇杆值 - 500) / 50`，即摇杆打满对应 ±10° 目标角；内环测量值 `gyro * 2000 / 32768` 换算成 °/s。

### 7.3 混控（X 型四轴）

```
左上 = thr + gyro_y - gyro_x + clamp(gyro_z, ±100)
左下 = thr - gyro_y - gyro_x - clamp(gyro_z, ±100)
右上 = thr + gyro_y + gyro_x - clamp(gyro_z, ±100)
右下 = thr - gyro_y + gyro_x + clamp(gyro_z, ±100)
```

四路结果统一限幅到 **0~700**；另外 `thr < 50` 时强制四路全 0，作为"油门到底必停"的软件保险。

### 7.4 定高

VL53L1X 配 Long 模式、测距周期 20ms。按下定高键时把**当前测得的距离锁存为目标高度**（`fix_height`），之后每 4 个控制周期（24ms）算一次 PID，输出叠加到四路电机上（四路同加，所以是纯升降）。再按一次定高键回到 `normal`。

---

## 8. 引脚与外设分配

### 8.1 飞控端（Flight_hal）

| 引脚 | 功能 | 说明 |
|---|---|---|
| PA1 | TIM2_CH2 | 右上电机 PWM |
| PA10 | TIM1_CH3 | 右下电机 PWM |
| PB4 | TIM3_CH1 | 左上电机 PWM |
| PB9 | TIM4_CH4 | 左下电机 PWM |
| PA13 / PA14 | SWDIO / SWCLK | 下载调试（SWD） |
| PA2 / PA3 | USART2 TX / RX | 调试串口，115200，`printf` 重定向到此 |
| PA5 / PA6 / PA7 | SPI1 SCK / MISO / MOSI | SI24R1 |
| PA4 | GPIO 输出 | SI24R1 CSN（软件片选，低有效） |
| PA8 | GPIO 输出 | SI24R1 CE（RX 模式拉高） |
| PB6 / PB7 | I2C1 SCL / SDA | MPU6050（0x68） |
| PB10 / PB11 | I2C2 SCL / SDA | VL53L1X（0x52） |
| PB12 | GPIO 输出 | VL53L1X XSHUT（低电平复位） |
| PB1 | ADC1_IN9 | 电池电压采样（分压 1/2，连续转换） |
| PB5 | GPIO 输出 | 电池采样使能（低有效） |
| PB2 | GPIO 输出 | IP5305T 电源键模拟 |
| PA12 / PA11 | GPIO 输出 | LED1（左上）/ LED2（右上），**低电平点亮** |
| PB15 / PB14 | GPIO 输出 | LED3（右下）/ LED4（左下），低电平点亮 |

### 8.2 遥控器端（remote_hal）

| 引脚 | 功能 | 说明 |
|---|---|---|
| PA1 | ADC1_IN1 | 油门摇杆 thr |
| PA6 | ADC1_IN6 | 偏航摇杆 yaw |
| PA2 | ADC1_IN2 | 俯仰摇杆 pit |
| PA3 | ADC1_IN3 | 横滚摇杆 rol |
| PA9 / PA10 | USART1 TX / RX | 调试串口，115200 |
| PB3 / PB4 / PB5 | SPI1 SCK / MISO / MOSI | SI24R1（PB3/PB4 为 JTAG 引脚，需关 JTAG 只留 SWD） |
| PA15 | GPIO 输出 | SI24R1 CSN |
| PB7 | GPIO 输出 | SI24R1 CE |
| PB2 / PB10 / PB11 / PB12 / PB13 / PB14 | GPIO 输入 | 按键：左 X / 右 X / 上 / 右 / 左 / 下（内部上拉，低有效） |
| PB15 | GPIO 输出 | IP5305T 电源键模拟 |
| PA4 / PB1 / PB0 | GPIO 输出 | OLED CS / DC / RST |
| PA7 / PA5 | GPIO 输出 | OLED SDIN / SCLK（软件 SPI） |

ADC 四通道由 `DMA1_Channel1` 循环搬运到 `adc_buff[4]`，顺序就是 thr → yaw → pit → rol，**改 `.ioc` 里的转换顺序一定要同步改 `int_joystick.c` 的下标**，否则摇杆串位。

---

## 9. 编译与烧录

环境：**Keil MDK 5**（工程由 STM32CubeMX 6.11.1 生成，工具链标记 MDK-ARM V5.32，器件包 STM32Cube FW_F1 V1.8.6）。需要装 `Keil.STM32F1xx_DFP` 器件支持包。

1. 打开 `Flight_hal/MDK-ARM/Flight_hal.uvprojx`，`Rebuild`，确认 0 error；
2. 用 ST-Link（SWD：PA13/PA14 + GND + 3V3）下载到飞控板，**下载后按一下复位**（代码不会自动重启）；
3. 打开 `remote_hal/MDK-ARM/remote_hal.uvprojx`，同样流程烧进遥控器；
4. 调试看串口：飞控 USART2、遥控 USART1，都是 115200-8-N-1，上电应分别打印 `Hello World` 和 `Hello remote`。

想改外设配置，用 CubeMX 打开对应的 `.ioc`，改完重新生成，注意 `KeepUserCode=true`，用户代码段（`USER CODE BEGIN/END`）之外的改动会被覆盖。

---

## 10. 上手操作流程

1. **遥控器先上电**。摇杆全部回中，长按「右 X」键 1 秒以上做零偏校准（内部采 10 次求平均），OLED 上四条应回中；
2. **飞控上电**。IP5305T 会自动开机并由 `power_task` 每 10s 补一次按键保持供电；
3. **看灯判断状态**：左上 + 右上常亮 = 链路正常；左下 + 右下 0.5s 慢闪 = 待机（`idle`）；
4. **解锁**：油门推满（>900）保持 1 秒以上 → 拉回 → 拉到最低（≤100）保持 1 秒以上，后两灯转为 0.2s 快闪即解锁成功，此时推油门电机才转；
5. **定高**：飞行中短按「右 X」，后两灯常亮表示锁定当前高度；再按一次取消；
6. **微调**：上下键调俯仰、左右键调横滚，每次 ±10（即 ±0.2°），校准后清零；
7. **关机**：遥控端按「左 X」发关机指令（飞控双击电源键断电），或者直接长按电源键。

OLED 显示：第一行图标，第二行信道号 + 飞控回传电压，第三行 THR/ROL 条形图，第四行 PIT/YAW 条形图。

---

## 11. 已知问题与改进方向

按优先级排列，都是读代码能直接看出来的，不是猜测：

1. **`App_flight_motor_process()` 的 `case normal` 缺 `break`**（`App_flight.c` 约第 136 行）。`normal` 会穿透执行 `FIX_height` 分支，导致正常飞行时也叠加 `fix_height_pid.output`。只要定高过一次，这个 PID 的 `output` 就残留着旧值，普通飞行会被莫名抬升/压低。**这是当前最该先修的一条。**
2. **电机限幅 0~700 与 `int_motor_set_speed()` 里 `speed > 1000` 的判断不一致**，而且 `speed` 是 `int16_t`，混控中间结果溢出 `int16_t` 时判断会失效。要么统一成 0~1000，要么把中间量算成 `int32_t` 再限幅。
3. **`case FAIL` 只降速、没有超时兜底**。如果电机因某种原因已经为 0 而通知丢失，状态机会永远卡在 `FAIL`。
4. **链路失联直接停桨，没有"悬停缓冲"**。四轴失联瞬间掉高很危险，实际产品一般是先缓降或原地悬停几秒再降落。
5. **`com_task` 在 `FAIL` 时阻塞在 `ulTaskNotifyTake(pdTRUE, portMAX_DELAY)`**，这期间通信完全中断（虽然此时确实已失联），但恢复链路后要等 `FAIL` 处理完才能重新收包，重连体验差。建议改成带超时的 `portMAX_DELAY` 替代方案。
6. **两个工程的通信任务都用 `vTaskDelay()` 而不是 `vTaskDelayUntil()`**，周期会随执行时间漂移，10ms 名义周期实际更长，半双工时序余量被吃掉。
7. **`App_receive_data()` 里用 `strlen()` 判断收包成败**，依赖 `memset` 后全 0 的前提；如果第一次收到的是全 0 数据（不可能但脆弱），或者后续改动破坏了这个前提，就会出现误判。建议直接用 `Int_SI24R1_RxPacket` 的返回值判定。
8. **`int_SI24R1.h` 声明的 `Int_SI24R1_WRITE_REG()` 在 .c 里实现名是 `Int_SI24R1_Write_Reg()`**（大小写不一致），谁按头文件调用谁链接报错。
9. **缺少低电量保护**：电压只回传显示，没有触发降落。
10. **参数全是硬编码**：PID、滤波系数、摇杆死区都写死在结构体初始化里，换机体必须重新整定；建议抽成一张 `flight_param.h` 集中管理，方便对比调参。
11. **FreeRTOS 堆 12KB + 4 个 128 words 的任务栈**，在 20KB RAM 的 C8T6 上余量很紧，加功能前先看 `xPortGetFreeHeapSize()`。
12. **目录名拼写**：`freertos/portablr/`（应为 `portable`），不影响编译，但容易让后来者找不到 port 层。
13. Git 仓库只有一个初始提交，没有开发过程记录；后续改动建议按功能拆提交，方便回滚。

---

*本 README 由 AI 通读当前仓库的源码、`.ioc` 和 Keil 工程后整理，引脚、参数、任务周期均以代码为准；若与实物板子不一致，以实测为准，欢迎直接改这份文档。*
