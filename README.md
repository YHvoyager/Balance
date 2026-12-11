# Balance —— STM32F103 两轮自平衡小车

基于 **STM32F103C8T6** 的两轮自平衡车固件。核心是一条**倒立摆逆解算**的串级控制链：
`倾角环 → 角速度环 → 逆动力学解算 → 轮速环 → PWM`，外加 WiFi 无线遥控与 50 Hz 遥测输出。

- 主控：STM32F103C8T6（HAL 库 + CubeMX，72 MHz）
- 姿态：MPU6050（I2C1，互补滤波融合）
- 测速：霍尔编码器（A 相 EXTI 边沿 + B 相判向，周期测速）
- 无线：ESP-01S（ESP8266，USART1，自建热点 + 网页遥控）
- 遥测：FireWater 文本协议，50 Hz，DMA 发送

---

## 1. 系统拓扑

```mermaid
flowchart LR
    subgraph PC["浏览器 / 手机"]
        WEB["遥控网页<br/>双摇杆 + 倾角/车速面板"]
    end

    subgraph ESP["ESP-01S (ESP8266)"]
        AP["SoftAP: BalanceCar<br/>WebSocket + UDP"]
    end

    subgraph STM["STM32F103C8T6"]
        U1["USART1 115200<br/>收发文本行"]
        CTRL["控制层<br/>5 ms"]
        MOT["电机层<br/>1 ms"]
        IMU["MPU6050<br/>I2C1 100 kHz"]
        ENC["编码器<br/>EXTI"]
    end

    WEB <-->|WiFi| AP
    AP <-->|UART| U1
    U1 --> CTRL
    IMU --> CTRL
    CTRL --> MOT
    ENC --> MOT
    MOT --> DRV["双 H 桥<br/>TIM2 4 路 PWM 20 kHz"]
    DRV --> WH["左右轮毂电机"]
```

遥控链路和遥测链路走的是**同一条 USART1**：下发的文本命令从 ESP-01S 进来，
50 Hz 的遥测文本从 ESP-01S 出去，网页解析后在面板上显示倾角 / 车速 / 使能状态。
（USART3 已初始化，但当前没有接命令解析器 —— 它的接收字节不会进 `Vofa_FeedByte()`，
想用 USB-TTL 直连调参得自己补一段接收回调。）

> ⚠️ 网页端要求遥测**至少 12 个字段**（它取 `f[0]` 倾角、`f[9]` 使能、`f[11]` 车速），
> 而当前固件只发 7 个字段 → 面板会一直显示 `--`。
> 详见第 8 节"已知问题"。

---

## 2. 硬件

| 项目 | 型号 / 参数 |
| --- | --- |
| 主控 | STM32F103C8T6，72 MHz，64 KB Flash |
| 姿态传感器 | MPU6050，陀螺 ±250 °/s（131 LSB/(°/s)），加速度 ±2 g（16384 LSB/g），DLPF ≈ 94 Hz |
| 电机 | 双轮毂电机，减速比 **1:20.409**，编码器 **13 线**，轮径 **48 mm** |
| 电机驱动 | 双 H 桥，`AIN1/AIN2`、`BIN1/BIN2` 四线**锁相 PWM**（见下文） |
| 无线模块 | ESP-01S（ESP8266，1 MB Flash），已刷 `app/esp01s-balance` 固件（非 AT 指令集），自建热点 + WebSocket :81 + UDP |
| 显示 | SSD1306 OLED（I2C1，代码保留但未启用） |
| 电源 | 2S 锂电池（标称 7.4 V），分压比 2.733，ADC 采样后按 1.009 校准 |

### 引脚分配

| 功能 | 引脚 | 外设 / 模式 | 说明 |
| --- | --- | --- | --- |
| 左轮 AIN1 / AIN2 | PA0 / PA1 | TIM2_CH1 / CH2 | PWM 20 kHz |
| 右轮 BIN1 / BIN2 | PA2 / PA3 | TIM2_CH3 / CH4 | PWM 20 kHz |
| 左轮编码器 A 相 | PB6 | EXTI6（下降沿） | 中断里读 B 相判向 |
| 左轮编码器 B 相 | PB7 | GPIO 输入 | |
| 右轮编码器 A 相 | PA7 | EXTI7（下降沿） | 中断里读 B 相判向 |
| 右轮编码器 B 相 | PA6 | GPIO 输入 | |
| MPU6050 / OLED | PB8 / PB9 | I2C1 100 kHz | AFL 重映射使能 |
| ESP-01S | PA9 / PA10 | USART1 115200 | 与 ESP-01S 的 TX/RX **交叉**接 |
| 备用调试口 | PB10 / PB11 | USART3 115200 | 当前未使用 |
| 电池电压 | PA4 | ADC1_IN4 | 分压后进 ADC |
| KEY1（使能/熄火） | PA12 | EXTI12 下降沿 + 上拉 | 唯一有功能的按键 |
| KEY2 / KEY3 | PA8 / PA11 | EXTI8 / EXTI11 | 已初始化，暂未绑定动作 |
| RGB 指示灯 | PB12 / PB13 / PB14 | GPIO 输出 | 上一版电量指示遗留，当前未使用 |

### 为什么 PWM 用「锁相」而不是「PWM + 方向」

`ForwardDuty_L(d)` 做的是：`CH3 = ARR+1`（常高）、`CH4 = 100-d`。
两个 IN 脚同时被 PWM 驱动、相位相反，H 桥工作在 **locked anti-phase**：
平均电压 = `d% × Vbat`，方向由哪一相占空比更大决定。

好处是不需要额外的方向脚，且低速时电流连续、死区小；
代价是同一桥臂的开关损耗略高。`Brake()` 把四路全拉高（两端同电位 → 短路制动），
`Slide()` 把四路拉 0（两端悬空 → 滑行），这两个就是"刹车/滑行"的实现。

---

## 3. 控制算法

### 3.1 串级结构

```mermaid
flowchart TD
    SP["平衡点设定<br/>-3.8° + 前进前倾量"] --> P1["倾角环 PID<br/>Kp=9.0"]
    TH["融合倾角 θ"] --> P1
    P1 -->|"θ̇_ref"| P2["角速度环 PID<br/>Kp=32.0, 限幅 ±60"]
    GY["Gy 去零偏"] --> P2
    P2 -->|"θ̈_ref"| INV["倒立摆逆解算<br/>ẍ = (g·sinθ − θ̈·lp) / cosθ"]
    TH --> INV
    INV -->|"ẍ_ref"| INT["积分成轮速<br/>ω_ref += ẍ/rw · dt"]
    INT --> P3["轮速环 PID ×2<br/>Kp=0.5, Ki=0.52, 限幅 ±8.4"]
    ENCSP["编码器实测 ω_L / ω_R"] --> P3
    P3 -->|"Ua (V)"| DUTY["duty = Ua / Vbat × 100 %"]
    DUTY --> PWM["TIM2 四路 PWM"]
```

关键在 **逆解算** 这一步：前两级 PID 算出来的是"车身需要多大的角加速度"，
但电机只能控制"轮子转多快"。逆解算把角加速度翻译成小车质心需要的水平加速度
`ẍ`，再积分成轮速设定值 —— 所以倾角环的输出是**轮速**，不是直接给 PWM。

| 参数 | 值 | 位置 |
| --- | --- | --- |
| `lp`（轮心到 MPU 距离） | 0.094 m | `APP_Control.c` |
| `rw`（轮半径） | 0.024 m | `APP_Control.c` |
| `g` | 9.8 m/s² | `APP_Control.c` |
| 机械平衡点 | **-3.8°** | `APP_Control.c:116` |
| 倾角环 | Kp 9.0 / Ki 0 / Kd 0，输出限幅 ±12.57 rad/s | 运行时可调 |
| 角速度环 | Kp 32.0 / Ki 0 / Kd 0，输出限幅 ±60 | 运行时可调 |
| 轮速环 | Kp 0.5 / Ki 0.52 / Kd 0，输出限幅 ±8.4 V | 运行时可调 |

> 积分项与输出共用同一组限幅（`PID_LimitConfig`），所以**没有单独的积分饱和上限**。
> 这是简化设计，代价是 Ki 较大时积分恢复偏慢 —— 调参时优先加 Kp 而不是堆 Ki。

### 3.2 姿态解算

`APP_MPU6050_Proc()`（5 ms）做三件事：

1. 陀螺积分：`pitch_g = pitch + (Gy − Gy_bias) · dt`
2. 加速度计解算：`pitch_a = atan2(Ax, Az)`
3. 互补滤波：`pitch = 0.95238·pitch + 0.04762·pitch_a`

系数 0.95238 对应的等效时间常数约 **0.1 s** —— 对着 MPU6050 的 94 Hz 数字低通来说偏激进，
但实测足够稳；如果车体振动大，把它调大（更信陀螺）会更平滑。

`Gy_bias` 在 `APP_MPU6050_Init()` 里上电采样 200 次取平均（约 0.4 s），
**上电时车必须静止**，否则零偏会把直立环整体顶偏。

### 3.3 保护逻辑

| 保护 | 触发条件 | 动作 |
| --- | --- | --- |
| 倒地断电 | `cos θ < 0.5`（约 \|θ\| > 60°） | 立即 `APP_Motor_Cmd(0)`，清零轮速设定 |
| 熄火 | KEY1 再按一次 | PWM 停止 + `Slide()` + 所有 PID 复位 + 设定值清零 |
| 使能上升沿 | 熄火 → 使能那一拍 | 只复位不输出，避免积分残留导致"一使能就窜" |
| 里程计打滑 | 编码器方向翻转（`Application = ±2`） | 该周期速度返回 0，防止 ±∞ 尖峰 |

熄火时遥测**仍然照常更新**（传感器快照放在使能判断之前），
所以网页上看到的是一条"平直但不冻结"的曲线 —— 这是刻意为之，
否则熄火后曲线会变成死线，容易误判成"链路断了"。

---

## 4. 通信协议

统一 **USART1 / 115200 / 8N1 / 文本行**，一行一条命令，以 `\n` 结尾（`\r` 自动忽略）。
单行上限 63 字节，超长整行丢弃并计数。

### 4.1 下行（PC → 车）

| 命令 | 格式 | 范围 | 说明 |
| --- | --- | --- | --- |
| 运动 | `move <turn> <move>` | 各 -100 ~ +100 | `turn` 正 = 右转（左轮 +、右轮 −）；`move` 正 = 前进 |
| 倾角环 | `A kp=.. ki=.. kd=..` | 0 ~ 1000 | 在线整定，立即生效并复位积分 |
| 角速度环 | `G kp=.. ki=.. kd=..` | 0 ~ 1000 | 同上 |
| 左轮速环 | `L kp=.. ki=.. kd=..` | 0 ~ 1000 | 同上 |
| 右轮速环 | `R kp=.. ki=.. kd=..` | 0 ~ 1000 | 同上 |

`move` 的物理换算：`turn = 100` → 左右轮速差 **8 rad/s**；`move = 100` → 平衡点前压 **3°**。

⚠️ **`move` 是加速度指令，不是速度指令**。给一个固定值车会持续加速，松杆回到 0 才会停。
想要定速巡航得再加一个速度环（`app/patches/` 里有一版未合入的实现）。

越界参数**整条丢弃**而不是截断 —— 截断会让车悄悄跑到边界值，操作者会以为是"没收到命令"。

> ⚠️ **当前固件没有"失联自动停车"**。`move` 是保持型的：最后一条指令会被一直执行，
> WiFi 断了、手机熄屏了，车不会自己停。网页上那句"断连 0.4 秒后自动停车"是
> 速度环版本的实现（见 `app/patches/`），**这个分支里并没有**。
> 正式上车前建议在 `APP_RemotePID_Proc()` 里加一个超时：记录最后一条 `move` 的时刻，
> 超过 400 ms 没更新就 `APP_Control_SetTurnDiff(0)` + `SetMovePitch(0)`。

### 4.2 上行（车 → PC）

FireWater 格式，50 Hz，DMA 发送，3 位小数：

```
bal:pitch_deg,gyro_dps,theta_dot_ref,theta_dot_dot_ref,omega_ref,omega_L,omega_R\n
```

| 通道 | 含义 |
| --- | --- |
| 0 | 融合倾角（°）—— 倾角环输入 |
| 1 | Gy 去零偏（°/s）—— 角速度环输入 |
| 2 | 倾角环输出 `θ̇_ref` |
| 3 | 角速度环输出 `θ̈_ref` |
| 4 | 轮速设定 `ω_ref`（rad/s） |
| 5 | 左轮实测（rad/s） |
| 6 | 右轮实测（rad/s） |

有效数据率取决于 `baud / 单行字节数`：约 56 字节/行 @115200 ≈ 250 行/s 上限，
当前 50 Hz 有充足余量。发送走 `HAL_UART_Transmit_DMA`，
控制环不会被阻塞；如果上一帧还没发完就直接跳过本帧（不会排队堆积）。

---

## 5. 目录结构

```
Balance/
├── Core/
│   ├── Inc/APP/            # 应用层头文件（每个模块一个 APP_xxx.h）
│   ├── Src/APP/            # 应用层实现
│   │   ├── APP_Control.c   # ★ 串级控制 + 逆解算 + 保护逻辑
│   │   ├── APP_Motor_Control.c  # 轮速环、PWM 输出、使能/刹车/滑行
│   │   ├── APP_Encoder.c   # EXTI 测速（周期法，rad/s）
│   │   ├── APP_MPU6050.c   # 姿态采集 + 互补滤波 + 零偏标定
│   │   ├── APP_PID.c       # 通用 PID（变设定值、积分限幅、输出限幅）
│   │   ├── APP_Bat.c       # 电池电压采样（8 次平均）+ 校准
│   │   ├── APP_RemotePID.c # 串口命令解析（运动 + 在线整定）
│   │   ├── Vofa.c          # FireWater 组包 + 行队列 + 自写 ftoa/atof
│   │   ├── ESP01S.c        # USART1 ReceiveToIdle DMA 收 + 重新武装
│   │   └── APP_PWM.c       # PWM 启停 / 占空比反算
│   ├── Src/main.c          # 主循环调度 + 50 Hz 遥测
│   └── Src/tim.c/usart.c/i2c.c/adc.c/gpio.c/dma.c   # CubeMX 生成
├── app/
│   ├── esp01s-balance/     # ESP-01S 固件（PlatformIO：AP + WebSocket + UDP）
│   ├── web/index.html      # 遥控网页源码，由 tools/embed_page.py 编进固件
│   ├── tools/              # 网页内嵌脚本、遥测抓取脚本
│   └── patches/            # 未合入的设计补丁（速度环版本）
├── MDK-ARM/                # Keil5 MDK 工程（主用构建方式）
├── CMakeLists.txt          # CubeMX 生成的 CMake 工程（可选）
└── Balance.ioc             # CubeMX 工程文件
```

应用层一律 `APP_xxx_Init()` / `APP_xxx_Proc()` 成对出现，
`Proc` 内部第一行用 `PERIODIC(ms)` 做软定时（见 `Core/Inc/task.h`），
主循环无阻塞地轮询所有模块。

### 各任务周期

| 模块 | 周期 | 备注 |
| --- | --- | --- |
| `APP_Motor_Proc` | 1 ms | 轮速环，最内环，优先级最高 |
| `APP_Control_Proc` | 5 ms | 倾角/角速度环 + 逆解算（200 Hz） |
| `APP_MPU6050_Proc` | 5 ms | 采样与滤波，与上一项同频 |
| `APP_Bat_Get_Proc` | 10 ms | 8 次过采样求平均 |
| `KEY_Proc` | 10 ms | 中断记时戳 + 20 ms 消抖 |
| `SendData_Proc` | 20 ms | 遥测 50 Hz |

---

## 6. 构建与烧录

### 6.1 固件（Keil5 MDK，主用）

用 Keil 打开 `MDK-ARM/Balance.uvprojx`，选 STM32F103C8 器件，`F7` 编译、`F8` 下载。
依赖 `Keil.STM32F1xx_DFP` 器件包。

### 6.2 固件（CMake + Ninja，可选）

```bash
# 需要 arm-none-eabi-gcc 在 PATH 中
cmake --preset Debug
cmake --build build/Debug
```

工具链文件在 `cmake/gcc-arm-none-eabi.cmake`。

### 6.3 ESP-01S 无线桥

```bash
# GPIO0 拉低（接 GND）→ 上电进入下载模式 → 烧录 → 松开 GPIO0 → 重新上电
pio run -d app/esp01s-balance -t upload
```

烧完模块会开热点 **BalanceCar**，手机连上后打开模块的网页即可遥控
（网页只有摇杆和状态面板，**没有**调参输入框；在线整定走 `A/G/L/R` 文本命令）。
`app/web/index.html` 改动后需要重新生成 `web_page.h`：

```bash
python app/tools/embed_page.py
```

---

## 7. 上电与调参流程

1. **先把车架起来**（轮子离地）或扶住，再上电 —— 上电瞬间要做陀螺零偏标定，
   车必须静止不动，否则平衡点整体偏。
2. 按 **KEY1** 使能。使能第一拍只复位不输出，是正常现象。
3. 把车摆到接近直立（机械平衡点 ≈ **-3.8°**），松手，观察是否收敛。
4. 调参顺序：**先角速度环 G，再倾角环 A，最后轮速环 L/R**。
   - `G` 太软 → 车身晃、跟不住；太硬 → 高频抖动 + 电机啸叫。
   - `A` 决定"回正力度"，太大会前后大幅摆动。
   - `L/R` 只影响速度跟随，**不要**用它去补直立问题。
5. 任意时刻按 KEY1 熄火，电机立即断电并滑行。

调参命令只能走 **USART1**（也就是 ESP-01S 那条链路）——`Vofa_FeedByte()` 只在
USART1 的接收回调里被调用。USART3 虽然初始化了但没接解析器，想用 USB-TTL 直连调参，
需要自己把 `USART3` 的接收回调也接到 `Vofa_FeedByte()` 上。

```
A kp=9.0 ki=0 kd=0
G kp=32 ki=0 kd=0
move 0 30
```

---

## 8. 已知问题 / 待办

- [ ] **`app/` 里的 ESP-01S 固件 + 网页是"速度环版本"的产物，和当前 `Core/` 没对齐**：
  - 网页解析 12 个遥测字段（`f[0]` 倾角 / `f[9]` 使能 / `f[11]` 车速），当前固件只发 7 个 →
    面板全部显示 `--`；
  - 网页下发的是 `(速度,转向)` 形式的摇杆帧，而当前 `APP_RemotePID.c` 只认 `move <turn> <move>`
    —— ESP-01S 固件里到底转发哪一种，需要和 `app/esp01s-balance/src/main.cpp` 对照确认。
  - 想让无线链路真正跑通，得先把这三者（固件 / ESP 桥 / 网页）统一成同一版协议。
- [ ] **没有失联保护**：`move` 指令是保持型的，遥控断开后车会继续执行最后一条指令（见 4.1）。
- [ ] **`app/tools/capture_telemetry.py` 的通道表是 14 通道旧版**，当前固件只发 7 通道，
      直接跑会把所有行判为"字段不足"丢弃。用之前先把 `COLUMNS` 改成第 4.2 节的 7 个。
- [ ] `move` 只有开环差速 + 平衡点前压，没有速度环，长按会持续加速（见 `app/patches/`）。
- [ ] 转弯没有陀螺闭环，靠左右轮速差开环实现；陀螺零点稍有误差时闭环会"纠正不存在的转动"，
      所以这一版**故意**保持开环。
- [ ] OLED 显示代码在 `main.c` 中已注释，RGB 指示灯未接逻辑；`USART3` 已初始化未使用。
- [ ] `test/` 是本机的整份工程实验快照，**不入库**（已在 `.gitignore` 排除）。
- [ ] `*.bak` / `*.bak_vofa` / `*.su` 是历史残留文件，可以清理。

---

## 9. 安全提示

- 调试时**务必**把车架起或扶稳，失控时轮子扭矩足以打伤手指。
- **无线遥控没有失联保护**，测试移动指令时保持车在可断电范围内，随时准备按 KEY1。
- 修改 `APP_Control.c` 里的 `lp` / `rw` 前先量准，这两个常数直接决定逆解算的增益。
- 电池低压时 `duty = Ua/Vbat` 会自然放大，电压掉到 6.8 V 以下建议停止调试。
