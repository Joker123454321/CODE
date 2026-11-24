# 校赛三轮差速车 —— 控制组代码说明

> 适用平台：NEUQ STM32F407VET6 开源库（EIDE + ARMCC5 / AC5）
> 依据文档：《校赛控制组_引脚配置与模块分工》（2025-10-24 原理图）、《NEUQ智能车实验室_校赛赛题说明（初版）》
> 本版范围：**串级 PID + 电机驱动 + 编码器测速 + 轮速闭环 + 巡线 + 十字 + 环岛 + 160 cm 断路**
> M1：视觉口换成 `comm/` 的 29 字节二进制协议，打通反向 TYPE=03 圈数回传（第 5 节）
> M2：状态机拆成 **Mode × Element × Motion** 三层 + 元素表驱动（第 6 节）
> M3：外环换成 **纯追踪 + 曲率前馈 + 延迟补偿 + 曲率限速**；差速饱和改"先保 ω 再降 v"；外环进中断（第 3 节）
> 明确不做：三色路障绕行、6×6 数独求解、软件盲盒（数据接口已到位，见第 8 节）
>
> **设计原则：外设一律用 `NEUQ_lib` 的封装，库没提供的（速度里程换算、差速解算、赛道状态机、协议解析）才自己写。**

---

## 1. 库模块 ↔ 本工程对应关系

| 用到库的哪个模块 | 库函数 / 全局量 | 本工程谁在用 | 干什么 |
|------------------|-----------------|--------------|--------|
| `NEUQ_PWM` | `NEUQ_PWM_init / NEUQ_PWM_set_duty` | `motor.c`、`board_io.c` | 左右电机 PWM（TIM8_CH1/PC6、TIM2_CH3/PA2）、蜂鸣器（TIM1_CH3/PE13） |
| `NEUQ_Encoder` | `NEUQ_Encoder_init / Read / Clear` | `encoder.c` | TIM4(左)/TIM3(右) 正交编码器，四倍频 |
| `NEUQ_GPIO` | `NEUQ_GPIO_init / write / read / toggle` | `motor.c`（方向脚）、`board_io.c`（按键、灯） | 所有普通 IO |
| `NEUQ_ADC` | `adc_init / adc_mean_filter_convert` | `board_io.c` | 电池采样 PA3 / ADC1_IN3 |
| `NEUQ_PIT` | `NEUQ_PIT_init_ms(PIT_CH1, 10)` | `control.c` | TIM6 10 ms 控制节拍 |
| `NEUQ_Uart` | `NEUQ_Uart_init / write_* / Enable_RX_Interrupt` | `comm.c` | 视觉 UART_3、无线 UART_0 |
| `NEUQ_PID` | `pid_value` + `Unclipped_Positional_PID` | `line_follow.c`（外环、航向环） | 偏差→ω、yaw 误差→ω |
| `NEUQ_PID` | `IncrementalPID` + `IncrementalPID_Update`，全局 `stra_speed_wheel_1/2` | `wheel_speed.c`（内环） | 左右轮速 PI → PWM 增量 |
| `NEUQ_MPU6050` | `NEUQ_MPU6050_init / read_data / gyro_transition` | `imu.c` | 航向积分（I2C3） |
| `NEUQ_Debug / Delay` | `NEUQ_Debug_init / NEUQ_Delay_*` | `control.c`、`imu.c` | printf 重定向、延时 |

**库没有、由本工程实现的部分**（这些是赛题逻辑，库里本来就没有对应模块）：

| 文件 | 为什么必须自己写 |
|------|------------------|
| `encoder.c` 的速度/里程换算 | 库只给"位置"（相对 0x7FFF），没有 cm/s 和里程 |
| `chassis.c` | 差速解算 `vL = v - Bω/2`、加速度限幅 |
| `race.c` | 赛道状态机（十字/环岛/断路判据） |
| `comm.c` 的行解析 | 库只做字节收发，没有协议帧解析 |
| `line_follow.c` 的增益调度/限幅 | 库给的是定参数 PID，速度调度、ω 限幅是赛道逻辑 |
| `alarm.c` / `control.c` | 故障码、调度顺序 |

### 文件清单

| 文件 | 职责 | 关键接口 |
|------|------|----------|
| `board_config.h` | **唯一的引脚/几何/参数真相**，引脚全部用库的枚举 | — |
| `motor.c/h` | `NEUQ_PWM`+`NEUQ_GPIO`：有符号量 → 方向 + 占空比 | `Motor_Init/Motor_Set` |
| `encoder.c/h` | `NEUQ_Encoder` + 位置差分 → 轮速/里程 | `Encoder_Update(dt)/Encoder_GetSpeedL()` |
| `wheel_speed.c/h` | **内环**：库 `IncrementalPID` 两侧独立 PI | `WheelSpeed_Update()/WheelSpeed_SetTargets()` |
| `chassis.c/h` | 差速解算 + **差速饱和回退（先保 ω 再降 v）** + 目标加速度限幅 | `Chassis_Split/Chassis_Apply` |
| `pursuit.c/h` | **M3 纯追踪**：延迟补偿 → κ → 曲率限速 → 前馈 ω → 角速度环 | `Pursuit_Step/Pursuit_Reset` |
| `motion.c/h` | **M2 运动原语层**：`PATH / YAW_HOLD / STOP`，唯一的 (v, ω) 出口 | `Motion_FollowPath/Motion_YawHold/Motion_Stop` |
| `line_follow.c/h` | 保航向 PID（`YAW_HOLD` 用）+ `PURSUIT_ENABLE=0` 时的旧外环兜底 | `LineFeed_YawHold/LineFeed_UpdateScaled` |
| `comm.c/h` | 视觉帧解析（UART_3，二进制 29 B）+ 无线调参（UART_0）+ VOFA 波形 + TYPE=03 反馈；接收缓冲用库的 `NEUQ_FIFO` | `Comm_Poll/Comm_GetVision/Comm_GetPoint/Comm_SendFeedback` |
| `gl_protocol.h/.c` | **协议层**：帧编解码 + CRC16/CCITT-FALSE + 字节流解析（滑窗纠错） | `gl_wire_*` |
| `gl_vision_receiver.h/.c` | **协议层**：新鲜度（接收超时 + age_ms）+ seq 去重 | `gl_vision_receiver_*` |
| `gl_feedback_protocol.h/.c` | **协议层**：反向 TYPE=03 编码 | `gl_feedback_*` |
| `imu.c/h` | 陀螺航向积分 + 静止零偏自校准 + **加速度计重力/倾角自检** | `IMU_GetYawRad/IMU_GetYawRate/IMU_GetTiltDeg` |
| `race.c/h` | **决策层**：Mode × Element × Motion，元素表驱动 | `Race_Update(dt)` / `Race_GetMode/Element` |
| `board_io.c/h` | `NEUQ_GPIO`+`NEUQ_PWM`+`NEUQ_ADC`：按键、灯、蜂鸣器、电池 | `BoardIO_WasPressed` |
| `alarm.c/h` | 故障码、闪烁与蜂鸣、触发停车 | `Alarm_Raise/Alarm_IsActive` |
| `control.c/h` | 顶层调度：初始化顺序、10 ms 中断、主循环 | `Control_Init/Control_TickIsr/Control_Loop` |

接入点（已改好）：
- `User/NEUQ_Main.c` → `User_Main()` 只调 `Control_Init()` + `Control_Loop()`
- `User/NEUQ_Interrupts.c` → `NEUQ_PIT_1_CALLBACK()` 跑 10 ms 轮速闭环；`TS_UART_0/3_RX_CALLBACK()` 只收字节

---

## 2. 引脚与资源（与硬件组核对用）

| 功能 | STM32 引脚 | 库的枚举写法 | 代码位置 |
|------|-----------|--------------|----------|
| 左电机 PWM | **PC6** | `TIM8_CH1_PC6`（`PWM_Ports_ENUM`） | `MOTOR_L_PWM_PORT` |
| 左电机方向 | **PC7** | `PC7`（`GPIO_Ports_ENUM`） | `MOTOR_L_DIR_PORT` |
| 右电机 PWM | **PA2** | `TIM2_CH3_PA2` | `MOTOR_R_PWM_PORT` |
| 右电机方向 | **PA5** | `PA5` | `MOTOR_R_DIR_PORT` |
| 左编码器 A/B | **PB6 / PB7** | `Encoder_TIM4_PhaseA_PB6 / PhaseB_PB7` | `ENC_L_*` |
| 右编码器 A/B | **PA6 / PA7** | `Encoder_TIM3_PhaseA_PA6 / PhaseB_PA7` | `ENC_R_*` |
| 视觉（香橙派） | **PC10 TX / PC11 RX** | `UART_3`（UART4），115200 | `COMM_VISION_UART` |
| 无线 / VOFA | **PA9 / PA10** | `UART_0`（USART1），115200 | `COMM_DEBUG_UART` |
| MPU6050 | **PA8 SCL / PC9 SDA** | `Hard_IIC_3` | `imu.c` |
| 发车键 SW3 | **PE7** | `PE7` | `KEY_START_PORT` |
| 备用键 SW8/SW5/SW9 | **PE8 / PE9 / PE10** | `PE8/PE9/PE10`（AUX1 作急停） | `KEY_AUX*_PORT` |
| 蜂鸣器 | **PE13** | `TIM1_CH3_PE13` | `BUZZER_PWM_PORT` |
| 状态灯 LED3~6 | **PD8 / PD10 / PD12 / PD14** | `PD8/PD10/PD12/PD14` | `LED_*_PORT` |
| 电池采样 | **PA3** | `ADC1_CH3_PA3`（12 bit） | `BATTERY_ADC_CH` |
| 控制节拍 | 芯片内部 | `PIT_CH1`（TIM6） | `NEUQ_PIT_init_ms` |

> **重要**：CubeMX 模板把 PA5/PA6/PA7 配给了 SPI1、PB6/PB7 配给了 I2C1，但生成的 `main.c` 里
> **没有任何 `MX_xxx_Init()` 调用**，所以运行期这几个外设并没有被初始化，库函数重新配置 GPIO 不会冲突。
> 如果以后有人把 CubeMX 生成的 `MX_SPI1_Init()` 之类加回来，会与本工程抢引脚，**必须删掉**。

---

## 3. 控制结构：纯追踪（外环）+ 轮速环（内环）

```
 图像组预瞄点 (xP, yP)[mm] + age_ms
        │
        ▼  pursuit.c ——— 外环，严格 100 Hz（TIM6 中断里）
  ┌──────────────────────────────────────────────────────────────┐
  │ 1) 延迟补偿：用车体在 age 内的平移 v·Δt 和旋转 ω·Δt，        │
  │              把预瞄点重新表达到"当前车体系"                   │
  │ 2) 曲率     ：κ = 2·yP' / (xP'² + yP'²)          [1/m]       │
  │ 3) 曲率限速 ：v = min(v_nom, √(a_lat·100 / κ))    [cm/s]     │
  │ 4) 前馈     ：ω_ff = (v/100)·κ                   [rad/s]     │
  │ 5) 角速度环 ：ω = ω_ff + Kp·(ω_ff-ω_meas) + Ki∫  ← 用陀螺阻尼 │
  │ 6) ω 限幅   ：|ω| ≤ a_lat/v 且 ≤ OMEGA_MAX                   │
  └──────────────────────────────────────────────────────────────┘
        │ (v, ω)
        ▼  chassis.c ——— 差速饱和回退：先保 ω，再降 v
  vL = v - B·ω/2 ,  vR = v + B·ω/2      （饱和时按 |ω| 反推允许的 v）
        │
        ▼  wheel_speed.c ——— 内环，同节拍 100 Hz
  库 IncrementalPID：Δpwm = Kp·Δe + Ki·e → pwm += Δpwm → 限幅
        │
        ▼  motor.c → NEUQ_PWM_set_duty + 方向脚
           encoder.c ← NEUQ_Encoder_Read 位置差分（反馈）
```

**为什么这样分**
- **外环管"往哪走"**：几何 + 前馈。视觉 40~100 Hz，本身慢，所以**能前馈的全前馈**，
  PID 只修残差（`ω_ff` 由曲率直接算出，弯道不用等积分建立）。
- **内环管"走多快"**：轮速 → 占空比，10 ms，把电池电压、地面摩擦、左右电机差异全吃掉。
- **两个环同一个节拍**：`CONTROL_RACE_IN_ISR=1` 时 `Race_Update` 就在 TIM6 中断里，
  顺序是 `测速 → 决策/纯追踪 → 轮速环`，外环不会被主循环的串口打印拖出抖动。

**M3 相比 M1 的四处关键改动**

| 改动 | 原来 | 现在 | 为什么 |
|------|------|------|--------|
| 控制律 | `dev → PID → ω`（纯反馈） | `κ → ω_ff` + 角速度环 | 前馈让弯道不用等积分；反馈只修模型误差 |
| 延迟 | 完全没处理 | 用 `age_ms + 本地间隔` 把预瞄点预测到当前时刻 | 110 cm/s × 40 ms = **4.4 cm**，比任何滤波误差都大 |
| 限速 | 按 `|dev|` 分段降速 | 按 `κ` 连续限速 `√(a_lat/κ)` | 按偏差降速是**滞后**的；按曲率是前瞻的 |
| 差速饱和 | 逐侧限幅（ω 被悄悄改小） | **先保 ω，再降 v** | 逐侧限幅会让转弯半径变大，环岛/绕障"转不过去" |

**`PURSUIT_ENABLE = 0` 的退路**：`board_config.h` 里把这个开关改 0，
外环立刻退回旧的"dev → 库 PID → ω"（`line_follow.c` 原样保留），代码不用回滚。
比赛现场若发现图像组换了坐标系或标定不对，这是最快的止损手段。

**内环（`wheel_speed.c`，库 `IncrementalPID`）**
- 直接用库里为直道速度环准备的全局 `stra_speed_wheel_1`（左）/ `stra_speed_wheel_2`（右），
  用 `Ipid_parameters_setting()` 初始化，再把库写死的 `max_delta_pwm(6000)` 改成本车的 1200。
- 库没管、本文件补上的两点：**输出顶到限幅就丢掉同向增量**（抗饱和）、**目标为 0 且已停住时清状态**（防抖）。
- 目标由外环"成对"写入，`__disable_irq()` 极短临界区，避免中断读到"一新一旧"的一对目标。

### 3.1 为什么不用加速度计修正航向

`NEUQ_MPU6050_read_data()` 一次 I2C 读 **14 字节**，加速度三轴本来就跟着回来了
（`mpu6050_acc_x/y/z`），所以"加加速度计"的成本近乎为零。**但加进来也修不了 yaw**：

- 加速度计测的是**比力**（重力 + 线加速度），它给的是**重力方向**，也就是 roll/pitch；
  绕竖直轴的转动（yaw）在没有磁力计 / 双天线 GNSS 时**物理上不可观测**。
- 在这个场景里硬做互补滤波还会**主动引入错误**：环岛上侧向加速度可达
  3.2 m/s² ≈ 0.33 g，滤波会把它当成 `arctan(0.33) ≈ 18°` 的倾斜，
  "修正"出一个根本不存在的姿态角，反过来污染航向。

真正能纠 yaw 的是**赛道几何**：直道时预瞄点方位角 `atan2(yP, xP)` 就是一个连续的
航向观测，比等稀疏的 AprilTag 强得多（M3 已经把这个量算出来了，接进航向环是 M4 的事）。

那加速度计用来干什么（本版已经接的 + 待接的）：

| 用途 | 状态 | 说明 |
|------|------|------|
| **安装/水平自检** | **已接** | 上电标定时顺便测重力方向 → `IMU_GetTiltDeg()`。IMU 装歪、车没放平、垫了东西会让所有角度静默偏移，这是唯一零成本能发现它的办法；无线 `S` 命令末尾的 `G<倾角>` 就是它 |
| **打滑/推头检测** | 待接 | 纵向加速度与编码器不一致 = 轮子空转/抱死；侧向加速度与 `v·ω` 不一致 = 推头/甩尾。可用来动态修正 `LAT_ACC_MAX_CM_S2`（现在是拍脑袋的常数）。**接之前必须先标轴向映射**：把车往前推，看哪个轴读正 |
| 修正 yaw | **不做** | 见上面两条，物理上不可能 |
### ⚠ 库 PID 的"逐拍"口径（调参必读）

库的 `pid_value` 不是标准的每秒口径：

```
Ek_total += Ek            ← 不乘 dt
D 项     = Kd × (Ek-Ek1)  ← 不除 dt
```

在 10 ms 节拍下换算关系是：

| 你想要的口径 | 填进库的值 |
|--------------|-----------|
| `Ki = 0.9`（每秒） | `LINE_KI_BASE = 0.009` |
| `Kd = 0.06`（每秒） | `LINE_KD_BASE = 6.0` |
| `Kd = 0.35`（每秒，航向阻尼） | `YAW_KD = 35.0` |

`board_config.h` 里给的都是**换算后的库口径**，注释标了等效"每秒"值，照着注释理解就行。

---

## 4. 上电自检与首次联调顺序（务必按这个顺序）

1. **不要装车**：只上电，听蜂鸣器"滴"一声 → `Control_Init()` 跑通。
2. **看灯**：LED1 心跳闪（250 ms）、LED2 亮表示收到视觉帧。
3. **架空试转**：把 `board_config.h` 的 `WHEEL_LOOP_ENABLE` 临时改 0（开环），
   在 VOFA 里看 `Motor_GetLeftCmd/RightCmd`，确认：给正数 → 两轮都**向前**转。
   - 某轮反转 → 对调该侧 `MOTOR_x_DIR_FWD` 的 `GPIO_High/GPIO_Low`；
   - 编码器读数与转向相反 → 把该侧 `ENC_x_SIGN` 改成 `-1`。
4. **编码器标定**：架空，手转轮子整 10 圈，读 `Encoder_GetCntL()`，`ENC_L_COUNTS_PER_REV = 计数/10`。
5. **内环闭环**：`WHEEL_LOOP_ENABLE` 改回 1，`WHEEL_KP=0, WHEEL_KI=0.8` 起步，
   VOFA 看"目标轮速/实测轮速"两条曲线同速跟随，再逐步加 `WHEEL_KP`（先把 Ki 调到 2~3，再加 Kp）。
6. **底盘验收四组指令**：两轮同速直行、只给左轮、只给右轮、全部归零 —— 看是否跑偏、停得住。
7. **模拟视觉**：用串口助手按第 5 节的 **29 字节二进制帧**造假帧
   （`PROTOCOL.md` §6 有三组可直接复制的十六进制对拍数据），
   验证巡线方向与十字/环岛/断路的状态切换。
8. **装摄像头**后再定增益、帧率、触发距离。

---

## 5. 与图像组的接口（**这是硬约定，改协议要双方同意**）

物理层：UART4，PC10=STM32_TX，PC11=STM32_RX，**115200 8N1**，共地。

帧格式以 `comm/PROTOCOL.md` 为准（29 字节二进制，TYPE=01）。协议实现是**本工程自己的**
源文件（图像组一次性交付后迁入，见 `comm/README.md`）：

```text
CODE/gl_protocol.h/.c            帧编解码 + CRC16/CCITT-FALSE + 字节流解析（含滑窗纠错）
CODE/gl_vision_receiver.h/.c     新鲜度（接收超时 + age_ms）+ seq 去重
CODE/gl_feedback_protocol.h/.c   反向 TYPE=03 运动/圈数回传
```

> ⚠ **文件在 `CODE/` 不等于可以随便改**：这三个文件的帧结构、字段顺序、坐标符号
> 仍然是两端共同约定。任何会改变线上字节的修改（加字段、改语义、调顺序）
> **必须同时通知图像组并更新 `comm/PROTOCOL.md`**，否则现场对不上而且两边都不报错。

| 方向 | 帧 | 内容 |
|------|----|------|
| 派 → 车 | TYPE=01，29 B | 预瞄点 xP/yP(mm，后轴坐标) + gap/cross/circle 状态 + 路障颜色/状态/标志/侧向/限速/距离/停稳时长 + age_ms |
| 车 → 派 | TYPE=03，24 B | 圈数 lap + 里程 mm + 航向 mrad + 车速 mmps + 采样年龄 |

关键约定：

- **坐标**：xP 前向、yP 左向，都是"后轴中点 → 预瞄点"，单位 mm；只有 `flags.bit0=1` 才有 P。
- **age_ms**：相机帧开始到串口首次写出的毫秒数，`FFFF` = 未知、`FFFE` = 过旧。
  车侧新鲜度 = 本地接收间隔 + age_ms < `VISION_TIMEOUT_MS`（120 ms）。
- **停车优先级**：`obstacle_flags.STOP` 一律执行；`BLOCKED` **只在 `ACTIVE=1` 时**执行
  ——否则图像侧一个瞬时的 BLOCKED 就能把正常的一圈停死。
- **圈数必须回传**：图像侧路障状态机的 `RED_BRAKE`/`RED_WAIT` 需要"第几圈"，
  而这个量只有主板有。`control.c` 的 `control_send_feedback()` 以 50 Hz 发 TYPE=03。
- **dev 只是兼容量**：`comm.c` 把 yP 换算成旧外环要的归一化偏差
  `dev = -yP × 100 / 225`（车偏左为正，225 mm = 半赛道宽）。
  M3 换成纯追踪（`kappa = 2·yP/(xP²+yP²)`）后 dev 只作调试量。

**已废弃、不要再用**：ASCII `V,<dev>,<flags>,<seq>`、TYPE=02 两包配对、
19/20/21/28 字节帧。

### 5.1 状态位是怎么来的（`VisionFrame.flags`）

`race.c` / `line_follow.c` 还在用旧的 `VISION_FLAG_*`，但它们**不再由图像组直接给**，
而是 `comm.c` 从二进制帧映射出来的：

| 位 | 由什么映射 |
|----|-----------|  
| `VALID` | `flags.bit0`（P 有效） |
| `LINE` | P 有效 **且** 不在断路盲区 |
| `CROSS` | `cross_state != CROSS_NONE` |
| `RING_IN` | `circle_state != CIRCLE_NONE` |
| `RING_OUT` | `circle_state ∈ {LEFT_OUT, RIGHT_OUT, LEFT_END, RIGHT_END}` |
| `GAP` | `gap_state ∈ {CROSSING, EXIT_CONFIRM}` |
| `STOP` | `obstacle_flags.STOP`，或（`ACTIVE` 且 `speed_limit==0`），或（`ACTIVE` 且 `BLOCKED`） |

---

## 6. 决策层：Mode × Element × Motion 三层

M2 把原来的一维 `switch(state)` 拆成三层，**每一层只回答一个问题**：

| 层 | 回答什么 | 代码 | 种类 |
|----|----------|------|------|
| **Mode** | 车现在处于哪个运行阶段？ | `race.c` 的 `RACE_MODE_*` | INIT / WAIT / RUN / STOP / FINISH |
| **Element** | 车正在过什么几何元素？ | `race.c` 的 `k_ops_*` 表 | LINE / CROSS / RING / GAP |
| **Motion** | 这一拍该怎么打舵？ | `motion.c` | PATH / YAW_HOLD / STOP |

**为什么要拆**：原来的 `switch` 里"元素"和"运动方式"是混在一起的 ——
`CROSS` 和 `GAP` 其实用的是**同一个**运动原语（保航向直行），却写成两个状态；
"第二圈"只是速度策略不同，却要复制一遍状态；再加黄障/红障/数独/盲盒，
`2 圈 × N 元素 × 3 相位` 会直接把 `switch` 撑爆。

**Mode（运行阶段）**

| Mode | 进入 | 行为 | 离开 |
|------|------|------|------|
| `WAIT` | 上电 / `Race_Init()` | 目标 0，LED1 心跳、LED2=视觉在线 | 按发车键（且视觉就绪，除非 `RACE_REQUIRE_VISION=0`） |
| `RUN` | 发车 | 按当前 Element 分派 | 里程到一圈 / STOP 标志 / 急停 / 报警 |
| `STOP` | 上述任一 | 目标 0，等实测轮速 < 1.5 cm/s 持续 500 ms | → `FINISH`（有报警时停在 STOP 等人工） |
| `FINISH` | 停稳 | 目标 0，LED1 常亮，蜂鸣 300 ms | 再按发车键 → 复位 |

**Element（表驱动，`race.c` 的 `ElemOps`）**

每个元素 = `{ 进入谓词, 进入动作, 单拍逻辑, 超时, 最大里程, 失败兜底 }`：

| Element | 进入条件 | 单拍逻辑（Motion） | 正常退出 | 兜底（**由表统一执行**） |
|---------|----------|--------------------|----------|--------------------------|
| `LINE` | 发车 / 元素结束 | `PATH`（纯追踪）+ 元素识别 + 圈数 | 识别到下面的元素 / 里程到一圈 / STOP 标志 / 丢线超时 | — |
| `CROSS` | `CROSS` 标志持续 40 ms 且距上个元素 > 40 cm | `YAW_HOLD`（锁航向，"盲过"） | 跑够 `CROSS_MIN_CM` 且重新看到 LINE 持续 40 ms | 跑满 `CROSS_MAX_CM`(130 cm) → 回 LINE，不报警 |
| `RING` | `RING_IN` 标志持续 40 ms | 进环 18 cm → 沿环（κ 增益 0.85）→ 出环 22 cm | 累计转角 ≥ 320° 且看到 LINE | `RING_MAX_TIME_MS`(12 s) → 蜂鸣 + 回 LINE |
| `GAP` | `GAP` 标志持续 30 ms（或里程兜底） | `YAW_HOLD`，`V_GAP_CM_S` | 跑够 `GAP_TRAVEL_LEN_CM`(192 cm) 且视觉恢复 LINE | 跑满 `GAP_MAX_CM`(240 cm) → `ALARM_GAP_TIMEOUT` + 停车 |

**优先级**：`GAP > CROSS > RING`（`k_priority[]`）。断路最优先，因为一旦进了断路，
其它标志都不可信。

**为什么把超时/最大里程放到表里统一执行**：M1 时这段逻辑散在四个状态函数里，
新增元素极容易漏写兜底。现在元素函数**只写正常逻辑**，"转不够/跑过头"由表统一处理，
回归测试里专门有一项（第 11 项）验证"环岛转不够 320° 也会在 12 s 时退出且不报警"。

**对外仍然是旧的 `RaceState`**：`Race_GetState()` 是上面三层的**投影**
（Mode RUN → 当前元素；其余 Mode → 对应的旧状态），所以 VOFA、无线 `S` 命令、
以前的调试脚本都不用改。

**丢线三级处理**（`LINE` 元素内）：

1. `age ≤ 180 ms`：沿用最后一帧预瞄点继续跑，降速到 `V_RECOVER_CM_S`；
2. `180 ms < age ≤ 1200 ms`：锁定丢失瞬间的航向，`YAW_HOLD` 低速找线；
3. `age > 1200 ms`：`ALARM_VISION_LOST` + 停车。

**为什么十字必须"盲过"**：十字处视觉会同时看到两条白线，预瞄点必然跳变，这时打舵就是
"十字走错"，所以十字段一律 `YAW_HOLD`，靠里程 + "重新看到正常赛道"两个条件退出。

**环岛方向**：用进环瞬间的 `dev` 符号决定（`dev>0` → 右转/顺时针）。
累计转角用**逐拍累加**（`s_ring_progress`），不能用 `wrap_pi(当前-入环)` 直接相减——
转过 180° 后差值会被卷回负值，永远到不了 320°（这个坑是回归测试抓出来的）。
如果实测方向反了，改 `ring_enter()` 里 `s_ring_sign` 的取值即可。

---

## 7. 调参与调试手段

### 7.1 无线命令（USART1，115200）

| 命令 | 作用 |
|------|------|
| `P,v,140` | 巡线基础速度改 140 cm/s（曲率限速仍会在弯里自动往下压） |
| `P,p,1.3` | 外环 Kp 倍数（**仅 `PURSUIT_ENABLE=0` 时生效**） |
| `P,i,0.8` | 外环 Ki 倍数（同上） |
| `P,d,1.5` | 外环 Kd 倍数（同上） |
| `S` | 回传一行状态：`ST,<状态>,L<圈>,D<里程>,T<圈时>,V<视觉帧数>,A<故障码>,G<倾角>` |
| `R` | 复位到等待发车（清报警） |

> 纯追踪没有"Kp 倍数"这个概念了：它的增益是几何量（曲率）+ 曲率限速 + 角速度环，
> 现场要调的是 `board_config.h` 里的 `PURSUIT_*` 和 `LAT_ACC_MAX_CM_S2`。

### 7.2 VOFA+ JustFloat（USART1）

`Comm_SendJustFloat()` 每 50 ms 发一帧 **12 通道**，VOFA+ 选 **JustFloat** 协议，通道顺序：

| ch | 含义 |
|----|------|
| 0 / 1 | 左轮 目标轮速 / 实测轮速（cm/s） |
| 2 / 3 | 右轮 目标轮速 / 实测轮速（cm/s） |
| 4 | 视觉偏差 dev（由 yP 换算，仅调试参考） |
| 5 | 实际下发 ω（rad/s，已含饱和回退） |
| 6 | 航向 yaw（rad） |
| 7 | 投影状态（0~7 对应 `Race_StateName`） |
| 8 / 9 | 预瞄点 xP / yP（mm） |
| 10 | 规划曲率 κ（1/m） |
| 11 | 曲率限速 `v_limit`（cm/s） |

**调纯追踪看哪三条**：`ch10 κ` 与 `ch8 xP` 一起看能算出理论 ω；`ch5` 是实际下发的 ω；
`ch11` 若长期贴着 `ch0/ch2` 说明限速在起作用（车在弯里被压速），属于正常。

### 7.3 灯与蜂鸣器

| 现象 | 含义 |
|------|------|
| LED1 250 ms 闪 | `WAIT_START`，等发车 |
| LED1 常亮 | `FINISH`，跑完停稳 |
| LED2 亮 | 视觉帧正在刷新 |
| LED3 亮 | 正在跑（LINE/CROSS/RING/GAP） |
| LED4 快闪 2 s 后慢闪 | 有故障码，蜂鸣器每秒短鸣 |
| 短鸣 40 ms | 进入元素（十字/环岛/断路） |
| 长鸣 400 ms | 发车被拒（视觉未就绪） |

### 7.4 参数在哪改

全部在 `board_config.h`，按小节组织：

- **几何**：`WHEEL_DIAMETER_CM`、`TRACK_WIDTH_CM`、`ENC_x_COUNTS_PER_REV`
- **速度**：`V_LINE/V_CURVE/V_CROSS/V_RING/V_GAP_CM_S`、`LAT_ACC_MAX_CM_S2`、`ACC_LIMIT_CM_S2`
- **纯追踪（M3）**：`PURSUIT_ENABLE`（退路开关）、`PURSUIT_LOOKAHEAD_MIN_CM`、
  `PURSUIT_KAPPA_MAX`、`PURSUIT_LATENCY_MAX_MS`、`PURSUIT_RATE_KP/KI/I_MAX`、`RING_PATH_GAIN`
- **旧外环（仅 `PURSUIT_ENABLE=0`）**：`LINE_KP_BASE`、`LINE_KI_BASE`、`LINE_KD_BASE`、`LINE_V_REF_CM_S`
- **内环**：`WHEEL_KP`、`WHEEL_KI`、`WHEEL_DELTA_MAX`
- **元素**：`CROSS_MIN_CM/CROSS_MAX_CM`、`RING_*`、`GAP_*`、`ELEMENT_MIN_GAP_CM`
- **调度**：`CONTROL_RACE_IN_ISR`（外环进不进中断）、`FEEDBACK_PERIOD_MS`、`DEBUG_STREAM_CHANNELS`

### 7.5 纯追踪现场调参顺序（重要）

1. **先确认几何**：架空，给固定 ω，看实测 yaw_rate 是否等于 ω（`Chassis_Apply` 的差速关系）。
   差太多说明 `TRACK_WIDTH_CM` 标定错，纯追踪会一直在补一个恒定的偏差。
2. **再确认 `age_ms`**：VOFA 里 ch8/ch9 应该有数据；若 `dev` 与 `yP` 符号不是相反，
   说明坐标约定反了（先改 `VISION_DEV_INVERT` 或找图像组）。
3. **`PURSUIT_RATE_LOOP_ENABLE` 先关掉**（=0），只用纯前馈跑一圈：
   如果车在弯道里"欠转"（切内道），说明 `κ` 的增益不够 —— 那通常是图像给的 xP 偏大，
   或者 `TRACK_WIDTH_CM` 偏大。
4. **打开角速度环**，先把 `PURSUIT_RATE_KP` 从 0.2 起，`KI` 保持 0；
   等车在弯里不再"画龙"再加 `KI`（0.3 起，注意积分限幅 `I_MAX`）。
5. **最后调 `LAT_ACC_MAX_CM_S2`**：它就是"允许多大的侧向加速度"，
   直接决定弯道能跑多快。先给 250 保守值，逐步加到开始打滑为止再退 20%。

---

## 8. 已知取舍 / TODO

1. **PWM 频率 8.4 kHz（不是 20 kHz）**：这是 `NEUQ_PWM_init` 能给出的最高常用频率。
   库的预分频 = `84MHz/(freq×10000)`，`freq=20000` 时整除得 0，再 `−1` 会变成 `0xFFFF`，
   实际输出只剩几 Hz。`freq=8400` 时 TIM2 预分频 0、TIM8 预分频 1，两边都正好 84 MHz/10000。
   8.4 kHz 对直流电机完全够用，若以后想上更高频率，得先改库的 `NEUQ_PWM_init`。
2. **三色路障（未做控制，但数据已到位）**：现版本对路障一律"直接通过"。
   - 绿障：规则一致；黄障：会被判 10 s 罚时（规则要求绕行）；红障：第一圈忽略，第二圈停 5 s 未做。
   - 路障的颜色/状态/侧向/限速/停稳时长/距离**已经在 `VisionFrame` 里**。
   - M2/M3 之后加路障很轻：在 `race.c` 的 `ElemOps` 表里加两项
     （`RACE_ELEMENT_BUMP_Y` / `RACE_ELEMENT_BUMP_R`），运动用 `PATH`（Frenet 偏移）
     或新增一个 `MOTION_VISUAL_SERVO` 原语即可，不用碰 Mode 和调度。
3. **6×6 数独 / 软件盲盒（未做）**：`RACE_MODE_STOP` 之后留了 `#if RACE_RUN_SECOND_LAP` 的钩子。
   注意赛题原文是"**跑完全程并停车后**"才拼接求解，跑动中只需采集，不要在车上做求解。
4. **环岛进环方向判据**基于 `dev` 符号，第一次实测必须盯着看，反了改一个符号（第 6 节）。
5. **电池分压比** `BATTERY_DIV_RATIO=11.0` 是估计值，按实物电阻改；不确定就把 `BATTERY_CHECK_ENABLE` 置 0。
6. **底盘几何默认值**（轮径 6.5 cm、轮距 15 cm、编码器 1560 计数/圈）都是**待标定占位值**。
7. **对库做了一处最小修改**：`NEUQ_lib_APP/NEUQ_PID.c` 补了 `#include <math.h>`。
   原因：该文件用了 `fmaxf/fminf` 但没有包含 `math.h`，C99 模式下会报"隐式声明"。
   逻辑一行未改，只加了一条 include（已在该文件里注明）。
8. **纯追踪依赖 `math.h` 的 `cosf/sinf/sqrtf/fabsf`**：AC5 + microlib 会正常链接数学库，
   但如果发现代码体积突然大了几 KB，多半是浮点数学库被拉进来了，属正常。

---

## 9. 常见问题排查

| 现象 | 排查顺序 |
|------|----------|
| 上电电机自转 | 先看 `MOTOR_x_DIR_FWD`；再确认 `Motor_Init()` 末尾 `Motor_Stop()` 生效；PWM 引脚是否被其它外设占用 |
| 有 PWM 但轮子不转 | 死区补偿 `MOTOR_DEADZONE` 调大；电池电压；驱动板使能脚（本版未接 `nFAULT`/`MOTOR_ARM`） |
| 电机啸叫 | 8.4 kHz 的开关声，属正常；要更安静得改库的 PWM 实现 |
| 轮速反馈一直是 0 | 编码器 5V 供电、A/B 相是否接反、`ENC_x_SIGN`、示波器看 TIM3/TIM4 计数器是否变化 |
| 轮速正负不对 | 推车向前，`Encoder_GetSpeedL/R` 应为正；否则改 `ENC_x_SIGN` |
| 速度上不去/来回抖 | 先降 `WHEEL_KP` 再降 `WHEEL_KI`；看 VOFA 目标/实测曲线是不是发散 |
| 巡线画龙（纯追踪） | 先关 `PURSUIT_RATE_LOOP_ENABLE` 确认是前馈问题还是角速度环问题；降 `PURSUIT_RATE_KP`；把 `PURSUIT_LATENCY_MAX_MS` 里的 `age` 换算核一遍 |
| 弯道切内道 | `TRACK_WIDTH_CM` 标定偏大，或图像 xP 偏大；也可降 `LAT_ACC_MAX_CM_S2` 让弯里更慢 |
| 弯里"转不过去" | 看 `(vL+vR)/2` 是否被差速饱和压低了（`Chassis_Apply` 的保 ω 回退）；若 `need = \|ω\|·B/2 > SPEED_MAX`，说明要么降速、要么别要求那么大的 ω |
| 只有怠速才走直线，一加速就偏 | 典型的**没做延迟补偿**或 `age_ms` 单位错（应是 ms 不是 s）；看 VOFA ch8/ch9 与 ch5 的相位关系 |
| 旧外环仍然想用 | `PURSUIT_ENABLE=0` 重编译，外环回到 `dev → 库 PID`（`LINE_*` 参数生效） |
| 十字后找不到线 | `CROSS_MAX_CM` 太小，或视觉 `LINE` 标志恢复太慢 |
| 断路跑偏 | 陀螺没校准（`IMU_IsReady()` 是否为 1）、`IMU_RATE_SIGN`、`YAW_KP` |
| 视觉帧收不到 | 共地、TX/RX 交叉、波特率、PA9/PA10 是否被无线模块占用、`Comm_VisionIsFresh()` |
| 航向总是偏、左右不对称 | 先发 `S` 看末尾的 `G<倾角>`：正常平放应 < 5°，偏大说明 IMU 装歪/车没放平（这会静默偏掉所有角度） |

---

## 10. 编译

EIDE（VS Code）打开工程，目标 `NEUQ_STM32F407VET6_Opensource_Library`，工具链 AC5，直接 Build。
代码为 C99 子集、不含 VLA、不用 `%f`（microlib），源码为 **UTF-8** 编码；
若 Keil 里中文注释显示乱码，把 `Edit → Configuration → Encoding` 设为 `UTF-8` 即可，不影响编译。

> `CODE/` 在 `.eide/eide.yml` 的 `srcDirs` 里，**在 `CODE/` 下新增 .c 不需要改工程文件**。
>
> 协议层的 6 个文件（`gl_protocol` / `gl_vision_receiver` / `gl_feedback_protocol` 的 `.h/.c`）
> 已经从 `comm/` **迁入 `CODE/`**，所以工程配置里既不需要 `../../comm`，也不需要移植入口：
>
> ```text
> srcDirs   : ../Library  ../User  ../CODE        ← 不在工程目录之外的源文件，EIDE 收不到
> incList   : 不需要 ../../comm（头文件就在 CODE/ 里）
> excludeList: 不需要排除 comm/ 下的任何文件（comm/ 已不是源目录）
> ```
>
> **为什么不能把 `comm/` 写进 `srcDirs`**：EIDE 只收集工程目录（`MDK-ARM/`）内的源文件，
> 写 `../../comm` 会被**静默丢掉**，结果是编译全绿、链接期报
> `L6218E: Undefined symbol gl_wire_* / gl_vision_receiver_* / gl_feedback_encode`。
> 这类错误最费时间，因为它长得不像配置问题。
>
> 迁移后 `comm/` 只保留**香橙派侧文件 + 协议文档**（`PROTOCOL.md`、`vision_serial.*` 等），
> 不再参与固件编译；升级流程和注意事项见 `comm/README.md`。
>
> 仓库自带的 `MDK-ARM/*.uvprojx` 是 CubeMX 生成的旧工程，里面没有 NEUQ 库和 User 文件，不要用它编译。

---

## 11. 逻辑回归测试（没有硬件也能验证）

`tests/` 目录里有一套在 PC 上跑的测试，用假视觉 + 假底盘验证状态机与协议，
并且**链接的是库里真实的 `NEUQ_PID.c`**（不是替身）：

```bat
:: 最省事：直接跑脚本（自动找 zig / gcc / tcc，产物放 %TEMP%，不会卡在应用控制策略上）
powershell -NoProfile -ExecutionPolicy Bypass -File tests\run_tests.ps1
```

手工编译也可以（注意：**`gl_*.c` 必须当作独立编译单元**，
它们各有同名的 static 辅助函数，拼进同一个文件会重定义）：

```bat
set LIB=Library\NEUQ_lib
set INC=-I tests\host -I CODE -I %LIB%\NEUQ_lib_Driver -I %LIB%\NEUQ_lib_APP -I %LIB%\NEUQ_lib_Device -I %LIB%\NEUQ_lib_Debug
set COMM=CODE\gl_protocol.c CODE\gl_vision_receiver.c CODE\gl_feedback_protocol.c

gcc -std=c99 %INC% tests\host\all_motion.c -o motion_test.exe   :: 纯追踪 + 差速饱和
gcc -std=c99 %INC% tests\host\all.c        -o race_test.exe     :: 状态机 + 外环
gcc -std=c99 %INC% %COMM% tests\host\all_comm.c -o comm_test.exe :: 协议
:: tcc 不支持多文件 -run，用 gcc 或 zig cc（zig cc -std=c99 …）
```

| 测试 | 项数 | 覆盖 |
|------|------|------|
| `all_motion.c` | 32 | 纯追踪：κ 公式、延迟补偿、曲率限速、κ 限幅/增益、角速度环；差速饱和"先保 ω 再降 v" |
| `all.c` | 47 | 三层状态机：十字/环岛/断路/停车/丢线/方向符号 + **元素表超时兜底** + **Mode/Element/Motion 投影一致性** |
| `all_comm.c` | 65 | 29 字节视觉帧（CRC/滑窗/seq/age）、状态位映射、路障停车策略、TYPE=03 反馈、无线协议、JustFloat |

`tests/` 不在 EIDE 的 `srcDirs` 里，不会被编进固件。细节见 `tests/README.md`。

本版交付前已经跑过：

- `CODE/` 下 16 个 .c **全部对着真实库头文件编译通过**（`-Wall -Wextra` 无告警）——
  也就是说 `NEUQ_PWM/Encoder/GPIO/ADC/PID/UART/PIT/MPU6050` 的每个调用签名都被过了一遍，
  另外还按 **Cortex-M4 + 真实 HAL/CMSIS 头文件**做了一次交叉编译（16/16 通过）；
- 上面三套回归共 **144 项断言全部通过**。
  其中"环岛累计转角"一项曾经用 `wrap_pi(当前-入环)` 直接相减，转过 180° 后差值被卷回负值，
  导致永远到不了 320°、只能靠超时退出，是这套测试抓出来并修掉的。

---

## 12. 变更记录

### M4b（用上库的 NEUQ_FIFO + 加速度计自检）

1. **接收缓冲换成 `NEUQ_FIFO`**（`comm.c`）。原来手写的 head/tail 环形缓冲有三个问题：
   浪费一个槽（`head+1==tail` 判满）、**没有内存屏障**（-O3 下编译器理论上可以把
   `buf[head]=byte` 重排到 `head=next` 之后，这段是"中断写/主循环读"，重排就会读到旧字节）、
   而且违反本项目自己写的原则（"外设一律用库的封装"）。`NEUQ_FIFO` 是双周期索引实现、
   每次发布索引前后都有 `__DMB()`，库注释写的就是"串口中断写入、主循环读取"。
   > 顺带说明：`NEUQ_FIFO` 从 M0 到现在**没有任何地方用过**，这是整个工程的欠账，不是这一版才有的。
2. **上电标定时顺便测重力方向** → `IMU_GetGravityG()` / `IMU_GetTiltDeg()`，
   无线 `S` 命令末尾追加 `G<倾角>`（向后兼容，旧解析不受影响）。
   用于发现 IMU 装歪 / 车没放平这类**静默偏掉所有角度**的问题。
3. **明确不用加速度计修正 yaw**：物理上不可观测，且弯里会把 0.33 g 的侧向加速度
   误判成 18° 倾斜。理由与替代方案（赛道几何 + `atan2(yP,xP)`）见第 3.1 节。
### M4a（协议文件迁入工程）—— 本次

1. **6 个协议文件从 `comm/` 真移动到 `CODE/`**（`gl_protocol` / `gl_vision_receiver` /
   `gl_feedback_protocol` 的 `.h/.c`）。交付包是一次性的，改我们这份不影响图像组那边，
   所以"单副本"才是对的：省掉移植入口的间接层，工程配置也回到最朴素的状态。
2. **删掉 `CODE/gl_*_port.c`** 三个一行 `#include` 入口。
3. **`.eide/eide.yml` 清理**：`incList` 去掉 `../../comm`，`excludeList` 去掉三条
   `../../comm/*`（`comm/` 已不再是源目录）。
4. **`comm/` 只保留香橙派侧文件 + 协议文档**，新增 `comm/README.md`：
   说明哪 6 个文件搬到哪、升级流程、以及**改文件≠改协议**的红线。
5. **测试脚本同步**：`run_tests.ps1` 的 include 与协议源路径改为 `CODE/`。

> ⚠ 迁走的是文件，不是契约。`CODE/gl_protocol.h` 里的帧结构/字段顺序/坐标符号
> 仍然是两端共同约定，改线上字节必须同时通知图像组并更新 `comm/PROTOCOL.md`。

### M3（纯追踪 + 曲率前馈）

1. **新增 `pursuit.c/h`**：延迟补偿 → `κ = 2yP/(xP²+yP²)` → 曲率限速 → 前馈 `ω_ff=(v/100)·κ`
   → 角速度环（陀螺阻尼）。**延迟补偿用的是"帧自带 age_ms + 本地等待时间"**，
   这是整条链路里最大的误差源（110cm/s × 40ms ≈ 4.4cm）。
2. **新增 `motion.c/h`**：运动原语层（`PATH / YAW_HOLD / STOP`），成为唯一的 `(v, ω)` 出口。
   元素只选原语，不直接算 PWM。
3. **差速饱和回退**：`Chassis_Apply` 改成"**先保 ω，再降 v**"。
   旧版逐侧限幅会在高速打舵时把 ω 悄悄改小，转弯半径变大（环岛/绕障"转不过去"）。
4. **外环进中断**：`CONTROL_RACE_IN_ISR=1` 时 `Race_Update` 在 TIM6 里跑，
   顺序 `测速 → 决策/纯追踪 → 轮速环`，外环严格 100 Hz。
5. **VOFA 扩到 12 通道**：新增 κ 与曲率限速；ch5 改为"实际下发 ω"（含饱和回退后的值）。
6. **保险开关 `PURSUIT_ENABLE`**：改成 0 立刻退回旧的 `dev → 库 PID` 外环，代码不用回滚。

### M2（三层状态机 + 元素表）

1. **拆成 Mode × Element × Motion**：Mode 管仲裁与安全，Element 管几何，Motion 管打舵。
   "十字"和"断路"不再各占一个状态 —— 它们共用 `YAW_HOLD` 原语。
2. **元素表驱动**（`k_elem_ops[]`）：每项 = `{进入谓词, 进入动作, 单拍逻辑, 超时, 最大里程, 失败兜底}`。
   **超时/超里程由表统一执行**，元素函数只写正常逻辑 —— 新增元素不会再漏写兜底。
3. **`Race_GetState()` 变成三层投影**，旧的 `RaceState`/`RaceStateName` 完全兼容，
   调试脚本、VOFA、无线 `S` 命令都不用改；新增 `Race_GetMode/GetElement/GetMotionName`。
4. **34 项原有状态机测试一行未改、全部通过**（重构前后行为对齐）。

### M1（协议对齐）

1. **视觉口换成 `comm/` 的 29 字节二进制协议**（旧的 ASCII `V,dev,flags,seq` 已删除）。
2. **新增反向 TYPE=03 反馈**（`Comm_SendFeedback`，50 Hz，主循环发送）：
   圈数/里程/航向/车速回传给香橙派。**这是图像侧红障第二圈逻辑的前提**，不是可选项。
3. **`VisionFrame` 扩成协议全量字段**，并保留 `dev`/`flags` 两个兼容量。
4. **停车策略明确化**：`STOP` 一律执行；`BLOCKED` 只在路障 `ACTIVE=1` 时执行。
5. **丢线判据加强**：新鲜度 = `本地接收间隔 + 帧自身 age_ms < 120 ms`，能挡住相机/链路缓存的旧图。
6. **修了一个编译错误**：`line_follow.c:125` 的宏名被空格拆成
   `Unclipped_Positional_ PID(...)`，整个工程编译不过。已改为 `Unclipped_Positional_PID`。
7. **修了链接错误**：EIDE 只收集工程目录内源文件，`srcDirs: ../../comm` 会被丢掉，
   导致 `L6218E: Undefined symbol gl_vision_receiver_* / gl_feedback_encode`。
   改用 `CODE/gl_*_port.c` 三个一行 `#include` 入口（见第 10 节）。
   `srcDirs` 里**不要**再写 `../../comm`（会被静默移除），`incList` 里保留它（头文件用）。

### 上车前验收清单（M1+M2+M3 合并）

1. 图像组确认发送的是 **29 字节 TYPE=01**，且 `xP_mm` 用的是**后轴坐标系**
   （`--reference-forward-mm` / `--reference-left-mm` 标定过）。
2. 架空：VOFA ch8/ch9 有 xP/yP；ch4 的 dev 与 ch9 的 yP **符号相反**（`dev = -yP×0.444`）。
3. 架空：给已知 ω，实测 yaw_rate 对得上（验证 `TRACK_WIDTH_CM` 与差速关系）。
4. 架空：`PURSUIT_RATE_LOOP_ENABLE=0` 先只跑前馈，确认弯道方向对；再打开角速度环。
5. 串口助手确认主板每 20 ms 发一帧 `AA 55 03 12 ...`（24 字节），香橙派能解出 `lap`。
6. 车轮悬空转：`frames` 稳定增长、`drops` 长期为 0；`drops` 一直涨先解决波特率/接线。
7. 低速实跑：能过一圈且 `Race_GetMotionName()` 在 `PATH`/`YAW` 之间按预期切换；
   有 `ALARM_*` 先查第 9 节，再看是否需要把 `PURSUIT_ENABLE` 关掉兜底。
