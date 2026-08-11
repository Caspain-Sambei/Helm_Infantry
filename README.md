# Helm_Infantry — 舵轮步兵机器人

```
┌──────────────────────────────────┐         ┌──────────────────────────────────┐
│        Infantry_chassis          │  CAN2  │         Infantry_gimbal          │
│           (底盘板)                │◄──────►│           (云台板)                │
│                                  │ 板间通信 │                                  │
│  ┌─ CAN1: M3508×4  主动轮驱动    │         │  ┌─ CAN1: DM4310   云台 pitch    │
│  │                 (0x201~0x204) │         │  │         M3508    拨弹盘(可选)  │
│  │                               │         │  │                            │
│  ├─ CAN3: GM6020×4 舵轮转向      │         │  ├─ CAN2: GM6020   云台 yaw      │
│  │                 (0x201~0x204) │         │  │         板间通信 RX            │
│  │                               │         │  │                            │
│  ├─ BMI088+EKF → 底盘姿态/航向    │         │  ├─ CAN3: M3508×2  摩擦轮        │
│  │                               │         │  │                            │
│  └─ DR16 遥控  HAVE_DR16=false   │         │  ├─ BMI088+EKF → 云台姿态        │
│      (依赖云台CAN2转发)           │         │  ├─ DR16 遥控   UART5            │
│                                  │         │  └─ USB CDC   → 视觉计算板       │
│  ★ 三模式底盘：                   │         │  ★ 视觉自瞄 + 遥控双输入          │
│    NORMAL / GYRO / FLLOW         │         │    发射机构状态机（四重检测）       │
└──────────────────────────────────┘         └──────────────────────────────────┘
```

> 通过两个预编译 `HAVE_DR16`和`HAVE_ROCKER_MOTOR`实现DR16和拨盘安转位置的切换
>
> 默认：DR16在云台，下供弹。



## 1. 项目概览

| 项目 | 路径 | 职责 | MCU |
|------|------|------|-----|
| 底盘板 | `Infantry_chassis/` | 四舵轮逆运动学控制、三模式切换（正常/小陀螺/跟随云台）、上电舵轮归中、拨弹 | STM32H723VETx |
| 云台板 | `Infantry_gimbal/` | 云台 pitch/yaw 姿态控制、视觉目标跟随 / 遥控输入、发射机构状态机、板间转发 | STM32H723VETx |

FDCAN模块和DR16通信模块来自*中科大TrojanGeneric*

---

## 2. 目录结构

```
├── user/                     # ★ 手写业务代码
│   ├── Application/          # 应用层：FreeRTOS 任务 + 控制逻辑
│   │   ├── Init_Task/        # Robo_Init()：全局初始化（CAN / 电机 / 回调 / 校准 / 归中）
│   │   ├── Chassis/          # 底盘专属：Steering_Wheel（控制+运动学）+ Chassis_Tasks（任务入口）
│   │   ├── Gimbal/           # 云台专属：Gimbal（姿态控制+通信）+ Gimbal_Tasks（任务入口）
│   │   ├── RC/               # 遥控入口（已合并到 Gimbal / Chassis 中，独立文件已删除）
│   │   └── Shoot/            # 发射机构：拨盘 + 摩擦轮 + 卡弹 + 热量四状态机
│   ├── Bsp/                  # 板级支持：外设驱动与通信协议封装
│   │   ├── CAN/              # FDCAN 收发封装（CAN_Init / CAN_Transmit_Data / RxCallback 注册）
│   │   ├── DR16/             # 大疆 DR16 遥控接收机（UART DMA + 拨码/按键/摇杆解析）
│   │   ├── Motor/
│   │   │   ├── DJI_Motor/    # DJI 电机组（M3508 + C620 / GM6020）：大端序 Tx，一组最多 4 电机
│   │   │   └── DM_Motor/     # 达妙电机组（DM4310）：小端序 Tx，含状态字节，一组最多 4 电机
│   │   ├── CDC_USB/          # USB CDC 虚拟串口 → 与视觉计算板（Jetson/MiniPC）通信
│   │   ├── bmi088/           # BMI088 六轴 IMU 驱动（SPI）：陀螺 + 加速度计原始数据读取
│   │   └── UART/             # 通用串口管理（DMA 接收 + 回调注册）
│   └── Modules/              # 平台无关的通用算法库
│       ├── PID/              # 串级 PID（outer 位置/角度环 + inner 速度环）
│       ├── LowPass_Filter/   # 一阶低通滤波器
│       ├── Kalman_IMU/       # EKF-IMU：扩展卡尔曼滤波姿态融合（陀螺 + 加速度 → 欧拉角）
│       └── MahonyAHRS/       # Mahony 互补滤波（备选方案）
```

---

## 3. 实时架构：中断发 → 任务算 → 缓冲解耦

整个系统的核心设计理念是**电流计算与 CAN 发送完全异步**，通过电机组内的 `tx_data_[4]` 缓冲解耦：

```
┌──────────────────────────────────────────────────────────────────┐
│                        TIM1 1kHz 中断                            │
│  ┌───────────────────────────────────────────────────────────┐   │
│  │ • DR16 心跳: TIM_1ms_Calculate_PeriodElapsedCallback()     │   │
│  │ • 每 50 次: TIM_100ms_Alive_PeriodElapsedCallback()        │   │
│  │ • CAN 发送: 从各电机组 tx_data_ 缓冲读电流 → 组帧上总线      │   │
│  └───────────────────────────────────────────────────────────┘   │
└──────────────────────────────────────────────────────────────────┘
                                │
                                │ 共享 tx_data_[] 缓冲
                                │
┌──────────────────────────────────────────────────────────────────┐
│                    FreeRTOS 任务 (1ms 周期)                       │
│  ┌───────────────────────────────────────────────────────────┐   │
│  │ • 读 CAN 反馈 (RxCallback 已解析到 motors[].position 等)     │   │
│  │ • 姿态解算 / 逆运动学                                        │   │
│  │ • 串级 PID 计算 → SetCurrent() 写入 tx_data_[]               │   │
│  └───────────────────────────────────────────────────────────┘   │
└──────────────────────────────────────────────────────────────────┘
                                │
                                │ FDCAN Rx 中断
                                │
┌──────────────────────────────────────────────────────────────────┐
│                     FDCAN 接收中断                                │
│  ┌───────────────────────────────────────────────────────────┐   │
│  │ • CAN_Init 注册的 lambda → 按 Header.Identifier 分发帧      │   │
│  │ • 各电机组 RxCallback 解析反馈 → 更新 motors[].raw_* 字段    │   │
│  └───────────────────────────────────────────────────────────┘   │
└──────────────────────────────────────────────────────────────────┘
```

### 云台板 TIM1 发送（`stm32h7xx_it.c:264-270`）

| 函数 | CAN 总线 | 发送内容 | Tx ID |
|------|----------|----------|-------|
| `CAN_1_Send()` | CAN1 | 拨弹盘 M3508（`dji_can1_group`） | 0x1FF |
| `DM_1_to_4CAN_Send()` | CAN1 | 云台 pitch DM4310（`dm_can1_group`） | 0x200 |
| `CAN_2_Send()` | CAN2 | 云台 yaw GM6020（`dji_can2_group`） | 0x200 |
| `CAN_3_Send()` | CAN3 | 左+右摩擦轮 M3508（`dji_can3_group`） | 0x200 |

> CAN1 上同时挂 DJI 协议（大端序）和 DM 协议（小端序），靠 CAN ID 区分（0x1FF vs 0x200），互不干扰。

### 底盘板 TIM1 发送（`stm32h7xx_it.c:261-264`）

| 函数 | CAN 总线 | 发送内容 | Tx ID |
|------|----------|----------|-------|
| `CAN_1_Send()` | CAN1 | 主动轮 M3508×4（`dji_can1_group`） | 0x200 |
| `CAN_1ex_Send()` | CAN1 | 拨弹盘 M3508（`dji_can1_groupex`，条件编译） | 0x1FF |
| `CAN_3_Send()` | CAN3 | 舵轮转向 GM6020×4（`dji_can3_group`） | 0x1FF |

> 板间通信（CAN2）的发送不走 TIM1 中断，而是在 FreeRTOS 任务中调用 `CAN_Transmit_Data()`。

---

## 4. FreeRTOS 任务循环（1ms）

### 4.1 云台板 `StartGimbalTask`（优先级 Normal3，栈 1KB）

```cpp
// Gimbal_Tasks.cpp
for (;;) {
    Gimbal.USB_Processor();        // USB 收视觉角度 → 限幅(±42°/±45°) → 低通滤波 → 外环目标
                                   // 200ms 无数据判定目标丢失 → 积分清零 + 切回遥控
    Gimbal.DR16_Processor();       // 遥控/板间输入 → 内环速度目标 + 小陀螺前馈检测
    Gimbal.Gimbal_Get_CurrAngle(); // BMI088 SPI + EKF → 欧拉角 (curr_pitch/curr_yaw/curr_roll)
    Gimbal.Gimbal_PID_Task();      // pitch/yaw 串级 PID → SetCurrent()
    class_shoot.Shoot_Task();      // 发射状态机（单击检测 + 卡弹 + 热量 + 模式切换）
    osDelay(1);
}
```

### 4.2 底盘板 `StartChassisTask`（优先级 Normal7，栈 512B）

```cpp
// Chassis_Tasks.cpp
for (;;) {
    Steering_Wheel_Chasssis.Communicata_to_Gimbal();  // 组帧 → CAN2 发送给云台
    Steering_Wheel_Chasssis.DR16_Processor();         // 解析遥控 (本地DR16 或 云台转发)
    class_shoot.Shoot_Task();                         // 发射状态机（仅 HAVE_ROCKER_MOTOR 时）
    Steering_Wheel_Chasssis.Streeing_PID_Task();      // 模式判断 → 逆运动学 → 四轮舵角+速度 PID
    Steering_Wheel_Chasssis.Speed_PID_Task();         // 四轮主动轮速度闭环 → CAN1 输出
    osDelay(1);
}
```

---

## 5. 电机与 CAN 分配

### 5.1 云台板

| CAN 总线 | 电机组 | 数量 | 型号 | 用途 | Rx ID 范围 | Tx ID |
|----------|--------|------|------|------|-----------|-------|
| CAN1 | `dm_can1_group` | 1 | DM4310 | 云台 **pitch** | 0x011~0x014 | 0x200 |
| CAN1 | `dji_can1_group` | 1 | M3508+C620 | 拨弹盘（`HAVE_ROCKER_MOTOR` 时启用） | 0x001~0x004 | 0x1FF |
| CAN2 | `dji_can2_group` | 1 | GM6020 | 云台 **yaw** | 0x001~0x004 | 0x200 |
| CAN2 | 板间通信 | — | — | 接收底盘数据（`FDCAN_Rx_Callback`） | `CHASSIS_ID=0xEF2` | — |
| CAN3 | `dji_can3_group` | 2 | M3508+C620 | 左摩擦轮(电机1) + 右摩擦轮(电机2) | 0x001~0x004 | 0x200 |

**CAN1 双协议共存**（DJI + 达妙）：
```cpp
CAN_Init(&hfdcan1, [](FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer) {
    dji_can1_group.RxCallback(Header, Buffer);   // DJI 大端序 → 匹配 0x001~0x004
    dm_can1_group.RxCallback(Header, Buffer);    // DM  小端序 → 匹配 0x011~0x014
});
```
### 5.2 底盘板

| CAN 总线 | 电机组 | 数量 | 型号 | 用途 | Rx ID 范围 | Tx ID |
|----------|--------|------|------|------|-----------|-------|
| CAN1 | `dji_can1_group` | 4 | M3508+C620 | 主动轮驱动（速度闭环） | 0x201~0x204 | 0x200 |
| CAN1 | `dji_can1_groupex` | 1 | M3508 | 拨弹盘（`HAVE_ROCKER_MOTOR` 时启用） | 0x205~0x208 | 0x1FF |
| CAN3 | `dji_can3_group` | 4 | GM6020 | 舵轮转向（位置-速度串级 PID） | 0x201~0x204 | 0x1FF |
| CAN2 | 板间通信 | — | — | 收云台数据 + 发底盘数据 | `GIMBAL_ID=0xEF1` | `GIMBAL_ID=0xEF1` |

---

## 6. 核心模块详解

### 6.1 电机组类（`DJI_CAN_Group` / `DM_1_to_4CAN_Group`）

两类电机驱动共用**同构 API**：

```cpp
// 初始化：绑定 CAN 外设 + 4 个电机 Rx ID + 共享 Tx ID
void Init(FDCAN_HandleTypeDef *hfdcan,
          uint16_t motor1_rx_id, uint16_t motor2_rx_id,
          uint16_t motor3_rx_id, uint16_t motor4_rx_id,
          uint16_t tx_id);

// 接收回调：按 Header.Identifier 匹配电机，解析反馈数据
void RxCallback(FDCAN_RxHeaderTypeDef &Header, uint8_t *Buffer);

// 设置电流/力矩 → 写入 tx_data_[Motor]
void SetCurrent(Motor_turn Motor, int16_t _TxData);

// 发送：将 tx_data_[] 打包成 CAN 帧发出
void Send();

// 读取解析后的物理量
float GetPosition(Motor_turn motor);       // 角度（度）
float GetVelocity(Motor_turn motor);       // 角速度（度/秒）
float GetTorqueCurrent(Motor_turn motor);  // 力矩电流（A）
```



### 6.2 底盘逆运动学（`Kinematics_Solve`）

四舵轮底盘通过逆运动学将底盘总体运动（vx, vy, ω）分解为四轮独立舵角 + 轮速：

```
轮 i 在底盘坐标系下的坐标（X 前, Y 左）：

   [0] 前左:  (-WHEEL_BASE_X,  WHEEL_BASE_Y)
   [1] 前右:  ( WHEEL_BASE_X,  WHEEL_BASE_Y)
   [2] 后右:  ( WHEEL_BASE_X, -WHEEL_BASE_Y)
   [3] 后左:  (-WHEEL_BASE_X, -WHEEL_BASE_Y)

   轮心合速度:
     vx_i = vx - ω × ry[i]
     vy_i = vy + ω × rx[i]

   舵角:  steer_target[i] = atan2(vy_i, vx_i) × 57.3°
   轮速:  drive_target[i] = sqrt(vx_i² + vy_i²)
```

计算结果写入 `steer_target[4]`（供 `Streeing_PID_Task` 消费）和 `drive_target[4]`（供 `Speed_PID_Task` 消费）。

> 几何参数宏：`WHEEL_BASE_X = 0.25m`（半宽）、`WHEEL_BASE_Y = 0.30m`



### 6.3 三模式底盘（`Switch_Chassis_mode`）

左手拨杆（`left_switch_status`）选择底盘运模式：

| 拨杆位置 | 模式 | ω（自旋角速度） | 行为 |
|----------|------|-----------------|------|
| UP | `GYRO_MODE` | `OMEGA_MAX`（恒定） | 底盘自旋（小陀螺），同时可平移 |
| MIDDLE | `NORMAL_MODE` | 0 | 纯平移（蟹行 / 斜移） |
| TRIG_MIDDLE_DOWN / DOWN | `FLLOW_MODE` | 航向 PID 输出 | 底盘 yaw 跟随云台 yaw（朝向同步） |



### 6.4 姿态解算（BMI088 + EKF_IMU）

两块板各有一套独立的姿态解算链路：

```
SPI → BMI088_read() → gyro[3] + accel[3]
    → EKF_IMU_Update(gyro, accel, dt=0.001)
    → EKF_IMU_GetEuler() → pitch / roll / yaw (弧度)
    → ×57.3° → curr_pitch / curr_roll / curr_yaw (度)
```

- 上电需标定陀螺零偏：`Calibrate_Gyro_bias(1000)` 采集 1000 个样本做均值
- **云台**：`Gimbal_Get_CurrAngle()` 在任务循环内调用，正常工作
- **底盘**：`Get_curr_yaw()` 

### 6.5 板间通信（CAN2）

板间通信 CAN2 承载两类帧：

| 方向 | 发送方 | 接收方 | CAN ID | 内容（8 字节） |
|------|--------|--------|--------|---------------|
| 底盘 → 云台 | `Communicata_to_Gimbal()` | `FDCAN_Rx_Callback()` | `GIMBAL_ID = 0xEF1` | [0]右摇杆X [1]右摇杆Y [2]右手开关 [3]发射状态 [4:5]小陀螺ω [6]鼠标左键 [7]鼠标右键 |
| 云台 → 底盘 | `Communicata_to_Chassis()` | `FDCAN_Rx_Callback()` | `CHASSIS_ID = 0xEF2` | [0]左摇杆X [1]左摇杆Y [2]左开关 [3:4]云台yaw [5:7]空闲(0xFE/0xEF) |

### 6.6 遥控器 DR16（`dvc_dr16.cpp`）

- UART DMA 空闲中断接收（18 字节帧）
- `TIM_1ms_Calculate_PeriodElapsedCallback()`：解析摇杆、拨码开关触发、按键触发
- `TIM_100ms_Alive_PeriodElapsedCallback()`：心跳检测（Flag vs Pre_Flag）
- 拨码开关 3 态触发识别：UP / MIDDLE / DOWN + 6 种跳变沿（TRIG_UP_MIDDLE 等）
- 键盘按键 16 位 + 鼠标左右键 2 态触发识别

### 6.7 视觉目标跟随（USB CDC，云台）

- USB CDC 中断接收（12 字节帧：帧头 0x11/0x12 + pitch/yaw float ×2）
- `USB_Processor()` 从 `USBRxQueueHandle` 消息队列取数据
- 角度限幅：pitch ±42°、yaw ±45°
- 一阶低通滤波（α = 0.95）
- **首次识别到目标**：积分清零，避免历史累积误差
- **超过 200ms 无数据**：判定目标丢失 → 积分清零 + 目标归零 + 切回遥控
- USB → DR16 切换逻辑：USB 有效时用视觉角度作为外环目标，丢失后切 DR16

### 6.8 发射机构状态机（`Shoot.cpp`）

发射由四重并行状态机控制：

```
Shoot_Task() 每 1ms 执行:
  1. Check_right_switch_state()   右手开关 + 棘轮 → shoot_mode 预设
  2. Check_click_state()          鼠标左键 → 单击(CLICK) / 长按(LONG_PRESSED) / 释放(RELEASEED)
  3. Check_bullet_strucked()      卡弹四态: NORMAL → SUSPECT(300ms) → CONFIRM → HANDLE(回退) → NORMAL
  4. Check_Heat()                 热量: WAIT_CHECK → SUSPECT_SHOOTED(20ms) → CONFIRM_SHOOTED(+10) → WAIT_CHECK
```

**发射模式（`shoot_mode`）**：

| 模式 | 拨盘 | 摩擦轮 | 触发 |
|------|------|--------|------|
| `SHOOT_DISANLE` | 电流 = 0 | 电流 = 0 | 默/热量超限 |
| `CEASE_FIRE` | 位置保持或减速到 0 | 高速闭环 | 松开扳机后 |
| `SINGLE_SHOOT` | 角度闭环（`+SINGLE_BULLET_ANGLE`） | 高速闭环 | 单击 |
| `RUNNING_FIRE` | 速度闭环（`SHOOT_RATE`） | 高速闭环 | 长按 |

> **两板 Shoot.cpp 差异**：
> - 云台：拨盘在 CAN3（`dji_can3_group`，motor_1），摩擦轮也在 CAN3（motor_2/3）
> - 底盘：拨盘在 CAN1ex（`dji_can1_groupex`），摩擦轮控制代码已被注释掉
> - 底盘 `Check_Heat()` 在 `Shoot_Task` 中被注释

### 6.10 上电归中

#### 云台 pitch 归中（`Gimbal_Align_Task`）
- 目标角度：`PITCH_HOME_ANGLE + 45°`
- 使用 DM4310（`dm_can1_group`）位置 PID
- 3s 超时保护 → `STEERING_ALIGN_TIMEOUT`

#### 底盘舵轮归中（`Steering_Align_Task`）
- 4 个 GM6020 舵轮对齐各自 `STEER_HOME_ANGLE_N + Gimbal_yaw`
- 4 个独立位置 PID（`steer_align_pid[4]`）
- 3s 超时保护 → `STEERING_ALIGN_TIMEOUT`











## 0，写在最后

感谢一年来一起参加考核的朋友们和学长学姐们的帮助。

一直认为不是我选择了RM和实验室，而是RM和实验室接住并改变了大一的我。

