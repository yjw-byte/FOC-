
# F407FOCtest4 项目文档

## 1. 项目概述

本项目是一个基于 **STM32F407VETx** 微控制器的高性能双路无刷直流电机（BLDC）磁场定向控制（FOC）系统。该系统实现了同时独立控制两个电机，支持 **AS5600** (I2C接口) 和 **AS5047** (SPI接口) 两种高精度磁编码器，并可灵活混合使用。

**项目技术亮点：**
- 采用先进的FOC控制算法，包含Clarke变换、Park变换和SVPWM技术
- 实现电流环、速度环、位置环三重闭环控制
- 支持多种编码器配置，系统会根据编码器类型自动调整PID参数
- 集成完整的硬件监控系统，包括电压、温度、电流实时监测
- 配备LCD显示屏实时展示系统状态和参数

### 主要特性

- **🚀 双路FOC控制**: 基于先进算法同时独立控制两个BLDC电机
- **⚙️ 四种控制模式**: 开环、电流环、速度环、位置环可灵活切换
- **🔧 智能编码器支持**: 为每个电机独立配置AS5600或AS5047，系统自动优化参数
- **📊 实时系统监控**: LCD显示电机速度、系统电压、NTC温度等关键参数
- **🔄 完善的硬件抽象**: ADC、I2C、SPI、PWM、DMA等外设的专业级驱动
- **📦 模块化架构**: FOC算法、编码器驱动、PID控制器、滤波器等完全解耦
- **🎯 高精度控制**: 支持7极对电机，电流采样采用TP181A1放大器
- **🛡️ 安全保护**: 包含零点校准、方向检测、电流限制等保护机制

## 2. 系统架构

### 2.1 硬件架构
系统以**STM32F407VETx**为核心控制器，配备：
- 双路三相逆变器驱动电路
- 两个7极对BLDC电机
- AS5600(I2C)或AS5047(SPI)磁编码器
- TP181A1电流采样放大器（增益50倍）
- 10mΩ分流电阻用于电流检测
- LCD显示屏和人机交互界面
- NTC温度传感器和电压监测电路

### 2.2 软件架构
采用分层模块化设计：

**🎯 应用层 (`Core/Src/main.c`)**
- 系统初始化和配置管理
- 实时任务调度和状态机控制
- 串口数据输出和调试接口

**🧠 算法层 (`Hardware/FOC.c`)**
- FOC磁场定向控制算法
- Clarke/Park坐标变换
- SVPWM空间矢量调制
- 三环PID控制器

**🔧 驱动层 (`Hardware/`)**
- 编码器驱动 (AS5600.c, AS5047.c)
- 电机控制 (Motor.c)
- 滤波算法 (Filter.c)
- 显示驱动 (lcd.c)

**⚡ HAL层 (`Drivers/`)**
- STM32 HAL库和CMSIS接口
- 底层外设驱动和中断处理

```mermaid
graph TD
    A[STM32F407VETx] --> B{FOC Control};
    A --> C{Peripheral Drivers};
    
    subgraph B [控制层]
        B1[FOC Algorithm]
        B2[PID Controllers]
        B3[Motor Management]
    end

    subgraph C [驱动层]
        C1[AS5600/AS5047 Encoder]
        C2[LCD Display]
        C3[ADC/TIM/I2C/SPI]
    end

    D[Motor 0] <--> B;
    E[Motor 1] <--> B;
    F[Encoder 0] <--> C1;
    G[Encoder 1] <--> C1;
    H[LCD] <--> C2;
    I[Sensors] <--> C3;
```

## 3. 核心模块详解

### 3.1. `main.c` - 系统主控模块

#### 3.1.1 主程序流程
`main.c` 是整个系统的控制中枢，负责系统初始化、任务调度和数据通信。

**关键变量配置：**
```c
// 编码器类型选择（可独立配置）
uint8_t M0_EncoderType = ENCODER_AS5047;  // 电机0使用AS5047
uint8_t M1_EncoderType = ENCODER_AS5600;  // 电机1使用AS5600

// 系统监测变量
float32_t Voltage_Real_value;    // 电源电压
float32_t temperature1, temperature2;  // 双路NTC温度
```

**`main()` 函数执行流程：**
1. **MCU初始化**: `HAL_Init()` → `SystemClock_Config()`
2. **外设初始化**: ADC、TIM、I2C、SPI、UART等
3. **应用初始化**: `Start()` 函数完成FOC系统和硬件驱动初始化
4. **主循环**: 实时输出电机速度数据到串口，支持不同编码器的混合配置

#### 3.1.2 Start() 初始化函数
系统启动的核心函数，按序初始化各个子系统：

```c
void Start(void) {
    // 1. 电机PWM和LCD初始化
    Motor_TIM18_Init();
    LCD_Init();
    
    // 2. 智能编码器初始化（根据配置自动选择）
    if (M0_EncoderType == ENCODER_AS5600 && M1_EncoderType == ENCODER_AS5600) {
        AS5600_Init();  // 双AS5600配置
    } else if (M0_EncoderType == ENCODER_AS5047 && M1_EncoderType == ENCODER_AS5047) {
        AS5047P_Init(); // 双AS5047配置
    } else {
        // 混合配置支持
    }
    
    // 3. 滤波器初始化
    MovingAvg_Init(&vol_avg_filter, 5);
    MovingAvg_Init(&temp1_avg_filter, 20);
    
    // 4. FOC控制系统初始化
    FOC_Init();
    
    // 5. 启动ADC和定时器
}
```

#### 3.1.3 定时器中断服务
系统通过多个定时器中断实现实时控制：

- **TIM4中断** (高频): ADC数据采集和滤波，PWM占空比更新
- **TIM6中断** (中频): LCD显示刷新，系统状态更新  
- **TIM7中断** (低频): LED状态指示

### 3.2. `FOC.c` / `FOC.h` - 磁场定向控制核心

#### 3.2.1 FOC算法原理
磁场定向控制(FOC)是现代无刷电机控制的核心技术，通过坐标变换将复杂的三相交流系统转换为易于控制的直流系统。

**核心常量定义：**
```c
#define M0_PolePairs    7        // 电机极对数
#define M1_PolePairs    7
#define Udc            12.0f     // 直流母线电压
```

#### 3.2.2 智能PID参数配置
系统根据编码器类型自动优化PID参数：

```c
void FOC_Init(void) {
    // 根据编码器类型加载优化参数
    if (M0_EncoderType == ENCODER_AS5600) {
        // AS5600优化参数
        PID_init(&M0_iq_pid, 1.0f, 0.2f, 0.0f, -7.0f, 7.0f, -3.0f, 3.0f);
        PID_init(&M0_vel_pid, 3.5f, 1.0f, 0.0f, -5.0f, 5.0f, -3.0f, 3.0f);
    } else {
        // AS5047优化参数
        PID_init(&M0_iq_pid, 2.0f, 0.3f, 0.0f, -7.0f, 7.0f, -3.0f, 3.0f);
        PID_init(&M0_vel_pid, 3.0f, 1.0f, 0.0f, -5.0f, 5.0f, -3.0f, 3.0f);
    }
}
```

#### 3.2.3 坐标变换算法

**Clarke变换** - 三相到两相静止坐标系：
```c
void Clarke_Transform(float32_t iu, float32_t iv, float32_t iw, 
                      float32_t* i_alpha, float32_t* i_beta) {
    *i_alpha = iu;
    *i_beta  = -(iu + 2 * iw) * _1_SQRT3;  // 等幅值变换
}
```

**Park变换** - 静止坐标系到旋转坐标系：
```c
void Park_Transform(float32_t ialpha, float32_t ibeta, float32_t eAngle,
                    float32_t* id, float32_t* iq) {
    float32_t sinTheta = arm_sin_f32_tab(eAngle);  // 查表法提高效率
    float32_t cosTheta = arm_cos_f32_tab(eAngle);
    
    *id = ialpha * cosTheta + ibeta * sinTheta;
    *iq = ialpha * (-sinTheta) + ibeta * cosTheta;
}
```

#### 3.2.4 三重闭环控制系统

**电流环** (最内环，最高频率)：
- 输入：Id_ref, Iq_ref (目标电流)
- 输出：Ud, Uq (dq轴电压)
- 频率：与PWM频率同步

**速度环** (中间环)：
- 输入：速度目标值
- 输出：Iq_ref (q轴目标电流)
- 频率：通常为电流环的1/5-1/10

**位置环** (最外环，最低频率)：
- 输入：位置目标值  
- 输出：速度目标值
- 频率：通常为速度环的1/5-1/10

#### 3.2.5 SVPWM空间矢量调制
```c
void SetSVPWM(float32_t motorNum, float32_t Uq, float32_t Ud, float32_t eAngle) {
    // 1. 反Park变换: dq -> αβ
    // 2. SVPWM算法计算三相占空比
    // 3. 更新TIM1/TIM8的比较寄存器
}
```

#### 3.2.6 电机参数自学习
- **`Check_Zero_Angle()`**: 零电角度标定，确保转子磁极与编码器零位对齐
- **`Check_Dir()`**: 电机旋转方向与编码器方向一致性检测

### 3.3. 编码器驱动模块

#### 3.3.1 AS5600磁编码器 (I2C接口)
**技术规格：**
- 分辨率：12位 (4096步/圈)
- 接口：I2C (地址: 0x36)
- 更新频率：高达1kHz
- 通信可靠性：适合中等精度应用

**核心数据结构：**
```c
typedef struct __AS5600STRUCT {
    int         motorNum;           // 电机编号(0或1)
    uint16_t    rawAngle;          // 原始角度值 0-4095
    float32_t   angle;             // 弧度值 0-2π
    float32_t   velocity;          // 角速度 rad/s
    int32_t     numOfCircles;      // 累计圈数（支持正负转）
    float32_t   absDegAngle;       // 绝对角度（多圈）
    uint32_t    lastTs;            // 时间戳（用于速度计算）
} AS5600;
```

**API函数：**
- `AS5600_Init()`: I2C总线初始化
- `I2C1_AS5600_GetAngle()` / `I2C2_AS5600_GetAngle()`: 读取双通道角度
- `AS5600_Get_Vel()`: 高精度速度计算

#### 3.3.2 AS5047P磁编码器 (SPI接口)  
**技术规格：**
- 分辨率：14位 (16384步/圈)
- 接口：SPI (高速串行)
- 更新频率：高达28kHz  
- 通信可靠性：适合高精度应用

**优势：**
- 更高的角度分辨率
- 更快的数据更新率
- 更好的抗干扰能力
- 支持差分信号传输

#### 3.3.3 多圈位置跟踪算法
两种编码器都实现了智能的多圈位置跟踪：

```c
// 圈数计算逻辑
if (currentAngle - lastAngle > π) {
    numOfCircles--;  // 逆时针越过零点
} else if (lastAngle - currentAngle > π) {  
    numOfCircles++;  // 顺时针越过零点
}

// 绝对位置 = 当前角度 + 圈数 * 2π
absolutePosition = angle + numOfCircles * 2π;
```

#### 3.3.4 速度计算算法
采用时间差分法计算实时角速度：

```c
float32_t dt = (currentTime - lastTime) / 1000000.0f;  // 转换为秒
float32_t velocity = (currentAngle - lastAngle) / dt;   // rad/s
```

包含智能滤波处理，避免零点跳变导致的速度突变。

### 3.4. `Motor.h` - 电机控制框架

#### 3.4.1 电机工作模式
```c
typedef enum {
    MODE_OPEN =     0,  // 开环控制模式
    MODE_CURRENT =  1,  // 电流环控制模式  
    MODE_VELOCITY = 2,  // 速度环控制模式
    MODE_POSITION = 3   // 位置环控制模式
} MotorMode;
```

#### 3.4.2 电机物理参数结构
```c
typedef struct __MOTORSTRUCT {
    int8_t    motorNum;      // 电机编号 (0或1)
    int8_t    dir;           // 旋转方向标志
    int8_t    polePairs;     // 极对数 (本项目为7)
    float32_t zeroAngle;     // 电角度零点
    uint8_t   sector;        // SVPWM扇区
} Motor;
```

#### 3.4.3 电流采样参数
```c
// TP181A1电流传感器参数
static float32_t ADC_MAX    = 4096.0f;    // 12位ADC
static float32_t V_REF      = 3.3f;       // ADC基准电压  
static float32_t R_SHUNT    = 0.01f;      // 10mΩ采样电阻
static float32_t GAIN       = 50.0f;      // TP181A1增益
```

#### 3.4.4 控制环路数据结构
系统为每个电机定义了完整的控制环路变量：

**电流环 (CurrentLoop):**
- `iu, iv, iw`: 三相电流采样值
- `ialpha, ibeta`: Clarke变换后的αβ电流  
- `id, iq`: Park变换后的dq电流
- `idr, iqr`: dq轴目标电流
- `Ud, Uq`: dq轴输出电压

**速度环 (VelLoop):**
- `velocity`: 实际角速度
- `velocityTar`: 目标角速度  
- `velocityLast`: 上次速度值

**位置环 (PosLoop):**  
- `position`: 当前位置
- `positionTar`: 目标位置
- `positionLast`: 上次位置值

### 3.5. `Filter.c` - 数字滤波算法

#### 3.5.1 移动平均滤波器
专为消除ADC采样噪声设计的滤波算法：

```c
struct MovingAverageFilter {
    float32_t* buffer;       // 动态分配的环形缓冲区
    uint8_t    window_size;  // 滤波窗口大小
    uint8_t    index;        // 当前索引位置  
    float32_t  sum;          // 累加和（提高计算效率）
};
```

#### 3.5.2 滤波器应用场景
**电压监测滤波** (窗口大小: 5)：
```c
MovingAvg_Init(&vol_avg_filter, 5);
Voltage_ADC_value = MovingAvg_Update(&vol_avg_filter, raw_adc_value);
```

**温度监测滤波** (窗口大小: 20)：
```c  
MovingAvg_Init(&temp1_avg_filter, 20);
temperature1 = MovingAvg_Update(&temp1_avg_filter, temp_raw_value);
```

#### 3.5.3 算法特点
- **低内存占用**: 动态分配，仅使用必要的存储空间
- **高计算效率**: 采用累加和算法，避免重复计算
- **实时性好**: O(1)时间复杂度的更新算法

## 4. API参考

### `FOC.h`

- `void FOC_Init(void)`: 初始化FOC系统，包括PID、电机参数和编码器。
- `void SetSVPWM(float32_t motorNum, float32_t Uq, float32_t Ud, float32_t eAngle)`: 设置SVPWM输出。
- `void M0_OpeLoop(float32_t Target)`: 电机0开环控制。
- `void M0_CurLoop(void)`: 电机0电流环控制。
- `void M0_VelLoop(void)`: 电机0速度环控制。
- `void M0_PosLoop(void)`: 电机0位置环控制。

### `AS5600.h`

- `void AS5600_Init(void)`: 初始化AS5600传感器。
- `uint8_t I2C1_AS5600_GetAngle(void)`: 从I2C1读取AS5600角度。

### `AS5047.h`

- `void AS5047P_Init(void)`: 初始化AS5047传感器。
- `void SPI2_AS5047P_GetAngle(void)`: 从SPI2读取AS5047角度。

### `Filter.h`

- `void MovingAvg_Init(struct MovingAverageFilter* filter, uint8_t window_size)`: 初始化移动平均滤波器。
- `float32_t MovingAvg_Update(struct MovingAverageFilter* filter, float32_t input)`: 更新滤波器并返回平均值。

## 5. 如何编译与运行

1.  使用 Keil MDK-ARM 打开 `MDK-ARM/F407FOCtest4.uvprojx` 工程文件。
2.  在 `main.c` 中，根据您的硬件连接，配置 `M0_EncoderType` 和 `M1_EncoderType` 变量。
    ```c
    // 例如: 两个电机都使用AS5047
    uint8_t M0_EncoderType = ENCODER_AS5047;
    uint8_t M1_EncoderType = ENCODER_AS5047;
    ```
3.  点击 "Build" (F7) 按钮编译工程。
4.  连接好 ST-Link 调试器和目标板。
5.  点击 "Download" (F8) 将程序烧录到STM32F407。
6.  打开串口调试助手，波特率设置为115200，可以观察到打印的电机速度信息。
7.  LCD屏幕上会显示系统状态。
