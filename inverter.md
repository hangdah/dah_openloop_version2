# Inverter 开环初始化移植代码

本文用于把本工程的开环 SPWM 移植到另一个 **TMS320F28335 / TI C2000** 工程，包含普通单极性 `Unipolar` 和单极性倍频 `Unipolar_Double_Freq` 两种调制。保留 150 MHz CPU、50 kHz 更新频率、50 Hz 正弦、1000 点查表和原死区参数。

下文给出完整函数体，不使用省略号代替关键代码。代码分为两种：

- **原样复制**：PWM 参数、正弦基础表及模式分派、两路 ePWM 初始化、ADC 初始化、PWM 封锁/解除及两种调制的 PWM 更新函数，直接从当前源码提取，保留函数体和注释。
- **开环移植版**：只保留开环的模式设置、正弦幅值缩放、主入口与 ADC ISR，已明确标注。当前工程默认模式是闭环，不能把原来的 `main()`、`Inverter_AppInit()` 或 `adc_isr()` 整段搬过去。

本文只修改移植文档，不修改当前工程的 C/H 文件。此版不包含 P、QPR、虚拟导纳、反馈滤波、`gInv`、应用状态机、并网、LED、DAC 和调试记录。ADC 保留为现有的周期触发链路，不读取结果作反馈。

## 1. 如何复制与初始化顺序

第 2～7 节的 C 代码块**按顺序合并到目标工程的一个 C 文件**，即可得到完整的开环应用代码；第 2 节提供全部应用层声明。目标工程仍须具备第 8 节列出的 TI 设备支持和链接配置。如果目标工程已有 `main()` 或 `adc_isr()`，应合并对应实现，避免重复定义。

```text
Flash 函数段复制（Flash 工程）
    → InitSysCtrl / InitFlash（Flash 工程）
    → 关闭中断，初始化 PIE 和中断向量
    → TBCLKSYNC = 0
    → SPWM_Mode_Ctr_Init：选择 Unipolar 或 Unipolar_Double_Freq，环路为 Open_Loop
    → SPWM_PWM_Value_Init：周期参数及死区寄存器
    → 按模式生成查表：M × sin() 或 0.5 + 0.5 × M × sin()
    → EPWM1_Init + EPWM2_Init：GPIO、时基、同步、AQ、TZ、SOCA
    → PWM_Disable：输出封锁
    → 按模式提交初始比较值：普通单极性输入 0，倍频输入 0.5
    → ADC_Init：SOCA 触发 + ADC 中断
    → TBCLKSYNC = 1，开放中断
    → ADC ISR 累计 5000 次，约 100 ms
    → 清查表索引，PWM_Enable
    → 每次 ADC ISR 查一个表点并更新 PWM
```

当前 `M = 0.78`。普通单极性的表值为 `M × sin()`；倍频的表值为 `0.5 + 0.5 × M × sin()`，已包含 0.5 偏置，更新 PWM 时不要再次加偏置。两种开环均不使用闭环的 `Ref_Voltage_Peak = 60`，不保证输出电压恒定，输出随直流输入、功率级及负载变化。

## 2. 头文件、宏、数据结构、全局变量和声明

此块为移植用依赖集合：两个 SPWM 结构体及 `_Mode_Controller` 原样复制自 [spwm_function.h](APP/APP_Libraries/spwm_function.h)；枚举仅保留本例使用的值。目标代码不需要包含本工程的 `inverter_app.h`、`inverter_control.h` 等头文件。

```c
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

/* Set to 0 for a RAM-only target project. */
#define _FLASHOK                  1

#define fs                        50000
#define f_sine                    50
#define f_CPU                     150000000
#define SINE_TABLE_POINTS         1000
#define ADC_MODCLK                3
#define INV_MOD_MAX               0.95f
#define INV_MOD_MIN              -0.95f
#define INV_DUTY_MAX               0.95f
#define INV_DUTY_MIN               0.05f
#define INV_AUTO_START_DELAY_TICKS 5000U

enum _Loop_Mode
{
    Open_Loop = 0
};

enum _Start_Mode
{
    NO_Soft_Start = 0
};

enum _Modulation_Mode
{
    Unipolar = 0,
    Unipolar_Double_Freq
};

typedef struct
{
    // SPWM的sine波生成参数
    int16     k;  // phase index
    int16     N;  // 一个周期内的点的个数
    float32   N1; // N的倒数，用于计算
    float32   M;  // 调制比
    float32   pi; // 3.14159
    float32   SineTable[SINE_TABLE_POINTS]; // 用于存储正弦表数据的数组
}_SPWM_Sine;

typedef struct
{
    float32 CPU_Freq;
    // H桥驱动epwm模块的参数
    float32 PWM1_Freq;
    float32 PWM1_TBPRD;
    float32 PWM1_COMP;
    float32 PWM1_Duty;
    float32 PWM1_DeadTime;

    float32 PWM2_Freq;
    float32 PWM2_TBPRD;
    float32 PWM2_COMP;
    float32 PWM2_Duty;
    float32 PWM2_DeadTime;
}_SPWM_PWM;

typedef struct
{
    int16 Loop_Mode;        // 闭环模式选择
    int16 SoftStart_Mode;   // 软启动模式选择
    int16 Modulation_Mode;  // 控制方式选择
}_Mode_Controller;

_SPWM_Sine SPWM = {0};
_SPWM_PWM SPWM_PWM = {0};
_Mode_Controller Mode_Ctr = {0};

volatile Uint16 StartupTicks = 0U;
volatile Uint16 OpenLoopRun = 0U;

#if _FLASHOK
extern Uint16 RamfuncsLoadStart;
extern Uint16 RamfuncsLoadSize;
extern Uint16 RamfuncsRunStart;
#endif

void SPWM_Mode_Ctr_Init(void);
void SPWM_PWM_Value_Init(void);
void SPWM_Sine_Wave_Value_Gen_Init(void);
void SPWM_Standard_Sine_Wave_Value_Gen(void);
void SPWM_Sine_Wave_Value_Gen_For_Unipolar(void);
void SPWM_Sine_Wave_Value_Gen_For_Unipolar_Double_Freq(void);
void SPWM_Sine_Wave_Value_Gen(void);
void EPWM1_Init(Uint16 tbprd);
void EPWM2_Init(Uint16 tbprd);
void PWM_Disable(void);
void PWM_Enable(void);
void SPWM_Update_Unipolar(float32 Modulation_Value);
void SPWM_Update_Unipolar_Double_Freq(float32 Modulation_Value);
void ADC_Init(void);
interrupt void adc_isr(void);
```

两种调制的声明、限幅宏、完整实现和调用分支均已包含。通过第 3.1 节的 `Mode_Ctr.Modulation_Mode` 在初始化时选择，正弦表生成、ePWM2 相位、初始比较值和 ISR 更新函数随该设置匹配。运行期间不要直接修改模式；切换模式需要先封锁输出、停止更新并重新初始化相关表和外设。

## 3. 开环模式、PWM 参数和正弦表

### 3.1 模式配置：开环移植版

原 `SPWM_Mode_Ctr_Init()` 默认选择 `Virtual_Impedance_Loop`。移植版本将环路设为 `Open_Loop`。下面保留普通单极性为默认值；需要单极性倍频时，将第一条赋值改成 `Mode_Ctr.Modulation_Mode = Unipolar_Double_Freq;`，其余配套分支均已提供。

```c
void SPWM_Mode_Ctr_Init(void)
{
    Mode_Ctr.Modulation_Mode = Unipolar; /* Or Unipolar_Double_Freq. */
    Mode_Ctr.Loop_Mode = Open_Loop;
    Mode_Ctr.SoftStart_Mode = NO_Soft_Start;
}
```

### 3.2 PWM 周期和死区：原样复制

来源：[spwm_function.c](APP/spwm_function.c)。这个函数会直接写死区寄存器，因此必须先完成系统时钟初始化，并在暂停 PWM 时基后调用。两路 `TBPRD = 1500`；按 150 MHz 时基，上升/下降沿死区分别为 ePWM1 的 45 个计数和 ePWM2 的 750 个计数。

```c
void SPWM_PWM_Value_Init(void)
{
    SPWM_PWM.CPU_Freq         = f_CPU;                                                // CPU频率写在这里，单位Hz

    SPWM_PWM.PWM1_Freq        = fs;                                                   // 开关频率写在这里，单位Hz
    SPWM_PWM.PWM1_TBPRD       = SPWM_PWM.CPU_Freq / (SPWM_PWM.PWM1_Freq * 2.0f);      // ePWM设置为UpDown模式，TBPRD计算
    SPWM_PWM.PWM1_COMP        = 0.0f;                                                 // Compare值，初始化，无需初始值
    SPWM_PWM.PWM1_Duty        = 0.0f;                                                 // Duty值，初始化，无需初始值
    SPWM_PWM.PWM1_DeadTime    = 0.3f;                                                 // 死区时间写在这里，单位us

    SPWM_PWM.PWM2_Freq        = fs;                                                   // 开关频率写在这里，单位Hz
    SPWM_PWM.PWM2_TBPRD       = SPWM_PWM.CPU_Freq / (SPWM_PWM.PWM2_Freq * 2.0f);      // ePWM设置为UpDown模式，TBPRD计算
    SPWM_PWM.PWM2_COMP        = 0.0f;                                                 // Compare值，初始化，无需初始值
    SPWM_PWM.PWM2_Duty        = 0.0f;                                                 // Duty值，初始化，无需初始值
    SPWM_PWM.PWM2_DeadTime    = 5.0f;                                                 // 死区时间写在这里，单位us

    EALLOW;
    EPwm1Regs.DBRED = (SPWM_PWM.PWM1_DeadTime) * f_CPU / 1000000;   // 上升沿死区时间，根据CPU主频150MHz
    EPwm1Regs.DBFED = (SPWM_PWM.PWM1_DeadTime) * f_CPU / 1000000;   // 下降沿死区时间，根据CPU主频150MHz
    EDIS;

    EALLOW;
    EPwm2Regs.DBRED = (SPWM_PWM.PWM2_DeadTime) * f_CPU / 1000000;   // 上升沿死区时间，根据CPU主频150MHz
    EPwm2Regs.DBFED = (SPWM_PWM.PWM2_DeadTime) * f_CPU / 1000000;   // 下降沿死区时间，根据CPU主频150MHz
    EDIS;
}
```

### 3.3 正弦参数和标准正弦表：原样复制

来源：[spwm_function.c](APP/spwm_function.c)。1000 个点按 50 kHz 每周期读取一个点，对应 50 Hz；如果改变更新频率或表长，必须同步调整两者与参考频率的关系。

```c
void SPWM_Sine_Wave_Value_Gen_Init(void)
{
    SPWM.k  = 0;                    // 循环起始位置
    SPWM.N  = SINE_TABLE_POINTS;    // SineWave的点数与开关频率有关
    SPWM.N1 = 1.0f / SPWM.N;        // N的倒数，用于计算
    SPWM.M  = 0.78f;                 // 调制度
    SPWM.pi = 3.14159f;             // pai值
}

void SPWM_Standard_Sine_Wave_Value_Gen(void)
{
    Uint16 i;
    float32 rad; // 弧度

    // 确保SPWM.N的值是正确的
    if (SPWM.N != SINE_TABLE_POINTS)
    {
        // 如果在外部修改，这里做一个安全状态，确保强制同步
        SPWM.N = SINE_TABLE_POINTS;
        SPWM.N1 = 1.0f / SPWM.N;
    }

    for (i = 0; i < SPWM.N; i++)
    {
        // 计算公式：sin(2 * pi * i / N)
        rad = 2.0f * SPWM.pi * (float32)i * SPWM.N1;
        SPWM.SineTable[i] = sin(rad); // 计算并存储 sin() 的原始值 [-1.0, 1.0]
    }
}
```

### 3.4 正弦缩放：仅开环的移植版

原来的两个缩放函数包含多个闭环分支；下面分别保留两种模式的开环公式，给出完整函数。不能使用电压峰值 60 或电流峰值 0.7 替代开环调制度。

```c
void SPWM_Sine_Wave_Value_Gen_For_Unipolar(void)
{
    Uint16 i;

    SPWM_Standard_Sine_Wave_Value_Gen();

    for (i = 0; i < SPWM.N; i++)
    {
        SPWM.SineTable[i] = SPWM.M * SPWM.SineTable[i];
    }
}

void SPWM_Sine_Wave_Value_Gen_For_Unipolar_Double_Freq(void)
{
    Uint16 i;

    SPWM_Standard_Sine_Wave_Value_Gen();

    for (i = 0; i < SPWM.N; i++)
    {
        SPWM.SineTable[i] = 0.5f * SPWM.M * SPWM.SineTable[i] + 0.5f;
    }
}
```

两种模式共用的 `SPWM_Sine_Wave_Value_Gen()` 按调制枚举分派，完整原文见下方代码块。

```c
void SPWM_Sine_Wave_Value_Gen(void)
{
    // 根据调制方式，生成对应的正弦表
    switch (Mode_Ctr.Modulation_Mode)
    {
        case Unipolar:
            SPWM_Sine_Wave_Value_Gen_For_Unipolar();                // 单极性单频
            break;

        case Unipolar_Double_Freq:
            SPWM_Sine_Wave_Value_Gen_For_Unipolar_Double_Freq();    // 单极性倍频
            break;

        default:
            // 默认按单极性单频处理，也可根据需要改为不处理
            SPWM_Sine_Wave_Value_Gen_For_Unipolar();
            break;
    }
}
```

| 开环模式 | 正弦表公式 | M = 0.78 时表值范围 | PWM 更新限幅 | 启动输入 |
| --- | --- | --- | --- | --- |
| `Unipolar` | `M × sin()` | -0.78～0.78 | -0.95～0.95 | 0 |
| `Unipolar_Double_Freq` | `0.5 + 0.5 × M × sin()` | 0.11～0.89 | 0.05～0.95 | 0.5 |

## 4. 两路 ePWM 寄存器初始化：原样复制

来源：[epwm.c](APP/epwm.c)。以下两个函数完整复制，包括原注释和已注释的可选配置；其中被注释的中断设置不会执行。所调用的 `InitEPwm1Gpio()`、`InitEPwm2Gpio()` 来自 TI 支持文件，第 8 节给出完整实现供核对。

- ePWM1：GPIO0/1，上下计数，零点发出同步与 ADC SOCA。
- ePWM2：GPIO2/3，从 ePWM1 同步。`Unipolar` 分支配置 `TBPHS = 0`，同步后向上计数；`Unipolar_Double_Freq` 分支配置 `TBPHS = TBPRD`，同步后向下计数，形成 180° 载波相移。
- 两路均使用比较影子寄存器、零点装载、互补死区和 TZ 强制低输出。死区计数值已经由第 3.2 节写入。

```c
void EPWM1_Init(Uint16 tbprd){

    InitEPwm1Gpio();
    EALLOW;
    //初始化时间模块
    //SETUP SYNC
    EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;     // 设置计数器为0时发出同步信号
    //ALLOW EACH TIMER TO BESYNC'ED
    EPwm1Regs.TBCTL.bit.PHSEN = TB_DISABLE;         // 主模块不需要相位复位
    EPwm1Regs.TBPHS.half.TBPHS = 0;
    EPwm1Regs.TBCTR = 0x0000;
    EPwm1Regs.TBPRD = tbprd;
    EPwm1Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm1Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm1Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    //初始化比较模块，CC
    //setup shadow register load on zero
    EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;     //影子装载模式
    EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;     //影子装载
    EPwm1Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;   //CTR = 0时装载
    EPwm1Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;   //CTR = 0时装载

    //初始化动作模块，AQ
    //set actions
    EPwm1Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;

    EPwm1Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm1Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm1Regs.AQCTLB.bit.CBD = AQ_SET;

    //初始化死区模块，DB
    EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;      //让epwmA和epwmB有效
    EPwm1Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;           //db输出极性选择，高电平有效互补反向
    EPwm1Regs.DBCTL.bit.IN_MODE = DBA_ALL;      //
    //初始化斩波模块，PC

    //设置错误模块，TZ
    EPwm1Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;          // TZ1 will be one shot signal for EPWM1
    EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO;          // 当错误事件发生时强制ePWM1A的状态
    EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO;          // 当错误事件发生时强制ePWM1B的状态
    EPwm1Regs.TZCLR.all = 0xffff;                   // TZ中断标志位全部清0；
    EPwm1Regs.TZEINT.all = 0;                       // 中断禁止使能；

    // ePWM产生SOCA信号 (用于采样谷值)
    EPwm1Regs.ETSEL.bit.SOCAEN = 1;                 // 使能 ePWM1 的 SOCA 事件
    EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;      // 在计数器为0时触发 (谷值)
    EPwm1Regs.ETPS.bit.SOCAPRD = ET_1ST;            // 每个事件都触发

    // ePWM产生SOCB信号 (用于采样峰值)
//    EPwm1Regs.ETSEL.bit.SOCBEN = 0;                 // 使能 ePWM1 的 SOCB 事件 (禁用SOCAEN)
//    EPwm1Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;       // 在计数器达到周期值时触发 (峰值)
//    EPwm1Regs.ETPS.bit.SOCBPRD = ET_1ST;            // 设置SOCB的预分频

    //ePWM中断
    /**********/
//    EPwm1Regs.ETSEL.bit.INTEN = 0;                  // 使能 ePWM 中断信号 (EPWMx_INT)
//    EPwm1Regs.ETSEL.bit.INTSEL = ET_CTR_ZERO;       // 选择在计数器为0时 (TBCTR = 0x0000) 触发中断事件
//    EPwm1Regs.ETPS.bit.INTPRD = ET_1ST;             // 每个计数周期都触发一次中断
//
//
//    PieVectTable.EPWM1_INT = &epwm1_isr;
//    EDIS;
//    PieCtrlRegs.PIEIER3.bit.INTx1 = 1; // 使能 Group 3 中的第1个中断 (EPWM1_INT)
//    IER |= M_INT3; // 使能CPU中断3 (对应PIE Group 3)
//    EINT;          // 全局中断使能 (Enable Global Interrupts)
    /**********/

    EDIS;

}

void EPWM2_Init(Uint16 tbprd){

    InitEPwm2Gpio();
    EALLOW;
    //初始化时间模块
    //SETUP SYNC
//    EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_DISABLE;
//    EPwm2Regs.TBCTL.bit.PHSEN = TB_DISABLE;
//    EPwm2Regs.TBPHS.half.TBPHS = 0;
    // 将 ePWM2 设置为从模式 (Slave)
    EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;   // 选择同步信号来源为同步输入 (EPWMxSYNCI)，
                                                // ePWM1的同步输出默认连接到ePWM2的同步输入。

    EPwm2Regs.TBCTL.bit.PHSEN = TB_ENABLE;      // 关键：使能相位重载。当收到同步信号时，
                                                // TBCTR 会被 TBPHS 的值重置。
    EPwm2Regs.TBCTR = 0x0000;
    EPwm2Regs.TBPRD = tbprd;                    // 设置值为半周期值 TBPRD
    EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;
    EPwm2Regs.TBCTL.bit.HSPCLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.CLKDIV = TB_DIV1;
    EPwm2Regs.TBCTL.bit.PRDLD = TB_SHADOW;

    if (Mode_Ctr.Modulation_Mode    == Unipolar)    // 单极性调制
    {
        EPwm2Regs.TBPHS.half.TBPHS = 0;             // 设置相位为同相位。
                                                    // ePWM 同步信号是TB_CTR_ZERO触发的
                                                    // 当收到同步事件时，TBCTR 会被 TBPHS 的值重置。
        EPwm2Regs.TBCTL.bit.PHSDIR = TB_UP;         // 同步事件后计数向上
    }
    else    // 单极性倍频调制
    {
        EPwm2Regs.TBPHS.half.TBPHS = tbprd;         // 设置相位为180度。
                                                    // ePWM 同步信号是TB_CTR_ZERO触发的
                                                    // 当收到同步事件时，TBCTR 会被 TBPHS 的值重置。
        EPwm2Regs.TBCTL.bit.PHSDIR = TB_DOWN;       // 同步事件后计数向下
    }

    //初始化比较模块，CC
    //setup shadow register load on zero
    EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;     //影子装载模式
    EPwm2Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;     //影子装载
    EPwm2Regs.CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;   //CTR = 0时装载
    EPwm2Regs.CMPCTL.bit.LOADBMODE = CC_CTR_ZERO;   //CTR = 0时装载

    //初始化动作模块，AQ
    //set actions
    EPwm2Regs.AQCTLA.bit.ZRO = AQ_NO_ACTION;
    EPwm2Regs.AQCTLA.bit.CAU = AQ_CLEAR;
    EPwm2Regs.AQCTLA.bit.CAD = AQ_SET;

    EPwm2Regs.AQCTLB.bit.ZRO = AQ_NO_ACTION;
    EPwm2Regs.AQCTLB.bit.CBU = AQ_CLEAR;
    EPwm2Regs.AQCTLB.bit.CBD = AQ_SET;

    //初始化死区模块，DB
    EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;      //让epwmA和epwmB有效
    EPwm2Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC;           //db输出极性选择，高电平有效互补反向
    EPwm2Regs.DBCTL.bit.IN_MODE = DBA_ALL;      //
    //初始化斩波模块，PC

    //设置错误模块，TZ
    EPwm2Regs.TZSEL.bit.OSHT1 = TZ_ENABLE;          // TZ1 will be one shot signal for EPWM1
    EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO;          // 当错误事件发生时强制ePWM1A的状态
    EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO;          // 当错误事件发生时强制ePWM1B的状态
    EPwm2Regs.TZCLR.all = 0xffff;                   // TZ中断标志位全部清0；
    EPwm2Regs.TZEINT.all = 0;                       // 中断禁止使能；

    // ePWM产生SOCA信号 (用于采样谷值)
    EPwm2Regs.ETSEL.bit.SOCAEN = 0;                 // 使能 ePWM2 的 SOCA 事件
    EPwm2Regs.ETSEL.bit.SOCASEL = ET_CTR_ZERO;      // 在计数器为0时触发 (谷值)
    EPwm2Regs.ETPS.bit.SOCAPRD = ET_1ST;            // 每个事件都触发

    // ePWM产生SOCB信号 (用于采样峰值)
    EPwm2Regs.ETSEL.bit.SOCBEN = 0;                 // 使能 ePWM2 的 SOCB 事件 (禁用SOCAEN)
    EPwm2Regs.ETSEL.bit.SOCBSEL = ET_CTR_PRD;       // 在计数器达到周期值时触发 (峰值)
    EPwm2Regs.ETPS.bit.SOCBPRD = ET_1ST;            // 设置SOCB的预分频

    EDIS;

}
```

## 5. PWM 封锁、解除与开环占空比更新：原样复制

来源：[epwm.c](APP/epwm.c)、[spwm_function.c](APP/spwm_function.c)。`PWM_Disable()` 触发软件 OST，`PWM_Enable()` 清除 OST；二者不停止时基，所以封锁期间 ADC 仍可获得 SOCA 节拍。

`SPWM_Update_Unipolar()` 接收正负调制量并按半周处理比较值；`SPWM_Update_Unipolar_Double_Freq()` 接收已带 0.5 偏置的占空比，将相同比较值写入两路 CMPA，配合 ePWM2 的 180° 载波相移工作。两者都是完整原函数。

```c
#pragma CODE_SECTION(PWM_Disable, ".TI.ramfunc")
void PWM_Disable(void)
{
    EALLOW;
    // 通过软件强制一个单次触发(One-Shot)事件
    // 触发动作取决于TZCTL中定义的动作，如TZ_FORCE_LO
    EPwm1Regs.TZFRC.bit.OST = 1;
    EPwm2Regs.TZFRC.bit.OST = 1;
    EDIS;
}

#pragma CODE_SECTION(PWM_Enable, ".TI.ramfunc")
void PWM_Enable(void)
{
    EALLOW;

    // 为了恢复PWM输出，在使能前，必须先清除故障标志
    // 如果强制触发OST，这里需要清除OST标志位
    // 写1到TZCLR相应位会清除该标志
    EPwm1Regs.TZCLR.bit.OST = 1;
    EPwm2Regs.TZCLR.bit.OST = 1;

    // 可选的控制策略：在使能时刻，如果PI控制器状态或PWM计算异常，
    // 确保一个软启动或预充的“安全状态”
    // I_PI.Out = 0.0f;
    // I_PI.Error2 = 0.0f;
    // EPwm1Regs.TBCTR = 0;

    EDIS;
}

#pragma CODE_SECTION(SPWM_Update_Unipolar, ".TI.ramfunc")
void SPWM_Update_Unipolar(float32 Modulation_Value)
{
    Uint16 compare_val = 0;

    // PWM硬件入口执行最终限幅，防止比较值越界
    if(Modulation_Value > INV_MOD_MAX)
    {
        Modulation_Value = INV_MOD_MAX;
    }
    else if(Modulation_Value < INV_MOD_MIN)
    {
        Modulation_Value = INV_MOD_MIN;
    }

    // 判断调制波极性 (逻辑简单分部)
    if (Modulation_Value >= 0)
    {
        // --- 正半周 ---
        // 直接使用 Modulation_Value，因为它已经正数
        compare_val = (Uint16)(SPWM_PWM.PWM1_TBPRD * Modulation_Value);

        EALLOW;
        EPwm1Regs.CMPA.half.CMPA = compare_val;                     // EPWM1导通
        EPwm2Regs.CMPA.half.CMPA = SPWM_PWM.PWM2_TBPRD + 1.0f;      // EPWM2A强制为1
        EDIS;
    }
    else
    {
        // --- 负半周 ---
        // 使用 1+Modulation_Value 来替代
        compare_val = (Uint16)(SPWM_PWM.PWM1_TBPRD * (1 + Modulation_Value) );

        EPwm1Regs.CMPA.half.CMPA = compare_val; // EPWM1导通
        EPwm2Regs.CMPA.half.CMPA = 0;           // EPWM2A强制为0
    }
}
```

```c
#pragma CODE_SECTION(SPWM_Update_Unipolar_Double_Freq, ".TI.ramfunc")
void SPWM_Update_Unipolar_Double_Freq(float32 Modulation_Value)
{
    /* 使用此函数时，IO口和模块需要注意：
        ePWM1A -> HA
        ePWM1B -> LA
        ePWM2A -> LB
        ePWM2B -> HB
    */
    Uint16 compare_val;

    // 倍频调制函数的输入是带0.5偏置的占空比
    if(Modulation_Value > INV_DUTY_MAX)
    {
        Modulation_Value = INV_DUTY_MAX;
    }
    else if(Modulation_Value < INV_DUTY_MIN)
    {
        Modulation_Value = INV_DUTY_MIN;
    }

    compare_val = (Uint16)(SPWM_PWM.PWM1_TBPRD * Modulation_Value);

    // 更新寄存器
    EPwm1Regs.CMPA.half.CMPA = compare_val;
    EPwm2Regs.CMPA.half.CMPA = compare_val;
}
```

倍频模式的桥臂接线按原函数注释为：ePWM1A→HA、ePWM1B→LA、ePWM2A→LB、ePWM2B→HB，需与目标板核对。两路载波频率和 ADC 更新节拍仍保持 50 kHz。这里保留原来的 ePWM1 0.3 μs、ePWM2 5 μs 死区，没有为倍频模式自动改成相同死区。

## 6. ADC 初始化：原样复制

来源：[adc.c](APP/adc.c)，`ADC_MODCLK = 3` 来自 [adc.h](APP/APP_Libraries/adc.h)。保留原工程的 ePWM1 SOCA → ADC SEQ1 → ADC ISR 链路，以减少触发方式变化。虽然本例不使用反馈，ADC 仍完成四组 A0/B0 同步采样并产生 50 kHz 更新中断。

`InitAdc()` 来自 TI 支持库，内部调用 ADC 校准、模拟电路上电及 5 ms 等待；它的延时函数段也需要正确装载到 RAM。

```c
void ADC_Init(void)
{

    // 1. 复位ADC寄存器配置
    InitAdc();

    EALLOW;

    // 2. 配置ADC时钟
    AdcRegs.ADCTRL3.bit.ADCCLKPS = ADC_MODCLK;

    // 3. 配置中断向量表
    PieVectTable.ADCINT = &adc_isr;
    PieCtrlRegs.PIEIER1.bit.INTx6 = 1;
    IER |= M_INT1;

    // 4. 配置转换模式
    AdcRegs.ADCTRL1.bit.SEQ_CASC    = 1;    //0 (Dual Mode) = SEQ1 最多只能使用 8 个 (CONV00-07)，SEQ2 不可用。级联模式下使用双排序器1 (Cascaded Mode)，SEQ1 和 SEQ2 级联，共用一个 16 个通道的序列。
    AdcRegs.ADCTRL1.bit.CONT_RUN    = 0;    //Continuous Run，0 = 同步采样模式，ADC转换器只在收到触发信号时进行一次。1 = 连续运行模式，ADC转换器完成一次转换后会自动开始下一次，无需触发信号。
    AdcRegs.ADCTRL1.bit.ACQ_PS      = 0;    //Acquisition (Sample) Window Prescaler，采样时间 = (ACQ_PS + 1) * ADCCLK，取决于。
    AdcRegs.ADCTRL3.bit.SMODE_SEL   = 1;    //0 = 顺序采样模式 (Sequential Sampling Mode)，1 = 同步采样模式 (Simultaneous Sampling Mode)

    // 5. 配置 SEQ1 (由 ePWM_SOCA 触发)
    AdcRegs.ADCMAXCONV.bit.MAX_CONV1 = 0x3;
    AdcRegs.ADCCHSELSEQ1.bit.CONV00  = 0x0;
    AdcRegs.ADCCHSELSEQ1.bit.CONV01  = 0x0;
    AdcRegs.ADCCHSELSEQ1.bit.CONV02  = 0x0;
    AdcRegs.ADCCHSELSEQ1.bit.CONV03  = 0x0;

    // 6. 配置 SEQ2 (由 ePWM_SOCB 触发)
//    AdcRegs.ADCMAXCONV.bit.MAX_CONV2 = 0x3;
//    AdcRegs.ADCCHSELSEQ2.bit.CONV04  = 0x0;
//    AdcRegs.ADCCHSELSEQ2.bit.CONV05  = 0x1;
//    AdcRegs.ADCCHSELSEQ2.bit.CONV06  = 0x8;
//    AdcRegs.ADCCHSELSEQ2.bit.CONV07  = 0x9;

    // 7. 配置触发源和中断使能
    AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1 = 1;
    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ1   = 1;
    AdcRegs.ADCTRL2.bit.INT_MOD_SEQ1   = 0; // 每次都中断
//    AdcRegs.ADCTRL2.bit.EPWM_SOCB_SEQ2 = 1;
//    AdcRegs.ADCTRL2.bit.INT_ENA_SEQ2   = 1;

    EDIS;
}
```

## 7. 开环 ADC ISR 与主入口：移植整合版

以下两个函数为移植用的完整实现，**不是当前 `main.c` / `adc.c` 的原文**。保留原初始化顺序与约 100 ms 启动等待，去掉所有应用层、反馈和闭环依赖。

新增移植变量只有 `StartupTicks`（启动计数）和 `OpenLoopRun`（开环更新使能）。沿用旧 `SPWM.k` 作为查表索引。ISR 中显式执行 `RST_SEQ1`，让后续 SOCA 从序列起点重新采样；这是移植版相对原 ISR 增加的语句，寄存器定义见 `DSP2833x_Adc.h`。Flash 路径还显式调用 TI `InitFlash()`，当前原 `main()` 没有该调用。

### 7.1 开环中断

```c
#pragma CODE_SECTION(adc_isr, ".TI.ramfunc")
interrupt void adc_isr(void)
{
    if (AdcRegs.ADCST.bit.INT_SEQ1 == 1)
    {
        if (StartupTicks < INV_AUTO_START_DELAY_TICKS)
        {
            StartupTicks++;
        }

        if (OpenLoopRun)
        {
            if (SPWM.k >= SPWM.N)
            {
                SPWM.k = 0;
            }

            if (Mode_Ctr.Modulation_Mode == Unipolar)
            {
                SPWM_Update_Unipolar(SPWM.SineTable[SPWM.k]);
            }
            else if (Mode_Ctr.Modulation_Mode == Unipolar_Double_Freq)
            {
                SPWM_Update_Unipolar_Double_Freq(SPWM.SineTable[SPWM.k]);
            }
            else
            {
                PWM_Disable();
                OpenLoopRun = 0U;
            }
            SPWM.k++;
        }

        AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
        AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    }

    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
```

### 7.2 主函数

```c
void main(void)
{
    DINT;

#if _FLASHOK
    memcpy((uint16_t *)&RamfuncsRunStart,
           (uint16_t *)&RamfuncsLoadStart,
           (unsigned long)&RamfuncsLoadSize);
#endif

    InitSysCtrl();

#if _FLASHOK
    InitFlash();
#endif

    DINT;
    InitPieCtrl();
    IER = 0x0000;
    IFR = 0x0000;
    InitPieVectTable();

    EALLOW;
    PieCtrlRegs.PIEACK.all = 0xFFFF;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;
    EDIS;

    StartupTicks = 0U;
    OpenLoopRun = 0U;

    SPWM_Mode_Ctr_Init();
    SPWM_PWM_Value_Init();
    SPWM_Sine_Wave_Value_Gen_Init();
    SPWM_Sine_Wave_Value_Gen();

    EPWM1_Init((Uint16)SPWM_PWM.PWM1_TBPRD);
    EPWM2_Init((Uint16)SPWM_PWM.PWM2_TBPRD);
    PWM_Disable();

    if (Mode_Ctr.Modulation_Mode == Unipolar)
    {
        SPWM_Update_Unipolar(0.0f);
    }
    else if (Mode_Ctr.Modulation_Mode == Unipolar_Double_Freq)
    {
        SPWM_Update_Unipolar_Double_Freq(0.5f);
    }

    ADC_Init();
    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;

    EALLOW;
    SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;
    EDIS;

    EINT;
    ERTM;

    while (1)
    {
        if ((!OpenLoopRun) &&
            (StartupTicks >= INV_AUTO_START_DELAY_TICKS) &&
            ((Mode_Ctr.Modulation_Mode == Unipolar) ||
             (Mode_Ctr.Modulation_Mode == Unipolar_Double_Freq)))
        {
            DINT;
            SPWM.k = 0;
            PWM_Enable();
            OpenLoopRun = 1U;
            EINT;
        }
    }
}
```

启动等待期间 `OpenLoopRun = 0`，不会推进正弦索引；时基与 ADC 运行，普通单极性的初始输入为 0，倍频为 0.5，初始比较值可按影子寄存器规则装载。累计 5000 次中断后主循环解除输出封锁，后续 ISR 从表的第 0 点开始调用对应模式的 PWM 更新函数。两种模式均沿用 ePWM1 SOCA 的 50 kHz 更新节拍，表长仍为 1000 点，不因选择倍频就把查表更新率或基波频率翻倍。100 ms 是等待时间，此例没有幅值渐增的软启动。

## 8. TI 底层依赖与 GPIO 完整代码

第 2～7 节包含本例全部应用代码；芯片系统函数继续使用目标工程的匹配 TI 支持库，不需要把原工程所有 APP 模块加入目标工程。

| 目标工程需要提供 | 当前工程对应文件 | 用途 |
| --- | --- | --- |
| 设备头文件与寄存器定义 | `DSP2833x_Libraries/include/`、`DSP2833x_GlobalVariableDefs.c` | `Uint16`、`float32`、寄存器、PWM 宏 |
| 系统时钟和 Flash 支持 | `DSP2833x_SysCtrl.c` | `InitSysCtrl()`、`InitFlash()` 及其内部调用 |
| PIE 初始化 | `DSP2833x_PieCtrl.c`、`DSP2833x_PieVect.c`、`DSP2833x_DefaultIsr.c` | 中断控制器、默认向量及默认 ISR |
| PWM GPIO | `DSP2833x_EPwm.c` | `InitEPwm1Gpio()`、`InitEPwm2Gpio()` |
| ADC 上电/校准 | `DSP2833x_Adc.c`、`DSP2833x_ADC_cal.asm` | `InitAdc()`、`ADC_cal()` |
| 延时与启动 | `DSP2833x_usDelay.asm`、`DSP2833x_CodeStartBranch.asm` | `DELAY_US`、启动分支 |
| 链接文件 | `F28335.cmd`、`DSP2833x_Headers_nonBIOS.cmd` 或目标工程匹配配置 | Flash/RAM 函数段和寄存器映射 |
| C 运行库 | 目标工具链匹配的 RTS/数学库 | `sin()`、`memcpy()` |

以上 C 文件位于 `DSP2833x_Libraries/source/`，汇编位于 `DSP2833x_Libraries/asm/`，链接文件位于 `DSP2833x_Libraries/cmd/`。沿用目标工程已有的匹配支持文件，避免重复加入同名函数或寄存器定义。

### 8.1 系统初始化入口：原样复制供核对

来源：[DSP2833x_SysCtrl.c](DSP2833x_Libraries/source/DSP2833x_SysCtrl.c)。该函数及内部函数通常由上述支持文件提供，不需在第 2～7 节的应用 C 文件中重复定义。

```c
void InitSysCtrl(void)
{

   // Disable the watchdog
   DisableDog();

   // Initialize the PLL control: PLLCR and DIVSEL
   // DSP28_PLLCR and DSP28_DIVSEL are defined in DSP2833x_Examples.h
   InitPll(DSP28_PLLCR,DSP28_DIVSEL);

   // Initialize the peripheral clocks
   InitPeripheralClocks();
}
```

它关闭看门狗、配置 PLL、开启外设时钟。当前项目 `DSP28_PLLCR = 10`、`DSP28_DIVSEL = 2`；`f_CPU = 150 MHz` 必须与目标晶振/PLL 的真实时钟一致。`InitPeripheralClocks()` 中还会操作 `TBCLKSYNC`，所以应用在调用后再次暂停时基。

### 8.2 ePWM GPIO：原样复制

来源：[DSP2833x_EPwm.c](DSP2833x_Libraries/source/DSP2833x_EPwm.c)。如果目标已经编译该 TI 文件，不要再次复制定义；如果只提取这两个 GPIO 函数，则完整代码如下。

```c
void InitEPwm1Gpio(void)
{
   EALLOW;
   
/* Enable internal pull-up for the selected pins */
// Pull-ups can be enabled or disabled by the user. 
// This will enable the pullups for the specified pins.
// Comment out other unwanted lines.

    GpioCtrlRegs.GPAPUD.bit.GPIO0 = 0;    // Enable pull-up on GPIO0 (EPWM1A)
    GpioCtrlRegs.GPAPUD.bit.GPIO1 = 0;    // Enable pull-up on GPIO1 (EPWM1B)   
   
/* Configure ePWM-1 pins using GPIO regs*/
// This specifies which of the possible GPIO pins will be ePWM1 functional pins.
// Comment out other unwanted lines.

    GpioCtrlRegs.GPAMUX1.bit.GPIO0 = 1;   // Configure GPIO0 as EPWM1A
    GpioCtrlRegs.GPAMUX1.bit.GPIO1 = 1;   // Configure GPIO1 as EPWM1B
   
    EDIS;
}

void InitEPwm2Gpio(void)
{
   EALLOW;
	
/* Enable internal pull-up for the selected pins */
// Pull-ups can be enabled or disabled by the user. 
// This will enable the pullups for the specified pins.
// Comment out other unwanted lines.

    GpioCtrlRegs.GPAPUD.bit.GPIO2 = 0;    // Enable pull-up on GPIO2 (EPWM2A)
    GpioCtrlRegs.GPAPUD.bit.GPIO3 = 0;    // Enable pull-up on GPIO3 (EPWM3B)

/* Configure ePWM-2 pins using GPIO regs*/
// This specifies which of the possible GPIO pins will be ePWM2 functional pins.
// Comment out other unwanted lines.

    GpioCtrlRegs.GPAMUX1.bit.GPIO2 = 1;   // Configure GPIO2 as EPWM2A
    GpioCtrlRegs.GPAMUX1.bit.GPIO3 = 1;   // Configure GPIO3 as EPWM2B
   
    EDIS;
}
```

原 GPIO2/3 函数注释中的 `EPWM3B` 为原注释，实际寄存器配置对应 GPIO3 的 ePWM2B。

### 8.3 Flash 函数段配置

Flash 工程的 `InitFlash()`、延时函数以及第 5/7 节用 `#pragma CODE_SECTION` 标记的函数，需要在 RAM 地址执行。当前工程使用下面的 GROUP（摘自 [F28335.cmd](DSP2833x_Libraries/cmd/F28335.cmd) 的新编译器分支）：

```text
GROUP
{
  .TI.ramfunc : {}
  ramfuncs    : {}
} LOAD = FLASHD,
  RUN = RAML0,
  LOAD_START(_RamfuncsLoadStart),
  LOAD_END(_RamfuncsLoadEnd),
  RUN_START(_RamfuncsRunStart),
  SIZE(_RamfuncsLoadSize),
  PAGE = 0
```

此片段应合并在目标链接文件的 `SECTIONS` 内，并使用目标实际存在且容量足够的 Flash/RAM 区域。当前工程为 COFF ABI，C 符号与链接符号采用上述下划线形式；目标若为 EABI，需要使用匹配的链接符号命名。不要在已有同类段配置时重复添加。

RAM 工程将 `_FLASHOK` 设为 0，并确认 `.TI.ramfunc`、`ramfuncs` 已直接分配到 RAM；此时不执行上述复制和 `InitFlash()`。

## 9. 移植时需要核对的参数

| 项目 | 本文沿用值/行为 | 目标工程要核对的内容 |
| --- | --- | --- |
| 芯片与时钟 | F28335，150 MHz | 晶振、PLL、CPU 时钟及 `CPU_RATE` 延时宏 |
| PWM 频率 | 50 kHz，`TBPRD = 1500` | 上下计数及两级分频均为 1 |
| 调制方式 | `Unipolar` / `Unipolar_Double_Freq` 初始化时二选一 | 表值格式、ePWM2 相位、启动输入和 ISR 更新函数必须一致 |
| 正弦频率 | 1000 点，50 Hz | 实际 ADC 中断频率与表长 |
| 开环调制度 | `SPWM.M = 0.78`，最终限幅 ±0.95 | 目标直流电压、负载及所需输出 |
| 死区 | ePWM1 0.3 μs，ePWM2 5 μs | 功率器件、驱动延时；本文未代替目标硬件重新设计 |
| 输出引脚 | GPIO0/1、GPIO2/3 | 目标板桥臂连接和驱动极性 |
| 倍频桥臂连接 | 原函数注明 ePWM1A→HA、ePWM1B→LA、ePWM2A→LB、ePWM2B→HB | 尤其核对第二桥臂的上下管连接，不能仅切换软件模式而忽略接线 |
| ADC | SOCA，四组 A0/B0 同步采样 | 引脚与其他业务是否冲突，ADC ISR 是否已有用途 |
| 启动 | 自动等待约 100 ms 后解除 OST | 目标启停条件；需要手动启动时合并目标已有逻辑 |
| Trip Zone | 选择 TZ1，软件 OST 封锁 | 本初始化没有调用 `InitTzGpio()`，不能由此认定外部 TZ1 通路完整 |

本例保留软件 OST 封锁接口，不包含原工程的软件故障状态机或过流/过压检测。完整函数及调用关系已作静态核对；尚未在目标工程构建，也未下载到硬件验证。
