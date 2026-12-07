# Boost + LLC + Inverter 开环工程

## 项目链接

- 个人主页：[hangdah.github.io](https://hangdah.github.io/)
- 项目地址：[hangdah/dah_openloop_version2](https://github.com/hangdah/dah_openloop_version2)

## 工程目的

基于 TI TMS320F28335，构建 Boost + LLC + Inverter 三级开环控制工程，用于 PWM 驱动、逆变调制及各功率级联调。
ePWM1 对应 Boost，ePWM2 对应 LLC，ePWM3/4 对应 Inverter；当前不启用 ADC SOC 和闭环控制。

## 软件架构

```text
main.c                       程序入口
└─ APP/power_app.c           系统初始化、功率级启动和前台调度
   ├─ APP/epwm_openloop.c    ePWM1/2 共用开环实现，分别管理 Boost 和 LLC
   └─ APP/inverter.c         ePWM3/4 逆变调制、正弦查表和更新中断
APP/epwm.c                   底层 ePWM 外设配置
APP/APP_Libraries/           模块头文件与句柄定义
DSP2833x_Librsries/          芯片支持代码、启动代码和链接文件
```

主流程依次调用 `PowerApp_Init()`、`PowerApp_Start()`，随后循环执行 `PowerApp_BackgroundTask()`。
ePWM1/2 直接启动；逆变器由 ePWM3 中断更新，确认同步事件到达且默认 100 ms 等待时间满足后启动 SPWM。

## ePWM 时基与载波相位同步

各级配置频率保持为 Boost 160 kHz、LLC 300 kHz、逆变器 50 kHz。各模块使用同一系统时钟，当前均为不分频、增减计数模式；频率由各自的 `TBPRD` 决定，实际频率受周期计数取整影响。全局时基同步启动后，再通过一次软件同步建立 ePWM3/ePWM4 约 180° 的载波相位差。

### 时基启动与一次性同步

`PowerApp_Init()` 在初始化各级 PWM 前调用 `EPWM_TimeBase_Freeze()`，将 `TBCLKSYNC` 置 0。配置期间时基冻结，各级功率输出保持 Trip-Zone 封锁。

`PowerApp_Start()` 按以下顺序执行：

1. 请求启动已初始化的 Boost 和 LLC，逆变器继续保持封锁。
2. 调用 `EPWM_TimeBase_Start()`，将 `TBCLKSYNC` 置 1，启动所有 ePWM 时基。
3. 向 ePWM2/3/4 的 `TBSTS.SYNCI` 写 1，清除旧同步事件锁存标志。
4. 调用一次 `EPWM_SoftwareSync()`，通过 `EPwm1Regs.TBCTL.bit.SWFSYNC = 1` 发出软件同步脉冲。
5. 开放全局中断，由 ePWM3 零点中断累计逆变器启动等待次数。

软件同步仅在启动流程中调用一次，不在 PWM ISR 中周期调用。ePWM1/2 的相位装载均禁用，同步脉冲不重装 Boost、LLC 的计数器；这两个不同频率的功率级继续按各自周期运行。

### 同步路径与相位配置

当前应用使用 `EPWM1_Init()`、`EPWM2_Init()` 以及 `Inverter_EPWM3_Init()`、`Inverter_EPWM4_Init()` 配置同步关系：

| 模块 | 同步路径及作用 | `SYNCOSEL` | `PHSEN` | 相位装载与方向 |
| --- | --- | --- | --- | --- |
| ePWM1 | 发出软件同步，分发至 ePWM2、ePWM4 | `TB_SYNC_IN` | `TB_DISABLE` | 不重装计数器 |
| ePWM2 | 将 ePWM1 同步脉冲转发至 ePWM3 | `TB_SYNC_IN` | `TB_DISABLE` | 不重装计数器 |
| ePWM3 | 经 ePWM2 接收同步，不输出同步脉冲 | `TB_SYNC_DISABLE` | `TB_ENABLE` | `TBPHS = 0`，`PHSDIR = TB_UP` |
| ePWM4 | 直接接收 ePWM1 同步，不输出同步脉冲 | `TB_SYNC_DISABLE` | `TB_ENABLE` | `TBPHS = p->PWM.TBPRD`，`PHSDIR = TB_DOWN` |

ePWM3/ePWM4 使用相同的 `TBPRD` 和 TBCLK 分频。同步后，ePWM3 从零点向上计数，ePWM4 从周期峰值向下计数，建立约半个载波周期的相位差；50 kHz 载波下对应约 10 μs。当前载波相位固定为这一配置，两种调制模式仍分别使用原有的正弦表格式和比较值更新算法。

`Inverter_BackgroundTask()` 检查 ePWM2/3/4 的 `TBSTS.SYNCI`。任一路同步事件尚未到达时，逆变器继续保持封锁；全部到达且 `StartupTicks >= StartupDelayTicks`、`AutoStart` 有效时，才从正弦表起点解除 ePWM3/4 的 OST 封锁。该检查在前台执行，不阻塞 ISR。

### 验证状态

同步修改保留了原有 GPIO、频率计算、比较值更新、AQ、死区和 Trip-Zone 配置，ADC SOC 仍关闭。相关代码已通过 TI C2000 编译和链接，尚未完成硬件相位验证。

`TBSTS.SYNCI` 表示同步事件已到达，不代表输出波形相位已实测合格。上板时需确认各级频率，并在固定相同 CMPA 条件下检查 ePWM3A/ePWM4A 的占空比及约 180° 载波相位差。ePWM3 路径比 ePWM4 多经过 ePWM2 一级，可能存在很小的固定传播延迟；应先实测，再判断是否需要补偿，当前未修改 CMPA 或 TBPHS 作延迟补偿。

## 句柄结构

| 功率级 | 句柄类型 | 获取接口 |
| --- | --- | --- |
| Boost | `EPWMOpenLoopController` | `GetEPWM1OpenLoopHandle()` |
| LLC | `EPWMOpenLoopController` | `GetEPWM2OpenLoopHandle()` |
| Inverter | `InverterController` | `GetInverterHandle()` |

句柄采用静态存储，通过指针传递，不使用动态内存。ePWM1/2 各有独立对象，ePWM3/4 共用一个逆变器对象。

| 成员 | 用途 |
| --- | --- |
| `Module` | ePWM1/2 的硬件归属 |
| `Config` | 频率、初始占空比、死区、调制方式等初始化配置 |
| `PWM` | 周期、比较值、死区计数及当前生效参数 |
| `State` | 初始化和运行状态；ePWM1/2 另含在线给定 `Duty` |
| `SineTable` | 仅逆变器具有，保存 1000 点正弦表 |

`Config` 在初始化时应用；ePWM1/2 运行时通过 `State.Duty` 或占空比设置接口调节输出。
