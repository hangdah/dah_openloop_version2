# dah_openloop_version2 — Boost + LLC + Inverter 开环工程

本工程基于 TI C2000 **TMS320F28335** 和 Code Composer Studio（CCS），计划由现有 Boost 控制工程改造为 **Boost + LLC + Inverter 三级开环控制工程**，用于各级驱动波形调试、分级启动和整机开环实验。

**当前阶段：Boost、LLC 与 Inverter 开环发波。** 主程序直接启动 ePWM1（Boost）和 ePWM2（LLC）；ePWM3/4（Inverter）完成初始化后，由 ePWM3 的 50 kHz 中断计时，等待约 100 ms 再自动启动查表 SPWM。不启动 ADC、Timer1 状态机或闭环算法。

## 当前开环配置与调参

| 项目 | ePWM1（Boost） | ePWM2（LLC） |
| --- | --- | --- |
| 默认开关频率给定 | 160 kHz | 300 kHz |
| TBPRD（150 MHz，增减计数，不分频） | 469，实际约 159.915 kHz | 250，实际 300 kHz |
| 默认占空比给定（插入死区前） | 50% | 50% |
| DBRED / DBFED | 均为 15，即 100 ns | 均为 15，即 100 ns |
| 占空比调试变量 | `EPWM1_Duty` | `EPWM2_Duty` |
| 占空比设置接口 | `EPWM1_SetDuty(float duty)` | `EPWM2_SetDuty(float duty)` |

频率和死区默认值集中在 `APP/epwm_app.c` 的 `EPWM1_Config`、`EPWM2_Config`。运行时可通过 CCS 修改两路 `Duty` 变量，前台循环将给定更新到比较寄存器，按原有影子装载时刻生效；也可调用设置接口。占空比应满足 `0 < duty < 1`，且舍入后的比较值不能为 0 或 TBPRD；非法给定保留最近一次有效比较值。受计数分辨率和死区影响，引脚上的实际占空比与给定有差异。

`EPWMApp_Init()` 完成各级初始化并保持输出关闭；`EPWMApp_Start()` 清除 ePWM1/2 软件 Trip、启动时基并开放中断。ePWM1/2 直接发波，ePWM3/4 按下述等待条件启动。旧模板状态机不在当前路径中，TZ1 寄存器配置保留；外部 TZ1 引脚链路仍需核对。ADC、Timer、SCI、DAC、LED 的应用初始化不在当前主流程中。

`boost_app.c/.h` 已更名为 `epwm_app.c/.h`，在 CCS 中刷新工程并重新生成构建文件后再构建。原模板控制算法保留在 `function.c`，句柄更名为 `EPWM1Controller` / `GetEPWM1Handle()`，与当前开环入口分离。

## Inverter 初始化与开环运行

移植依据为 `inverter.md`，实现位于 `APP/inverter.c` 和 `APP/APP_Libraries/inverter.h`。参考代码的 ePWM1/ePWM2 在本工程分别对应 **ePWM3/ePWM4**（GPIO4/5 与 GPIO6/7），与 Boost、LLC 分开管理。

- 两路载波均为 50 kHz，`TBPRD = 1500`；ePWM3 为主模块，ePWM4 为同步从模块。
- 正弦表为 1000 点，调制度默认 0.78，每次 ePWM3 零点中断推进一个点，基波为 50 Hz。
- 沿用文档死区：ePWM3 为 0.3 μs（45 个 TBCLK），ePWM4 为 5 μs（750 个 TBCLK）。
- 继续使用 `epwm.h` 的 `INVERTER_MODULATION_MODE` 宏，默认普通单极性；倍频模式同时切换查表格式、初始比较值和 ePWM4 载波相位。
- 普通单极性的固定桥臂使用 ePWM4 的 AQ 连续软件强制设置高/低电平，命令在零点装载；仅将比较值设为 TBPRD+1 无法主动建立高电平。倍频模式不使用该强制功能。
- 所有 ePWM 的 ADC SOC 保持关闭。周期更新由 `Inverter_EPWM3_ISR()` 完成，不接入参考文档中的 ADC ISR。
- 启动前保持 ePWM3/4 的 OST 封锁；累计 5000 次中断后，前台任务从正弦表第 0 点开始使能输出。100 ms 是等待时间，不是幅值软启动。
- `Inverter_Disable()` 仅封锁 ePWM3/4，并取消本次自动启动。运行中检测到任一路 OST，也封锁这对输出，不自动解除；重新初始化需先冻结时基。

初始化顺序为 `EPWMApp_Init()` 内完成 ePWM1/2 配置和 `Inverter_Init()`，随后 `EPWMApp_Start()` 启动时基和中断。不要在运行中直接更改调制模式或调制度后期望正弦表自动重建。倍频模式的桥臂接线按参考文档映射为 ePWM3A→HA、ePWM3B→LA、ePWM4A→LB、ePWM4B→HB，需核对实际板卡。

已用 TI C2000 22.6.1.LTS 对两种模式分别完成全部 26 个源文件编译及现有 Flash 布局链接，并进行模拟寄存器检查；尚未验证硬件波形、外部 Trip 输入和 50 kHz ISR 实际耗时。

## 改造目标与范围

目标功率链路为：

```text
DC input -> Boost -> LLC -> DC link -> Inverter -> AC output
```

| 功率级 | 开环目标 | 当前状态 |
| --- | --- | --- |
| Boost | 给定占空比开环输出 | 已接入 ePWM1 固定频率、可调占空比发波 |
| LLC | 按给定频率和死区输出开环波形 | 已接入 ePWM2 固定频率、可调占空比发波 |
| Inverter | 按桥型、调制方式、输出频率和幅值给定产生开环波形 | 已接入 ePWM3/4 的两种查表 SPWM 和延时自动启动 |
| 整机调度 | 统一管理各级使能、启动条件、停机和故障关断 | 当前独立启动各级；母线就绪条件、分级联锁和完整三级保护待实现 |

- 三级开环运行时，PWM 给定不由电压、电流 PI/SMC 或 MPPT 反馈调节；ADC 可用于观测、启动条件判断和故障保护。
- 现有 PI、SMC、MPPT 代码作为历史功能保留；是否精简应在后续代码任务中确定。
- 开环运行仍需要死区、输出限幅、启动控制和保护链路。现有 Boost 的参数和实验结论不直接适用于新增功率级。
- 当前目标不包含并网控制、PLL 或 MPPT 接入；逆变输出用途需要结合硬件确认，不能由工程名称推定具备并网能力。

## 代码修改前待确认的信息

| 项目 | 需要确认的内容 |
| --- | --- |
| 功率拓扑 | Boost 开关结构、LLC 半桥/全桥及整流方式、Inverter 桥型与输出滤波器 |
| 驱动映射 | 各开关对应的 ePWM A/B、GPIO、驱动有效电平和关断电平，是否有同步整流驱动 |
| Boost 参数 | 开关频率、占空比初值/目标/边界和斜坡时间 |
| LLC 参数 | 谐振参数、开关频率给定及允许范围、占空比、死区和启动方式 |
| Inverter 参数 | 调制方式、载波频率、输出基波频率、调制比及允许范围、死区和更新周期 |
| 同步与调度 | 各级是否同步、主从时基、相位关系、ADC 触发源和中断预算 |
| 采样与保护 | 各级采样点、ADC 引脚及标定、阈值、硬件故障输入和各级联动关断方式 |
| 启停条件 | 各级使能顺序、母线就绪条件、等待时间、停机顺序和故障恢复条件 |

ePWM1/2 的默认发波参数见上表；其余硬件条件、逆变调制和整机启停条件仍需确认。当前代码构建结果不代表功率实验已验证。

## 后续实施与验收顺序

1. 确认硬件拓扑、资源分配和参数表，核对现有 ADC、PWM 与保护实现。
2. 配置各级开环输出及使能接口，保持上电默认关断，先完成无功率波形检查。
3. 接入分级启动、采样观测和覆盖全部功率级的故障关断，再逐级开展低压限流实验。
4. 完成三级联调，记录构建结果、各级频率/占空比/死区、输出波形和保护结果，再更新实际默认配置。

## 文档分工

- `README.md`：工程目标、源码现状、待确认参数、使用与验证说明。
- `AGENTS.md`：本仓库的开发约束与三级开环改造规则。
- `CLAUDE.md`：Claude Code 的代码入口、架构和实施注意事项；项目约束与 `AGENTS.md` 保持一致。

> 本项目直接控制功率器件，错误的采样标定、PWM 极性、占空比或保护配置可能损坏硬件。首次运行请断开功率级或禁止 PWM 输出，确认波形和保护逻辑后，再使用限流电源进行低压测试。

## 原 Boost 模板功能记录（不在当前主流程中运行）

以下模板配置、算法、调试接口及使用说明保留作历史参考。当前实际入口和默认值以上文“当前开环配置与调参”为准；旧模板的闭环、采样同步和状态机描述不适用于当前启动路径。

- 面向 TMS320F28335，系统时钟为 150 MHz，使用硬件 FPU32。
- ePWM1 工作在增减计数模式，默认开关频率为 20 kHz，占空比限制为 0.1～0.7。
- ePWM 在计数器谷值和峰值分别触发 ADC，实现每个 PWM 周期两次同步采样和控制计算。
- 支持开环、电流单环、电压电流双环三种控制结构。
- 电流内环和电压外环均提供 PI/滑模控制（SMC）选择，其中 PI 为默认环路算法。
- 原工程文档记录开环、电流单环 PI 和电压电流双环 PI 已在配套实验平台验证；本次未复核硬件，三级开环尚未验证，SMC 尚未进行硬件验证。
- 提供上电等待、软启动、运行和故障锁定状态机。
- 使用 ePWM Trip-Zone 实现 PWM 强制关断，并预留软件过流、过压、欠压和短路保护。
- 支持 SCI-A 串口调试输出和 TLV5620 外部 DAC 波形观察。
- 提供扰动观察法（P&O）MPPT 算法模块，便于后续接入光伏控制，但当前未接入主控制流程。

## 原模板默认配置（改造前）

当前源码在 `APP/function.c` 的 `Control_Init()` 中配置为：

| 项目 | 默认值 |
| --- | --- |
| 主控制模式 | 电压电流双环 `CTRL_MODE_DUAL_LOOP` |
| 电流内环 | PI `INNER_LOOP_PI` |
| 电压外环 | PI `OUTER_LOOP_PI` |
| 软启动 | 启用 |
| 双环电压参考 | 12 V → 24 V，每 5 ms 增加 0.24 V |
| PWM 频率 | 20 kHz |
| 控制计算频率 | 约 40 kHz |
| 占空比范围 | 0.1～0.7 |
| Timer1 周期 | 5 ms |
| 上电等待时间 | 约 1.5 s |
| SCI-A | 启用，115200 baud |
| TLV5620 DAC 调试 | 关闭 |

启动后 PWM 首先由单次 Trip 事件保持关闭。状态机经过 `Init -> Wait -> Rise` 后才清除 Trip 并启用输出；在当前双环 PI 模式下，电压参考从 12 V 按每 5 ms 增加 0.24 V，最终到达 24 V。

## 软件架构

当前运行路径如下；旧算法的 `EPWM1Controller` 句柄保留在 `function.c`，不参与此路径：

```text
main.c
  ├─ EPWMApp_Init()
  │    ├─ DSP、PIE 和中断初始化
  │    ├─ 冻结 ePWM 时基
  │    ├─ ePWM1/2 周期、比较值、死区初始化，保持软件 Trip
  │    └─ Inverter_Init()：ePWM3/4、正弦表、死区和 ePWM3 中断初始化
  ├─ EPWMApp_Start()
  │    ├─ 清除 ePWM1/2 软件 Trip
  │    └─ 启动 ePWM 时基和中断
  └─ EPWMApp_BackgroundTask()
       ├─ 更新 ePWM1/2 开环占空比
       └─ Inverter_BackgroundTask()：满足 100 ms 等待后启动逆变输出

ePWM3 零点中断（50 kHz）
  └─ 启动计时 / 运行中查表更新 ePWM3/4 / OST 关断锁定
```

实时性要求较高的 ADC 中断、控制算法和状态机函数通过 `.TI.ramfunc` 段放到 RAM 中运行；Flash 构建时由启动代码完成复制。

## 现有 Boost 功能

### 1. PWM 与同步采样

ePWM1 采用中心对齐 PWM：

- `TBCTR = 0` 时产生 SOCA，触发 ADC SEQ1，处理谷值采样；
- `TBCTR = TBPRD` 时产生 SOCB，触发 ADC SEQ2，处理峰值采样；
- 两次 ADC 中断都会执行采样、控制计算和 PWM 更新，因此快速控制路径的调用频率约为 40 kHz；
- ePWM1A/1B 使用硬件死区模块，当前 `DBRED` 和 `DBFED` 均写入 150 个 TBCLK，约为 1 μs；
- TZ1 配置为单次 Trip 输入，触发后 ePWM1A/1B 均被强制拉低。

### 2. ADC 数据处理

ADC 工作在双序列器、同步采样模式。下表仅记录采样处理函数对结果寄存器的软件解释；实际 ADC 引脚对应关系需结合 `APP/adc.c` 的通道配置和硬件接线核对：

| ADC 结果 | 物理量 | 用途 |
| --- | --- | --- |
| `ADCRESULT0` / `ADCRESULT4` | 电感电流 `IL` | 谷值/峰值电流采样 |
| `ADCRESULT1` / `ADCRESULT5` | 输出电压 `Vout` | 谷值/峰值电压采样 |
| `ADCRESULT2` / `ADCRESULT6` | 输入电压 `Vin` | 谷值/峰值输入电压采样 |
| `ADCRESULT3` / `ADCRESULT7` | 输出电流 `Iout` | 谷值/峰值输出电流采样 |

采样值经过一阶 IIR 滤波和线性标定后转换为物理量。标定关系为：

```text
物理量 = Gain × ADC 输入电压 + Offset
```

四路采样均配置了线性标定参数，具体增益和偏置与传感器及调理电路相关，移植到其他硬件前必须重新校准。当前 `Process_Peak_Samples()` 的 `Iout` 计算使用 `Vout_Gain/Vout_Offset`，与谷值路径使用的 `Iout_Gain/Iout_Offset` 不一致；此项仅记录，留待采样代码修改时核实。

### 3. 控制模式

在 `APP/function.c` 的 `Control_Init()` 中修改 `CtrlMode`、`InnerLoopMode` 和 `OuterLoopMode` 可切换控制策略。

| 控制模式 | 说明 | 软启动目标 |
| --- | --- | --- |
| `CTRL_MODE_OPEN_LOOP` | 不执行反馈控制，直接给定占空比 | `u: 0.1 -> 0.5` |
| `CTRL_MODE_SINGLE_LOOP` | 电流 PI 或 SMC 单环 | `I_Ref: 0.6 A -> 2.0 A` |
| `CTRL_MODE_DUAL_LOOP` | 电压外环生成电流参考，电流内环生成占空比 | `V_Ref: 12 V -> 24 V` |

PI 控制器采用增量式计算并带输出限幅。原工程记录的 Boost 单级验证不代表三级工程验证结果。SMC 已实现电流内环和电压外环，但尚未完成硬件验证；PI/SMC 不作为本次三级开环改造的控制目标。

### 4. 状态机与保护

主状态机由 CPU Timer1 每 5 ms 调用：

```text
Init -> Wait（约 1.5 s）-> Rise（软启动）-> Run
                                          |
                                          v
                                         Err
```

- `Init`：清除软件故障标志；
- `Wait`：等待外部电源和采样信号稳定；
- `Rise`：复位控制器，从安全初值开始使能 PWM 并执行斜坡；
- `Run`：正常运行；
- `Err`：强制关闭 PWM，并保持故障锁定。

工程包含软件 OCP、OVP、UVP 和输出短路检测函数，但当前 Timer1 中的 `SlowP(p)` 被注释，`ShortOff()` 也未被主流程调用，因此这些软件保护目前不会周期执行。现阶段可直接生效的是 ePWM TZ1 硬件关断；在真实功率级上使用前，必须补全并验证软件保护链路。

### 5. 调试接口

- **SCI-A**：GPIO35 为 TX，GPIO36 为 RX，默认 115200 baud。后台任务按 `Vin,Vout,IL,Iout` 顺序输出四列 CSV 数据。
- **TLV5620 DAC**：SPIA 使用 GPIO54（数据）和 GPIO56（时钟），GPIO26 控制 LOAD；当前默认关闭 DAC 调试。
- **MATLAB 上位机**：原模板曾配套 `BoostSerialMonitor.m`，当前工作区中该脚本已删除，当前开环主流程也不发送串口采样数据。
- **LED**：GPIO64～68 和 GPIO10～11 用作板载状态指示；当前 Timer1 中断翻转 LED1，SCI 数据发送完成后翻转 LED6。

SCI 和 DAC 功能分别由 `APP/APP_Libraries/sci.h` 中的 `SCI_COMM_ENABLE`、`APP/APP_Libraries/dac.h` 中的 `DAC_DEBUG_ENABLE` 控制。

## 目录结构

```text
.
├─ main.c                         程序入口
├─ APP/
│  ├─ epwm_app.c                  应用初始化、ePWM1/2 发波启动和占空比更新
│  ├─ inverter.c                  ePWM3/4 逆变初始化、正弦表和开环更新中断
│  ├─ function.c                  控制算法、状态机、采样处理和保护
│  ├─ adc.c / epwm.c              ADC 与 ePWM 配置及中断
│  ├─ timer0.c / timer1.c         CPU 定时器模块
│  ├─ sci.c / dac.c               串口和外部 DAC 调试
│  ├─ mppt.c                      P&O MPPT 算法（尚未接入主流程）
│  ├─ led.c / exit.c              LED 与外部中断模块
│  └─ APP_Libraries/              应用层头文件
├─ DSP2833x_Librsries/            F28335 支持源码、链接文件和 IQmath 库
├─ targetConfigs/                 CCS 目标连接配置
├─ .project / .cproject           CCS 工程配置
└─ Debug/                         CCS 生成的构建产物（Git 已忽略）
```

## 开发环境

- Code Composer Studio 12.8.0
- TI C2000 Compiler 22.6.1.LTS
- 目标器件：TMS320F28335
- 输出格式：COFF，FPU32
- 调试连接：XDS100 USB JTAG（工程配置为 XDS100v1）

建议优先使用上述版本打开工程。其他 CCS 或编译器版本可能可以工作，但尚未验证，不建议仅为编译本项目而主动升级工具链。

## 使用方法

### 1. 准备依赖

安装 CCS 及 C2000 编译器，并准备 TI F2833x device-support 头文件。当前 `.cproject` 中包含本机绝对路径，例如：

```text
D:\AAAstudy\DSPF28335_Program\DSP2833x_Libraries\DSP2833x_common\include
D:\AAAstudy\DSPF28335_Program\DSP2833x_Libraries\DSP2833x_headers\include
```

在其他电脑上使用时，需要在 **Project Properties > Build > C2000 Compiler > Include Options** 中改为本机实际路径。不要直接修改 `Debug/` 下的自动生成 makefile。

### 2. 导入 CCS 工程

1. 打开 CCS。
2. 选择 **File > Import > CCS Projects**。
3. 选择本仓库根目录。
4. 导入工程 `dah_openloop_version2`（以当前 `.project` 的名称为准）。
5. 检查目标器件为 TMS320F28335，编译器为 TI C2000 22.6.1.LTS。

### 3. 检查链接配置

当前工程元数据声明的链接文件是 `28335_RAM_lnk.cmd`，但仓库中没有该文件；已有 Debug 构建记录实际使用的是：

```text
DSP2833x_Librsries/F28335.cmd
DSP2833x_Librsries/DSP2833x_Headers_nonBIOS.cmd
```

当前应用由 `APP/APP_Libraries/epwm_app.h` 中的 `EPWM_APP_FLASH_ENABLE` 控制 Flash 初始化，默认值为 `1`。程序复制 `.TI.ramfunc` 并调用 `InitFlash()`。若链接时报找不到 `28335_RAM_lnk.cmd`，应先在 CCS 中确认部署方案：

- 使用当前 Flash 方案：将链接命令文件设置为仓库内的 `DSP2833x_Librsries/F28335.cmd`，并保留 `DSP2833x_Headers_nonBIOS.cmd`；
- 改为 RAM 调试：需要补充匹配的 RAM 链接文件，并将应用的 `EPWM_APP_FLASH_ENABLE` 设为 `0`。

不要混用 Flash 启动代码和 RAM 链接布局。

### 4. 编译

推荐在 CCS 中选择 **Project > Build Project**。也可在已配置好 CCS 编译环境的命令行中执行：

```powershell
gmake -C Debug all
```

CCS 重新生成构建文件后，输出名应随 `${ProjName}` 为 `Debug/dah_openloop_version2.out`；已有 `Debug/` 产物可能仍使用旧名 `dah_boost_template`，不能据此判断当前源码已构建。由于 makefile 包含本机路径，工程迁移或更名后应先在 CCS 中重新生成构建文件。

### 5. 下载与调试

1. 连接 XDS100 和目标板，确认 `targetConfigs/TMS320F28335.ccxml` 与实际仿真器一致。
2. 断开或禁止功率级，先下载 `.out` 文件并运行。
3. 检查 ePWM1A/1B 的频率、极性、死区和 Trip-Zone 关断状态。
4. 给 ADC 输入安全的已知信号，核对原始码值、标定结果和串口数据。
5. 当前开环入口在初始化后直接启动 ePWM1/2，不包含旧状态机的等待或软启动，波形检查期间应由外部条件保持功率级禁用。
6. 核对两路频率、死区、调参及 Trip 关断。完整三级代码完成后，按上述实施顺序逐级验证。

## 调参入口

常用配置集中在 `APP/function.c`：

- `Control_Init()`：控制模式、软启动开关、ADC 标定系数和占空比限幅；
- `PI_Init()`：电压环和电流环 PI 参数；
- `SMC_Init()`：内外环 SMC 参数、外环分频系数和输出电容；
- `RISE_*` 宏：软启动初值、目标值和步长；
- `PWM_Values_Init()`：CPU 频率、PWM 频率和死区时间。

修改控制参数后应重新编译，并从禁用 PWM、低压限流的条件重新验证。不要直接照搬当前 PI/SMC 参数到不同的电感、电容、采样电路或功率等级。

## 已知限制

- 各级开环发波已接入；母线就绪判断、分级联锁和完整三级故障关断尚未实现。
- 现有 `PWM_Enable()` / `PWM_Disable()` 仅作用于 ePWM1，不能视为整机使能/关断接口。
- ADC 结果与实际引脚映射待核对，峰值路径的 `Iout` 标定与谷值路径不一致。
- SMC 控制尚未经过硬件验证，当前参数不能直接用于功率实验。
- 软件 OCP/OVP/UVP 调度当前未启用，不能替代硬件保护。
- MPPT、Timer0 和外部按键中断模块已提供，但没有接入当前主程序。
- ADC 标定系数、PI/SMC 参数、死区和保护阈值均与具体硬件相关，使用前必须重新确认。
- 工程包含机器相关的 CCS 绝对路径和不一致的链接配置，首次在新环境构建时需要修正。

## 免责声明

本项目主要用于学习、控制算法开发和实验验证，不构成可直接量产的电源固件。使用者应自行完成硬件互锁、故障保护、参数校准、绝缘与电气安全评估，并承担因使用本项目造成的风险。
