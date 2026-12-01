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
ePWM1/2 直接启动；逆变器由 ePWM3 中断更新，默认等待 100 ms 后启动 SPWM。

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
