# 通用固件 · DMX512 四合一控制板

[![平台](https://img.shields.io/badge/MCU-CH32V30x-blue)](https://www.wch.cn)
[![工具链](https://img.shields.io/badge/Toolchain-MounRiver%20%2F%20RISC--V%20GCC12-green)]()
[![协议](https://img.shields.io/badge/Protocol-Art--Net%20%2B%20UDP-orange)]()

> **一份 bin 烧四块板**：开关量 / 模拟量 / 数码量 / 跳泉
> 单芯片 CH32V30x（RISC-V，WCH）· Art-Net 灯光控制 + UDP 调试 + 步进/PWM/GPIO 多模式输出

把原来四份独立固件合并成**同一个工程、同一个 bin**。设备上电后跑哪种模式，由 Flash 配置页里的 `shebeileixing`（设备类型字节）决定，现场可用上位机或一条 UDP 命令切换，无需重新烧录。

---

## 目录

- [1. 四种工作模式](#1-四种工作模式)
- [2. 硬件资源与引脚映射](#2-硬件资源与引脚映射)
- [3. 系统架构与启动流程](#3-系统架构与启动流程)
- [4. 目录结构](#4-目录结构)
- [5. 编译与烧录](#5-编译与烧录)
- [6. 网络与协议](#6-网络与协议)
- [7. 配置存储与 Flash 布局](#7-配置存储与-flash-布局)
- [8. 现场操作：改类型 / 改参数 / 恢复出厂](#8-现场操作改类型--改参数--恢复出厂)
- [9. 稳健性设计与已修复缺陷](#9-稳健性设计与已修复缺陷)
- [10. 失联排查与恢复](#10-失联排查与恢复)
- [11. 验证状态与注意事项](#11-验证状态与注意事项)

---

## 1. 四种工作模式

| 类型值 | 模式 | 输出 | 通道数 | 主循环节拍 |
|:--:|---|---|:--:|---|
| 1 | **开关量** | GPIO 电平输出，DMX 通道 > 127 输出高 | 16 | 30 ms |
| 2 | **模拟量** | PWM，DMX 通道值直接当占空比（8 bit / 255 级） | 16 | 30 ms |
| 3 | **数码量**（出厂默认） | 步进电机，7 项参数 + 归零 + 角度定位 | 8 | 30 ms + 5 ms 速度规划 |
| 4 | **跳泉** | 步进电机，仅 N 脉冲数 / V 速度，DMX 直接触发跳变 | 8 | 10 ms + 5 ms 速度规划 |
| 0 | **未定义** | 只跑网络，不驱动任何输出 | — | — |

**核心设计**：类型只在 `App_Run()` 里判断**一次**，随后进入各自独立的 `while(1)` 死循环（`App_RunSwitch / App_RunAnalog / App_RunDigital / App_RunJump / App_RunNetworkOnly`）。死循环内部只做「喂狗 + 网络 + 到点跑本类型那一个函数」，没有 `switch(type)` 空转。

各模式每拍执行内容：

| 死循环 | 每拍 | 5 ms | 10 ms | 30 ms |
|---|---|---|---|---|
| `App_RunSwitch` | 喂狗、网络 | — | — | `KaiGuanLoop()`（不点 LED，PA1/PA2 是输出） |
| `App_RunAnalog` | 喂狗、网络 | — | `LED_loop()` | `MoNiLoop()` |
| `App_RunDigital` | 喂狗、网络 | `Stepper_Plan_Update`×8 | `LED_loop()` | `ShuMaLoop()` |
| `App_RunJump` | 喂狗、网络 | `Stepper_Plan_Update`×8 | `TqLoop()`+`LED_loop()` | — |
| `App_RunNetworkOnly` | 喂狗、网络 | — | `LED_loop()` | — |

> 速度规划的 `dt` 用真实经过时间（`LocalTime` 差值）按 span 累加推进，长期不漂移。
> 四种模式的引脚/定时器**互相冲突**，启动时只初始化一套，改类型**必须重启**，不能运行时热切。

---

## 2. 硬件资源与引脚映射

### 2.1 开关量（16 路 GPIO 输出）

| 端口 | 引脚 |
|---|---|
| GPIOA | PA0 PA1 PA2 PA3 PA6 PA7 |
| GPIOB | PB0 PB1 |
| GPIOE | PE9 PE11 PE13 PE14 |
| GPIOD | PD12 PD13 PD14 PD15 |

### 2.2 模拟量（16 路 PWM）

- 基于 **TIM2**（CH1–CH4 → PA0/PA1/PA2/PA3）等多路 PWM 通道；
- 自动重装 `ARR = 255-1`（8 bit 占空比），预分频 `PSC = 144-1`，PWM1 模式、高电平有效。

### 2.3 数码量 / 跳泉（8 路步进，PUL+DIR）

步进脉冲由 **TIM2 中断**驱动，基准 `TICK_FREQ = 50 kHz`。每路一个 PUL（脉冲）+ 一个 DIR（方向）：

| 路号 | PUL | DIR |
|:--:|---|---|
| 0 | PA8 | PB0 |
| 1 | PA0 | PB1 |
| 2 | PA6 | PB2 |
| 3 | PB6 | PB3 |
| 4 | PA1 | PB4 |
| 5 | PD12 | PB5 |
| 6 | PD13 | PB8 |
| 7 | PB7 | PB9 |

**零位传感器输入**（数码量回零用）：PE15 / PE14 / PE13 / PE12 / PE11 / PE10 / PE9 / PE8（对应路 0–7）。

### 2.4 公共外设

| 功能 | 资源 |
|---|---|
| DMX512 接收 | **UART4**（全重映射），Break/LBD 中断检测帧头 |
| 运行/报警灯 | LED1 = **PE2**，LED2 = **PE3** |
| 以太网 | WCH 内置 MAC + PHY（`NetLib/eth_driver_*.c`，支持 10M/MII/RMII/RGMII） |
| 看门狗 | **IWDG**，LSI≈40 kHz，64 分频 = 625 Hz，重装 625 → 约 **1 s** 超时 |
| 调试串口 | USART printf，**115200** |

---

## 3. 系统架构与启动流程

![系统架构](./docs/architecture.svg)

```
上电
 └─ NVIC_PriorityGroupConfig / SystemCoreClockUpdate
 └─ IWDG_Init_1s()            尽早开狗（约 1s 超时）
 └─ Delay_Init / USART_Printf_Init(115200)
 └─ ARTNET_Init()             读 Flash 配置页 + 参数块，起网络（Art-Net + UDP）
 └─ DMX_Init()                UART4 DMX 接收
 └─ LED_init()                运行/报警灯
 └─ UDP_Debug_Init()          UDP 8080 调试命令口
 └─ App_Init()                ★ 按设备类型只初始化一套模块（引脚/定时器互斥）
 └─ App_Run()                 ★ 类型判断一次 → 进各自 while(1)，永不返回
```

主循环里 `main.c` 只保留公共骨架，所有类型相关的初始化与循环都下沉到 `app_mode.c`。

---

## 4. 目录结构

```
├── User/               应用层
│   ├── main.c            公共骨架（时钟/看门狗/串口 → 各模块 Init → App_Run）
│   ├── app_mode.c/.h     类型分发层：只初始化一套模块，进对应死循环，参数块按类型分派
│   ├── ART_NET.c/.h      Art-Net 协议、153B 配置页、Flash 读写与回读校验
│   ├── DMX512.c/.h       UART4 DMX512 接收
│   ├── udp_debug.c/.h    UDP 8080 二进制命令（状态/参数/配置/改类型/重启/出厂）
│   ├── kaiguanliang.c    开关量（16 路 GPIO）
│   ├── moniliang.c       模拟量（16 路 PWM）
│   ├── shumaliang.c      数码量（8 路步进 + 7 参数 + 归零）
│   ├── tiaoquan.c        跳泉（8 路步进 + N/V，符号统一 Tq* 前缀）
│   ├── stepper.c/.h      步进底层（TIM2 50kHz 脉冲/方向/加减速规划）
│   ├── LED.c/.h          运行/报警灯
│   ├── net_config.h      WCH 以太网协议栈配置
│   └── ch32v30x_conf.h / system_ch32v30x.c / ch32v30x_it.c
├── Core/               RISC-V 内核 core_riscv
├── Peripheral/         CH32V30x 标准外设库
├── NetLib/             WCH 以太网协议栈（libwchnet.a）+ PHY 驱动
├── Startup/            启动汇编（startup_ch32v30x_D8.S）
├── Ld/Link.ld          链接脚本
└── Debug/              串口 printf 调试
```

---

## 5. 编译与烧录

- **IDE**：MounRiver Studio（Eclipse 系），工程名「通用固件」（`.project/.cproject/.wvproj/.launch` 已改名）
- **工具链**：RISC-V GCC12，优化等级 `-Os`
- **链接**：`Ld/Link.ld` + `NetLib/libwchnet.a`
- **增量编译**：`.cproject` 的 sourcePath 指向工程根，`User/` 下新增 `.c` 会被自动编译，无需手动加文件
- **当前体积**：text **65,556 B** / data **676 B** / bss **50,596 B**（FLASH ≈ 33%，RAM ≈ 50 KB / 128 KB）
- **编译结果**：43 个目标文件 **0 error**；`-Wall` 仅剩 `ART_NET.c:312` 一处 `==` 与 `|` 混用的括号建议（按优先级实际等价于「三种模式任一」，逻辑无误）

烧录：MounRiver 直接下载，或用根目录已编译好的 `通用固件.hex`。

---

## 6. 网络与协议

### 6.1 端口占用

| 端口 | 协议 | 用途 |
|---|---|---|
| UDP **6454** | Art-Net | 标准灯光数据（OpPoll / OpDmx 0x5000） |
| UDP **50000** | 自定义配置 | `xinqi_config` 报文，搜索/读取/设置/复位设备 |
| UDP **8080** | 调试命令 | 二进制命令（状态/参数/配置/改类型/重启/出厂） |
| TCP **80** | Web Server | 内置网页（`WCHNET_NUM_TCP_LISTEN = 1`） |

默认本机 IP **192.168.1.10**（出厂），目标 IP、网关、子网掩码均在配置页可改。

### 6.2 UDP 8080 调试命令

| 命令 | 含义 |
|---|---|
| `'s'` | 读实时状态 → `'S' + 8×28B` |
| `'g'` | 读 8 路参数 → `'G' + 8×28B` |
| `'m' <id> <val>` | 控制：数码量=运动模式 / 跳泉=方向（0 停 1 顺 2 逆） |
| `'z' <id>` | 数码量=回零 / 跳泉=停止，`id=255` 全部 |
| `'d' <ch_hi> <ch_lo> <val>` | 写 DMX 通道（四类型通用） |
| `'p' <id> <idx> <val_i32>` | 写单参数（数码量 7 项 / 跳泉 idx0=N idx1=V） |
| `'w' <id> + 28B` | 写整路参数（数码量 7 项 / 跳泉只用 N、V 两列） |
| `'i' <id>` | 重新载入该路参数（`id=255` 全部） |
| `'P'` | 参数延迟落盘 |
| `'c'` | 读设备配置 → `'C' + device_cfg_t(153)` |
| `'C' + device_cfg_t(153)` | 写设备配置 → `'K' + status` |
| `'T' <type 1..4>` | 只改设备类型，自动保存并重启 → `'K' + DEV_ST_NEED_REBOOT` |
| `'R'` | 恢复出厂 → `'K' + status` |
| `'b'` | 重启 → `'K' + status` |

**写配置应答 `'K'` 的 status 值**：

| 值 | 宏 | 含义 |
|:--:|---|---|
| 0 | `DEV_ST_OK` | 已保存，立即生效 |
| 1 | `DEV_ST_NEED_REBOOT` | 已保存，IP/模式/类型变了，需重启生效 |
| 2 | `DEV_ST_BAD_IP` | IP/掩码非法 |
| 3 | `DEV_ST_BAD_RANGE` | 数值越界 |
| 4 | `DEV_ST_FLASH_ERR` | Flash 写失败（校验/细分值等），**不重启**，设备保持在线 |

### 6.3 单路状态 28 字节（`'S'` 包，线序四类型一致）

| 偏移 | 字段 | 数码量 | 跳泉 | 开关量/模拟量 |
|--:|---|---|---|---|
| 0 | pos | 当前步数 | 累计脉冲 | 0 |
| 4 | target | 目标步数 | 目标脉冲 | 0 |
| 8 | speed | 当前速度 Hz | 当前速度 | 0 |
| 12 | zero_ok | 归零完成(1=OK) | **零位针电平** | 0 |
| 13 | is_running | 运行中 | 正在跳 | 0 |
| 14 | mode | 运动模式(0/1/2) | **DMX 方向 1 顺 2 逆** | 0 |
| 16 | max_pos | 细分(步/圈) | **该路 N 脉冲数** | 0 |

### 6.4 单路参数 28 字节（`'G'` 包 / `'w'` 命令）

| 偏移 | 字段 | 数码量 | 跳泉 |
|--:|---|---|---|
| 0 | xifen | 细分(步/圈) | **N 脉冲数** |
| 4 | max_speed | 最大速度 Hz | **V 速度** |
| 8 | accel | 加速度 Hz/s | 0 |
| 12 | zero_speed | 归零速度 Hz | 0 |
| 16 | zero_offset | 零点偏移(步，有符号) | 0 |
| 20 | pre_zero_offset | 归零前偏移(步) | 0 |
| 24 | auto_zero | 上电自动归零 1/0 | 0 |

---

## 7. 配置存储与 Flash 布局

![Flash 配置存储布局](./docs/flash-layout.svg)

配置分两部分，都固化在 **同一 Flash 页**（起始 `0x08077F00`，页 256 字节）：

### 7.1 配置页 `peizhi_cfg_t`（93 字节）

| 偏移 | 字节 | 字段 | 说明 |
|--:|--:|---|---|
| 0 | 21 | shebei_name | 设备名称（补 0） |
| 21 | 4 | src_ip | 本机 IP |
| 25 | 4 | mask | 子网掩码 |
| 29 | 4 | gateway | 网关 |
| 33 | 4 | dest_ip | Art-Net/DMX 目标 IP |
| 37 | 2 | dmx_start_addr | 起始 DMX 地址（低字节在前） |
| 39 | 1 | gongzuo_moshi | 工作模式（DMX 输入/网络输入/…） |
| **40** | 1 | **shebeileixing** | **设备类型（本固件核心）** |
| 41 | 50 | peizhixinxi | 前 41 字节是 `shumaliang_cfg_t`（零点/细分/减速比/零点位置） |
| 91 | 2 | cfg_flag | 校验码 `{0x11, 0x22}` |

### 7.2 运动参数块 `motor_param_cfg_t`（112 字节，页内偏移 96）

`magic(0x5354524D)` + 8 路 × {xifen / max_speed / accel / zero_speed / zero_offset / pre_zero_offset / auto_zero} + XOR 校验。

### 7.3 面向 8080 的整机配置 `device_cfg_t`（153 字节）

把「网络信息 + 设备类型 + 112 字节参数块」打包成一条报文读写：

```
[0..40]  网络与设备信息（同配置页前 41 字节）
[41..152] motor_param_cfg_t param（112 字节）
= 153 字节
```

> ⚠️ **参数块四类型共用 112 字节，互切类型不会重置参数**。
> 例如从数码量切到跳泉，第 1 列（原细分 6400）会被当成 N 脉冲数。
> **切完类型请进对应界面把参数重设一遍再写入。**

---

## 8. 现场操作：改类型 / 改参数 / 恢复出厂

1. **上位机（推荐）**：设备列表双击进对应界面 → 右上「获取配置」读一次 → 「网络与设备信息」里改 **设备类型（改完自动重启）** → 「写入并保存」。固件校验通过后回 `DEV_ST_NEED_REBOOT`，上位机自动发 `'b'` 重启，3 秒后按新类型工作，设备列表类型徽标同步更新。
2. **UDP 命令**：`'T' <1..4>` 只改类型（先留住现有参数块 → 写 Flash → 回 `'K' 1` → 自动重启）。
3. **恢复出厂**：`'R'`，回默认 IP + 默认参数 + 类型回 3（数码量）。

---

## 9. 稳健性设计与已修复缺陷

本版重点修掉了几处「改完类型/写完配置，设备就从网络里消失」的硬隐患——共同点是**出问题时设备不报错，而是静默失联**：

| # | 位置 | 原问题 | 现行为 |
|:--:|---|---|---|
| 1 | `ARTNET_Init` | 配置页校验不过时写完默认值**立刻复位**，一旦该页擦写失败就**无限重启** | 写完先回读，确认成功才复位做干净启动；失败则**带默认配置继续跑**（IP 192.168.1.10 保持在线） |
| 2 | `ARTNET_SaveConfigEx` | 写完**无回读验证**，写坏照样当成功并重启 → 掉线 | 写完立刻回读比对配置页（校验码 + 前 41 字节）和参数块，不一致打印 `Flash verify FAILED` |
| 3 | `DevCfg_Apply` / `'T'` | 落盘失败也回「需要重启」，设备带没存进去的类型重启 → 掉线 | 落盘后回读校验，没写进去回 **`4 = DEV_ST_FLASH_ERR`**，**不重启**、设备继续在线 |
| 4 | `KaiGuanInit` / `MoNiInit` | `DMX_A` 起始地址**无钳位**，起始地址 0 算出 `0xFFFF`，越界读数组外 130 KB → HardFault 冻死 | 统一走 `App_UpdateDmxBase()` 钳位（1~512 → 下标 0~511），并加 `DMX_A+15<=511` 窗口保护 |

### 9.1 RISC-V 非对齐访问 HardFault（2026-11-07 根因，已修）

串口实测：`App: device type = 1` → `Network link up` → 约 3 秒后 HardFault，`mepc 00000636 / mcause 00000006 / mtval 20002cb1`。

- `mcause = 6` = **store/AMO 地址未对齐**（写地址非 4 字节对齐），不是野指针；
- `mtval = 0x20002cb1` 是奇数地址，落在 `.bss` 里 `s_dev_cfg` 的参数块成员处；
- 根因：`device_cfg_t` 是 `__attribute__((packed))`，参数块成员必然落在**奇数偏移**，而 `CFG_READ()` 内部用 `*(u32*)Buffer` 字写 → RISC-V 立即抛异常 → HardFault 死循环 → 设备彻底不回包；
- 数码量/跳泉走逐字段写（packed 类型 GCC 会拆字节写），所以**只有开关量/模拟量会崩**。

**修复（四层，均已落到代码）**：
1. `CFG_READ/CFG_WRITE` 改**逐字节**读写，从根上消除「拿 `u8*` 当 `u32*` 用」的非对齐访问；
2. `App_FillParamBlock`（1/2 类）先读进对齐局部变量再赋值，不再把奇数指针交给底层字访问；
3. `DevCfg_Fill / DevCfg_Apply / DevCfg_CheckParams` 全部改用对齐的 `motor_param_cfg_t` 临时变量；
4. 回读校验缓冲加 `__attribute__((aligned(4)))`。

### 9.2 看门狗修复

原代码只调 `IWDG_ReloadCounter()` 却从未 `IWDG_Enable()`，看门狗实际是关闭的——HardFault/死循环都不会自恢复。本版 `IWDG_Init_1s()` 在 `main()` 最早期就 `IWDG_Enable()`，约 1 s 超时。

---

## 10. 失联排查与恢复

现场把设备改成某类型后失联，按此顺序排查（**先别急着重烧**）：

1. **上位机点「广播找设备」**：如果只是配置页没读出来，设备会带着出厂默认配置在线，IP **192.168.1.10**，广播能直接找回来，类型也在。本版上位机在「写入类型/点重启」后会**自动再广播一次**。
2. **ping**：`ping 192.168.1.10` 和原 IP；看网口灯（PB12 链路、PB13 数据）。灯不亮 = 链路层没了，查线/PHY。
3. **串口 115200 看开机前几行**，可直接区分三种情况：
   - `App: device type = N` 且有 MAC 打印 → 固件正常跑在该类型，问题在上位机侧或 IP；
   - 反复 `Writing default config...` → 第 9 节第 1 条那个重启循环（本版已改成不死循环）；
   - 一行都不打印 → 卡在 Flash 初始化之前（时钟/启动文件/供电）。
4. 都不行就用 MounRiver 重刷一份已知好的固件恢复现场，再把串口打印发回来定位。

---

## 11. 验证状态与注意事项

- ✅ 编译：RISC-V GCC12 `-Os`，43 个目标 **0 error**，链接通过，体积见第 5 节。
- ✅ 四处「静默失联」隐患 + 非对齐 HardFault + 看门狗未使能，均已在代码层修复。
- ⚠️ **四种模式的实际动作尚未全部上板验证**。首次上板建议先试**开关量/模拟量**（不会乱动机械），再测数码量/跳泉的电机动作。
- ⚠️ 切类型后务必重设该模式下的参数（参数块四类型共用，不自动重置）。
- ⚠️ `ART_NET.c` 部分历史注释为 GBK 编码，跨平台查看时若乱码请以 GBK/GB2312 打开，不影响编译。

---

> 更详细的设计演进、逐条验证记录见 [`README-通用固件.md`](./README-通用固件.md)。
