# 通用固件（四合一）

把原来四份固件（开关量 / 模拟量 / 数码量 / 跳泉）合成了一个工程，**只烧一个 bin**，
设备跑哪一种由 Flash 配置里的 `shebeileixing`（`device_cfg_t` 第 40 字节）决定。

工程目录：`E:\音乐喷泉文件夹\ARTNET512\数码量控制板\通用固件`

---

## 1. 类型与行为

| 值 | 类型 | 行为 | 主循环节拍 |
|----|------|------|-----------|
| 1 | 开关量 | 16 路 GPIO 输出，DMX 通道 >127 输出高（`kaiguanliang.c`） | 30ms |
| 2 | 模拟量 | 16 路 PWM，DMX 通道值直接当占空比（`moniliang.c`） | 30ms |
| 3 | 数码量 | 8 路步进，7 项参数 + 归零 + 角度（`shumaliang.c`） | 30ms + 5ms 速度规划 |
| 4 | 跳泉 | 8 路步进，只要 N 脉冲数 / V 速度（`tiaoquan.c`） | 10ms + 5ms 速度规划 |
| 0 | 未定义 | 只跑网络，不驱动任何输出（出厂默认是 3 数码量） | — |

公共部分四种类型完全一样：`ARTNET_Init()` 读配置、`DMX_Init()`、`LED_init()`、
`UDP_Debug_Init()`（端口 8080），配置报文仍是 153 字节 `device_cfg_t`，线序不变。

**主循环结构**（app_mode.c）：类型只在 `App_Run()` 里判断**一次**，然后直接进各自独立的
`while(1)`（`App_RunSwitch` / `App_RunAnalog` / `App_RunDigital` / `App_RunJump` /
`App_RunNetworkOnly`）。死循环内部只做「喂狗 + `ARTNET_LOOP()` + 到点跑本类型的那一个函数」，
没有任何 `switch(type)` 或多余的空转判断。每拍执行的东西：

| 死循环 | 每拍 | 5ms | 10ms | 30ms |
|--------|------|-----|------|------|
| `App_RunSwitch` | 喂狗、网络 | — | — | `KaiGuanLoop()`（不点 LED：PA1/PA2 是第 2、3 路输出） |
| `App_RunAnalog` | 喂狗、网络 | — | `LED_loop()` | `MoNiLoop()` |
| `App_RunDigital` | 喂狗、网络 | `Stepper_Plan_Update` ×8 | `LED_loop()` | `ShuMaLoop()` |
| `App_RunJump` | 喂狗、网络 | `Stepper_Plan_Update` ×8 | `TqLoop()` + `LED_loop()` | — |
| `App_RunNetworkOnly` | 喂狗、网络 | — | `LED_loop()` | — |

速度规划的 `dt` 用真实经过时间（`LocalTime` 差值）算，并且是按 span 累加推进，长期不会漂。

**四种类型的引脚 / 定时器互相冲突，所以启动时只初始化一套模块**，
改类型必须重启（`NVIC_SystemReset()`），不能运行时热切。

## 2. 怎么改类型（现场操作）

1. **上位机**（推荐）：设备列表双击进对应界面 → 右上「获取配置」读一次 →
   「网络与设备信息」里的 **设备类型（改完自动重启）** 下拉选目标类型 →
   「写入并保存」。固件校验通过后回 `DEV_ST_NEED_REBOOT`，上位机会自动发 `b` 重启，
   3 秒后按新类型工作，设备列表的类型徽标也会跟着变。
2. **UDP 命令**：`'T' <1..4>` 只改类型（先留住现有参数块 → 写 Flash → 回 `'K' 1` → 自动重启）。
3. **恢复出厂**：回默认 IP + 默认参数 + 类型回 3（数码量）。

> 注意：参数块是四种类型共用的 112 字节。类型互切时**不会**重置参数，
> 比如从数码量切到跳泉，第 1 列（原细分 6400）会被当成 N 脉冲数。
> 切完类型请进对应界面把参数重设一遍再写入。

## 3. 新增 / 改动的文件

| 文件 | 说明 |
|------|------|
| `User/app_mode.c` / `.h` | **新增**，类型分发层：按类型只初始化一套模块（`App_Init()`），再进各自独立的 `while(1)`（`App_Run()`），参数块读写按类型分派 |
| `User/tiaoquan.c` / `.h` | **新增**，从跳泉工程搬过来的简化版，对外符号全部改成 `Tq*`（`TqInit/TqLoop/TqJump/...`），避免和数码量 `ShuMa_*` 重名 |
| `User/main.c` | **重写**，只留公共骨架：时钟/串口 → `ARTNET_Init()` → `DMX_Init()` → `LED_init()` → `UDP_Debug_Init()` → `App_Init()` → `App_Run()` |
| `User/udp_debug.c` | **改**，`'s'/'g'/'m'/'z'/'p'/'w'/'i'/'P'` 按类型分派；新增 `'T'` 命令；`DevCfg_CheckParams` 按类型校验 |
| 其余 `User/*.c`、`Core`、`Peripheral`、`NetLib`、`Startup`、`Ld` | 原样复制自 `单芯片数码量` 工程（它本来就含全部模块源码） |
| `ART_NET.c` | 未改，`Default_cfg[40] = SHEBEI_TYPE_DIGITAL`（出厂默认数码量） |

工程名、`.project` / `.cproject` / `.wvproj` / `.launch` 里的名称已改成「通用固件」。
`.cproject` 的 sourcePath 是工程根，新增的 `.c` 会被自动编译，不需要手加文件。

## 4. 报文按类型怎么解释（线序不变）

**单路状态 28 字节**（`'S'` 包，8 路）：

| 偏移 | 字段 | 数码量 | 跳泉 | 开关量/模拟量 |
|------|------|--------|------|---------------|
| 0 | pos | 当前步数 | 累计脉冲 | 0 |
| 4 | target | 目标步数 | 目标脉冲 | 0 |
| 8 | speed | 当前速度 | 当前速度 | 0 |
| 12 | zero_ok | 归零完成 | **零位针电平** | 0 |
| 13 | is_running | 运行中 | 正在跳 | 0 |
| 14 | mode | 运动模式 | **DMX 方向 1=顺 2=逆** | 0 |
| 16 | max_pos | 细分(步/圈) | **该路 N 脉冲数** | 0 |

**单路参数 28 字节**（`'G'` 包 / `'w'` 命令）：

| 偏移 | 字段 | 数码量 | 跳泉 |
|------|------|--------|------|
| 0 | xifen | 细分 | **N 脉冲数** |
| 4 | max_speed | 最大速度 | **V 速度** |
| 8..27 | accel / zero_speed / zero_offset / pre_zero_offset / auto_zero | 有效 | 填 0 |

## 5. 验证记录（重要）

- 编译：RISC-V GCC12 `-Os`，`User/` + `Core/` + `Peripheral/src/` + `NetLib/eth_driver_10M.c`
  + `Startup/` + `Debug/debug.c` 共 43 个目标 **0 error**；`-Wall` 只剩 `ART_NET.c:312`
  `==` 与 `|` 混用的括号建议（按优先级实际等价于「三种模式任一」，逻辑本身没错）。
- 链接：`Ld/Link.ld` + `libwchnet.a`，**text 65,556 B / data 676 B / bss 50,596 B**
  （FLASH 约 33.4%，RAM 约 50 KB / 128 KB）。
- **四种类型的实际动作仍未上板验证**。第一次上板建议先试开关量 / 模拟量（不会乱动机械）。

## 6. 「改完类型 / 写完配置，设备从网络里消失」的四处硬隐患（已修）

这四处的共同点是：出问题时设备不报错，而是**静默失联**，现场看不到任何原因。

| # | 位置 | 原来的问题 | 现在的行为 |
|---|------|-----------|-----------|
| 1 | `ARTNET_Init`（ART_NET.c） | 配置页 `cfg_flag` 校验不过时，写完默认值**立刻 `NVIC_SystemReset()`**。一旦这页擦写失败就是**无限重启**，设备永远上不了线，串口只会反复刷 `Writing default config...` | 写完先 `CFG_READ` 回读；确认成功才复位做干净启动；确认失败就**带默认配置继续跑**（网络一定在线，IP 是默认 192.168.1.10），并打印 `Config page NOT writable, running with default config in RAM` |
| 2 | `ARTNET_SaveConfigEx`（ART_NET.c） | 写完**没有回读验证**，写坏了照样当成功并接着重启 → "改完类型设备就没了" | 写完立刻回读比对配置页（91/92 校验码 + 前 41 字节）和参数块；不一致打印 `Flash verify FAILED` |
| 3 | `DevCfg_Apply` / `'T'`（udp_debug.c） | 落盘失败也回 `1 = 需要重启`，上位机照着去重启，设备带着没存进去的类型重启 → 掉线 | 落盘后回读校验：配置页 / 类型字节没写进去就回 **`4 = DEV_ST_FLASH_ERR`**，**不重启**、设备继续在线，上位机提示「设备保存失败」 |
| 4 | `KaiGuanInit` / `MoNiInit`（kaiguanliang.c / moniliang.c） | `DMX_A = dmx_start_addr[0]+[1]*256-1` **没有钳位**：起始地址为 0 时得 `0xFFFF`，`dmx_data[65535]` 读到数组外 130 KB，可能直接 HardFault 把整机冻住（数码量 / 跳泉有自己的钳位，只有 1 / 2 类没有） | 统一走 `App_UpdateDmxBase()` 钳位（起始地址 1~512 → 下标 0~511），并在 `KaiGuanLoop` / `MoNiLoop` 开头加 `DMX_A + 15 <= 511` 的窗口保护 |

## 6.1 本次现场 HardFault 的根因（2026-11-07，已修）

串口实测：`App: device type = 1` → `Network link up` → 约 3 秒后 `HardFault_Handler`，
`mepc 00000636 / mcause 00000006 / mtval 20002cb1`。

- `mcause = 6` 是 **store/AMO address misaligned（写地址未对齐）**，不是野指针；
- `mtval = 0x20002cb1` 是**奇数地址**，落在 `.bss`；
- `0x20002cb1 - 41 = 0x20002c88`，正是 `s_dev_cfg` 的起始地址，偏移 41 就是
  `device_cfg_t` 里 `motor_param_cfg_t param` 的位置（`device_cfg_t` 是
  `__attribute__((packed))`，这个成员必然落在奇数偏移）；
- 开关量 / 模拟量的 `App_FillParamBlock()` 当时直接 `ARTNET_ReadParam(&p->param, 112)`，
  而 `CFG_READ()` 内部是 `*(u32*)Buffer = *(u32*)addr` —— **把 4 字节字写到奇数地址**，
  RISC-V 立刻抛异常 → 进 HardFault 死循环 → 设备彻底不回包（表现为"未连接 / 未收到回包"）。
- 数码量 / 跳泉走的是逐字段写（packed 类型，GCC 会拆成字节写），所以只有 1 / 2 类会崩。
  这就是"改成开关量就重启跑飞"的真实原因，和 Flash 地址、和引脚都没有关系。

修复（四层，全部已落到代码里）：

1. `CFG_READ` / `CFG_WRITE` 改成**逐字节**读写（Flash 侧按字、目标侧按字节），
   从根上消除"拿 `u8*` 当 `u32*` 用"造成的非对齐访问；
2. `App_FillParamBlock`（1 / 2 类）先读进对齐局部变量再 `*p = t`，
   不再把可能的奇数指针交给底层字访问；
3. `DevCfg_Fill` / `DevCfg_Apply` / `DevCfg_CheckParams` 全部改用对齐的
   `motor_param_cfg_t` 临时变量；
4. 本轮新增的回读校验缓冲加 `__attribute__((aligned(4)))`。

**实机复验点**：改开关量（或模拟量）后点「获取配置」，应能正常回包、不再 HardFault；
再按一次启动看是否稳定。

## 7. 现场把设备改成某类型后失联，怎么恢复

1. **先别急着重烧**：上位机点「广播找设备」。如果只是配置页没读出来，设备会带着出厂默认配置
   在线，IP 是 **192.168.1.10**，广播能直接找回来，类型也在。
   本版上位机在「写入类型 / 点重启」之后会**自动再广播一次**，不用手动点。
2. `ping 192.168.1.10` 和原 IP；看网口灯（PB12 链路、PB13 数据）。灯不亮＝链路层就没了，查线 / PHY。
3. 有串口（115200）就看开机前几行，能直接分开三种情况：
   - `App: device type = 1` 并且有 MAC 打印 → 固件正常跑在开关量类型，问题在上位机侧或 IP；
   - `Writing default config...` 反复出现 → 第 6 节第 1 条那个重启循环（本版已改成不死循环）；
   - 一行都不打印 → 卡在 Flash 初始化之前（时钟 / 启动文件 / 供电）。
4. 都不行就用 MounRiver 重刷一份已知好的固件恢复现场，再把串口打印发过来定位。
