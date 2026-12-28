# HeavyRobotSlaveBoard · RM 2027 重装机器人从板固件

基于 **达妙 DM-MC02 控制板（STM32H723VGT6，Cortex-M7，520 MHz）** 的从板工程，负责 **龙门架 4×M3508** 与 **摩擦轮 2×M3508** 的本地实时控制，通过 **FDCAN3（Classic CAN 1 Mbps）** 接收主板 `HeavyRobotMainBoard` 的轻量指令并回传执行状态。

> 配套主板仓库：[yskill666/IronWorld-H7](https://github.com/yskill666/IronWorld-H7.git)（HeavyRobotMainBoard）
>
> 当前固件默认处于**安全失能状态**：`FRICTION_ACTUATION_ENABLED = 0`、`GANTRY_ACTUATION_ENABLED = 0`。会完成反馈读取、控制解算与状态上报，但下发给电机的电流指令为 0。实车首测确认 CAN、ID、方向、限位和供电后，再逐项改为 `1`。

---

## 1. 系统角色与数据流

```mermaid
flowchart LR
    RC["主板 DR16 遥控"] --> MAIN["HeavyRobotMainBoard\n模式仲裁 / 0x300 发送"]
    MAIN -- "FDCAN3\n0x300 每10 ms" --> SLAVE["HeavyRobotSlaveBoard"]
    SLAVE -- "FDCAN3\n0x301 每20 ms" --> MAIN
    SLAVE --> C1["FDCAN1\n龙门架 4×M3508"]
    SLAVE --> C2["FDCAN2\n摩擦轮 2×M3508"]
    C1 -. "反馈 0x201~0x204" .-> SLAVE
    C2 -. "反馈 0x201~0x202" .-> SLAVE
```

从板本地闭环只依赖主板下发的三个权限位与两个归一化目标量；即使主板遥控器离线，只要 `ENABLE_ALL` 与对应执行机构使能位仍有效且心跳未超时，从板就继续按最近命令运行。主板心跳超过 **100 ms** 未更新，或任一电机反馈超过 **50 ms** 未更新，对应执行机构立即停机并整组刷零。

---

## 2. 硬件资源与 CAN 分配

| 总线 | 外设配置 | 用途 | 电机与映射 | 控制/反馈帧 |
| --- | --- | --- | --- | --- |
| `FDCAN1` | Classic 1 Mbps，`TxFifo=16`，RX→`FIFO1` | 龙门架 | 4×M3508：ID1 前后左、ID2 前后右、ID3 升降左、ID4 升降右 | 控制 `0x200`，反馈 `0x201~0x204` |
| `FDCAN2` | Classic 1 Mbps，`TxFifo=16`，RX→`FIFO0` | 摩擦轮 | 2×M3508：ID1 左轮、ID2 右轮 | 控制 `0x200`，反馈 `0x201~0x202` |
| `FDCAN3` | Classic 1 Mbps，`TxFifo=16`，RX→`FIFO0` | 主从通信 | 主板 ↔ 从板 | 接收 `0x300`，发送 `0x301` |

- 三路 FDCAN 均为 `FDCAN_MODE_NORMAL`，`NominalPrescaler=8`、`SJWH=3`、`SyncSeg1=9`、`SyncSeg2=3`，位速率 1 Mbps。
- `bsp_can` 仅收发 **Classic CAN 数据帧**；`FDCAN1/2/3` 对应逻辑编号 `BSP_CAN1/2/3`，标准 ID 范围过滤并配置全局过滤；三路业务分别由对应 FIFO 接收：`FDCAN1 → RX_FIFO1`、`FDCAN2/3 → RX_FIFO0`。
- CAN 收发均经 `modules/motor/dj_motor` 打包，单路控制组 `0x200` 一帧 8 字节承载 4 个槽位，当前龙门架占满 4 槽，摩擦轮占前 2 槽（各自独立总线，互不冲突）。

### 2.1 时钟、内存与基础环境

| 项目 | 配置 |
| --- | --- |
| MCU / 主频 | STM32H723VGT6，`SYSCLK = 520 MHz`，`bsp_dwt_init(520U)` |
| Cache | `ICache = Enabled`，`DCache = Disabled` |
| FreeRTOS | CMSIS-RTOS2，`configTICK_RATE_HZ = 1000`，`configTOTAL_HEAP_SIZE = 65535` |
| 内存布局 | 实际链接脚本 `STM32H723xG_ram_d1.ld`：`.data/.tdata/.tbss/.bss → RAM_D1`，`._user_heap_stack → DTCMRAM` |
| 链接脚本防覆盖 | 根 `CMakeLists.txt` 用户区用 `string(REPLACE ...)` 将 `-T` 从 CubeMX 默认脚本替换为 `STM32H723xG_ram_d1.ld`，并设置 `LINK_DEPENDS` |
| 调试 | SEGGER RTT 日志基础库已同步；Live Watch 可直接观测各 `g_*_dbg` |

---

## 3. FDCAN3 主从通信协议

定义于主从共用的 [`component/comp_cmd/board_comm_def.h`](component/comp_cmd/board_comm_def.h)：Classic CAN 标准帧、8 字节、**小端序**，`0x300` 由主板周期 10 ms 发送，`0x301` 由从板周期 20 ms 发送；协议当前无 CRC/序号跳变检测，仅以 100 ms 接收超时作为通信失效判据，`seq` 为逐帧递增计数（uint8 自然回绕）。

### 3.1 `0x300` 主板 → 从板（命令帧）

| 字节 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `flags` | bitfield | bit0 `BOARD_FLAG_ENABLE_ALL` 全局使能；bit1 `BOARD_FLAG_FRICTION_EN` 摩擦轮使能；bit2 `BOARD_FLAG_GANTRY_EN` 龙门架使能 |
| 1 | `seq` | `uint8_t` | 主板发送序号 |
| 2..3 | `gantry_x` | `int16_t` LE | 龙门架前后指令，归一化范围 `-1000..+1000` |
| 4..5 | `gantry_z` | `int16_t` LE | 龙门架升降指令，归一化范围 `-1000..+1000` |
| 6..7 | reserved | — | 填 0，从板忽略 |

主板侧取值：`ENABLE_ALL ← robot_perm.enable_all`；`FRICTION_EN ← robot_perm.shoot_en`；`GANTRY_EN ← robot_perm.gantry_en`。仅在龙门架使能模式下，`gantry_x ← ch_ly × 1000`，`gantry_z ← ch_lx × 1000`（限幅取整）。从板不解释摇杆、不接收遥控器信号。

### 3.2 `0x301` 从板 → 主板（反馈帧）

| 字节 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| 0 | `status` | bitfield | bit0 `BOARD_STAT_FRICTION_READY`；bit1 `BOARD_STAT_GANTRY_ONLINE`；bit2 `BOARD_STAT_FAULT` |
| 1 | `seq` | `uint8_t` | 从板发送心跳序号 |
| 2..3 | `friction_rpm_l` | `int16_t` LE | 左摩擦轮实际转子转速（反馈原始符号） |
| 4..5 | `friction_rpm_r` | `int16_t` LE | 右摩擦轮实际转子转速 |
| 6..7 | reserved | — | 0 |

状态位来源：

- `FRICTION_READY`：摩擦轮控制层在 `ENABLE_ALL && FRICTION_EN`、双轮均在线且两轮都满足 `|speed_rpm - target_rpm| ≤ ready_tol_rpm` 时置位；
- `GANTRY_ONLINE`：龙门架控制层反馈四颗电机全部在 `offline_ms` 内有效时置位；
- `FAULT`：`gantry_fault`，或龙门架未全部在线时由通信层强制置位。

主板侧 `board_comm_friction_ready()` 要求 **100 ms 内收到过有效 `0x301` 且 bit0 置位**，当前已接入主板拨弹安全互锁。

---

## 4. 固件框架与目录

```text
HeavyRobotSlaveBoard/
├── README.md                      # 本文件
├── CMakeLists.txt                 # CubeMX 主工程 + 用户区：子目录、RAM_D1 链接脚本覆盖
├── CMakePresets.json              # Ninja Debug / Release 预设
├── NewWorld.STM32H723VGT6.ioc     # CubeMX 硬件配置（工程名沿用生成时的名字）
├── STM32H723xG_ram_d1.ld          # 实际使用的 RAM_D1 链接脚本（独立保存，防覆盖）
├── STM32H723xG_flash.ld           # CubeMX 默认脚本（当前构建不使用）
├── startup_stm32h723xx.s
├── cmake/                         # gcc-arm-none-eabi.cmake、stm32cubemx/CMakeLists.txt 等
├── Core/
│   ├── Inc/                       # CubeMX 生成头文件（main.h、FreeRTOSConfig.h、fdcan.h 等）
│   └── Src/                       # main.c、freertos.c、fdcan.c、usart.c、dma.c、gpio.c 等
├── Drivers/                       # STM32H7 HAL / CMSIS
├── Middlewares/                   # FreeRTOS / CMSIS-RTOS2
├── SEGGER/                        # RTT 调试库
├── component/
│   └── comp_cmd/
│       ├── comp_cmd.h             # 公共错误码 err_t
│       └── board_comm_def.h       # 主从通信协议定义与打包/解包 inline 函数
├── bsp/
│   ├── bsp_can/                   # H7 FDCAN 封装：初始化/启动/订阅/收发
│   ├── bsp_dwt/                   # DWT CYCCNT 时间基准（增量式 PID dt）
│   ├── bsp_log/                   # RTT 日志
│   └── bsp_uart/                  # 与主板共用的 DMA 串口基础；从板当前业务不使用
├── modules/
│   └── motor/dj_motor/            # M3508/M2006/GM6020 CAN 路由、限幅、反馈解码、组播发送
├── PID/
│   ├── pid_incremental/           # 增量式 PID（摩擦轮/龙门架速度环使用）
│   └── pid_location/              # 位置式 PID（共享库，当前从板未调用）
├── app/
│   ├── board_comm/                # board_comm_slave.c/.h：FDCAN3 从板协议栈
│   └── can_device/                # can_device.c/.h：三路 CAN 设备注册与启动总入口
├── calculate/
│   ├── friction_control/          # friction_control.c/.h：双摩擦轮反向对转速度环
│   └── gantry_control/            # gantry_control.c/.h：龙门架前后/升降四电机速度环
└── task/
    ├── comm_task/                 # comm_task.c/.h：2 ms 通信任务
    └── slave_ctrl_task/           # slave_ctrl_task.c/.h：2 ms 控制任务
```

`build/` 为构建输出，已在 `.gitignore` 中忽略。`Core/`、`Drivers/`、`Middlewares/`、`cmake/`、启动文件和 `.ioc` 由 CubeMX 生成/管理；业务改动位于 `bsp`、`modules`、`PID`、`component`、`app`、`calculate`、`task`。

---

## 5. 启动与任务模型

### 5.1 启动顺序

```text
main()
├── HAL_Init / SystemClock_Config（520 MHz）
├── MX_GPIO_Init / MX_DMA_Init / MX_ADC1_Init / MX_DAC1_Init
├── MX_FDCAN1_Init / MX_FDCAN2_Init / MX_FDCAN3_Init / MX_UART5_Init
├── USER CODE 2
│   ├── bsp_dwt_init(520U)          // 使能 DWT 周期计数器，PID 时间基准依赖它
│   └── can_device_init()
│       ├── bsp_can_init()          // 仅配标准 ID 全通滤波与 FIFO 路由
│       ├── can_device_register_all()
│       │   ├── dj_motor_bus_init(&s_can1_dj_bus, BSP_CAN1) → gantry_control_init()
│       │   ├── dj_motor_bus_init(&s_can2_dj_bus, BSP_CAN2) → friction_control_init()
│       │   └── board_comm_slave_init()   // 订阅 FDCAN3 0x300
│       └── bsp_can_start()         // 启动三路 FDCAN 并激活 FIFO 接收通知
├── osKernelInitialize()
├── MX_FREERTOS_Init()              // 创建 defaultTask、commTask、slaveCtrlTask
└── osKernelStart()
```

`can_device_init()` 任一步失败会进入 `Error_Handler()`，不会带错误继续启动调度器。

### 5.2 FreeRTOS 任务（CMSIS-RTOS2）

| 任务名 | 入口 | 栈 | 优先级 | 周期/行为 |
| --- | --- | --- | --- | --- |
| `defaultTask` | `StartDefaultTask` | 128 字 | `osPriorityNormal` | CubeMX 默认占位任务，`osDelay(1)` |
| `commTask` | `comm_task` | 1024 字 | `osPriorityAboveNormal` | 每 2 ms 调 `board_comm_slave_step()`，内部 20 ms 分频发送 `0x301` |
| `slaveCtrlTask` | `slave_ctrl_task` | 1024 字 | `osPriorityAboveNormal` | 进入循环前初始化两套增量式 PID；每 2 ms 依次执行 `Friction_Mode(); Gantry_Mode();` |

任务定义位于 `Core/Src/freertos.c` 并同步到 `.ioc` 的 `FREERTOS.Tasks01`；`task/comm_task` 与 `task/slave_ctrl_task` 提供强符号入口，覆盖 CubeMX 的 `__weak` 默认函数。

---

## 6. 控制策略与当前参数

所有可调参数均集中在各自 `.c` 顶部的 `static const` 配置结构体与宏中；业务代码零 `malloc`、零递归、每个 `if` 仅判断单一条件、全静态分配。

### 6.1 龙门架 `calculate/gantry_control`

- 四颗 M3508 由 FDCAN1 的 `dj_motor_bus_t` 管理；`Gantry_Mode()` 读取反馈与在线状态，满足 `ENABLE_ALL && GANTRY_EN` 且四轮在线才计算速度环。
- `gantry_x` / `gantry_z` 除以 `BOARD_GANTRY_CMD_LIMIT=1000` 并限幅 `±1`，经 `deadband=0.05` 后乘最大转速得到目标转子 RPM；`x` 同时给 ID1/ID2，`z` 同时给 ID3/ID4。
- 每颗电机独立增量式 PID，控制量限幅后按方向写命令；四颗同属 `0x200` 组，四槽写齐后由 `dj_motor` 一帧发出。
- 任一轮不在线或权限/心跳失效：`gantry_stop()` 复位全部速度环、目标与调试指令清零，整组 `0x200` 刷全零帧。

| 配置项 | 当前值 |
| --- | --- |
| `GANTRY_ACTUATION_ENABLED` | `0`（只解算，实际发 0） |
| 电机与 ID | `M3508`，`{1, 2, 3, 4}` → `X_L, X_R, Z_L, Z_R` |
| 方向取反 `reversed` | `{false, true, false, true}`（左右对装一正一反，实测后按需调整） |
| 最大转速 | `max_rpm_x = 2000 rpm`，`max_rpm_z = 2000 rpm`（满杆、转子侧） |
| 指令死区 / 指令范围 | `deadband = 0.05`；输入 `-1000..1000` |
| 电流指令上限 | `cmd_max = 10000`（M3508 协议原始值上限 16384） |
| 离线超时 | `offline_ms = 50 ms` |
| 速度环 PID | 增量式：`kp=12.0, ki=50.0, kd=0.0, max_out=10000, deadband=0, improve=NONE`，无前馈 |

### 6.2 摩擦轮 `calculate/friction_control`

- 两颗 M3508 由 FDCAN2 的独立 `dj_motor_bus_t` 管理；仅 `ENABLE_ALL && FRICTION_EN`、双轮在线且心跳有效时运行。
- 两颗轮采用相同逻辑目标 `target_rpm=5000`，`reversed={false,true}` 使物理输出反向对转；若出弹方向相反，对调该配置。
- 每轮独立增量式速度环，输出限幅后按 `FRICTION_ACTUATION_ENABLED` 发电流或置 0；同组两槽写齐后由 `dj_motor` 组播 `0x200`。
- 就绪判据：两轮均在线，且 `|实际转速 - 目标转速| ≤ ready_tol_rpm` 时 `ready=true`；结果写入 `g_friction_dbg.ready` 并回填通信层 `BOARD_STAT_FRICTION_READY`。任一条件失败或停机都会回填 `ready=false`。
- 任何失权、心跳超时或任一轮离线：`fric_stop()` 复位 PID、命令清 0、整组刷零并通知通信层未就绪。

| 配置项 | 当前值 |
| --- | --- |
| `FRICTION_ACTUATION_ENABLED` | `0`（只解算，实际发 0） |
| 电机与 ID | `M3508`，`{1, 2}` → `FRICTION_WHEEL_L, FRICTION_WHEEL_R`，FDCAN2 `0x200` 槽0/1 |
| 方向取反 `reversed` | `{false, true}`，反向对转 |
| 目标转子转速 | `target_rpm = 5000 rpm` |
| 就绪容差 | `ready_tol_rpm = 300 rpm` |
| 电流指令上限 | `cmd_max = 12000` |
| 离线超时 | `offline_ms = 50 ms` |
| 速度环 PID | 增量式：`kp=12.0, ki=50.0, kd=0.0, max_out=12000, deadband=0, improve=NONE`，无前馈 |

### 6.3 底层驱动摘要

- `modules/motor/dj_motor`：按型号（M3508/M2006/GM6020）与设备 ID 自动推导控制组、槽位、反馈 ID；指令限幅与打包（每槽有符号 `int16` 大端）、反馈解包与浮点换算均在任务侧完成，ISR 仅保存原始整数；一个总线对象只占一个 `bsp_can` 订阅槽，本从板分别在 CAN1、CAN2 各实例化一个。
- `bsp_can`：`bsp_can_init()` 只做标准 ID `0x000~0x7FF` 范围全通过滤与全局过滤配置，`bsp_can_start()` 才 `HAL_FDCAN_Start()` 并激活对应 FIFO 新消息通知；发送前检查 TX FIFO 空闲、满则返回 `BUSY`；`FDCAN1 → FIFO1`、`FDCAN2/3 → FIFO0`；接收同时实现 FIFO0/FIFO1 回调。
- `bsp_dwt`：520 MHz `DWT->CYCCNT` 时间基准；`bsp_dwt_init(520U)` 已在 `main.c` 调度器启动前调用。
- `board_comm_slave`：临界区短关中断保护共享上下文；接收回调仅校验 ID/长度/IDE 并保存 `board_cmd_t` 与时间戳；`get_cmd()` 超时或未收到时清零输出；20 ms 发送独立于主板心跳，掉线后仍持续上报状态，便于主板识别从板存活与电机故障。

---

## 7. 安全联锁与状态观测

- **默认失能**：`FRICTION_ACTUATION_ENABLED=0`、`GANTRY_ACTUATION_ENABLED=0`。两套速度环仍运算并更新 `g_friction_dbg.cmd` / `g_gantry_dbg.cmd`，但实际 `dj_motor_set_command(...,0)`，电机不出力。
- **主板心跳看门狗**：`BOARD_COMM_TIMEOUT_MS=100`；超过 100 ms 未收到合法 `0x300`，`board_comm_slave_get_cmd()` 返回 `false`，摩擦轮与龙门架均停机刷零。
- **模式权限**：`BOARD_FLAG_ENABLE_ALL` 必须置位；摩擦轮还要求 `BOARD_FLAG_FRICTION_EN`，龙门架还要求 `BOARD_FLAG_GANTRY_EN`。
- **电机离线保护**：`dj_motor_is_online()` 使用 `HAL_GetTick()` 与反馈时间戳，超时 50 ms 判离线；停止时 `dj_motor_zero_and_flush()` 会清整组缓存并立即发全零帧。
- **反馈状态**：`BOARD_STAT_FRICTION_READY` 仅在双摩擦轮均在线且达到容差内目标转速时置位；`BOARD_STAT_GANTRY_ONLINE` 仅在四颗龙门架电机全部在线时置位；从板无主板命令或急停时 `FAULT` 会根据实际在线状态上报。
- **无动态内存**：业务模块均为静态控制块、固定数组与栈对象；仅 FreeRTOS 内核静态配置的 heap_4 用于创建动态任务。

### 7.1 Live Watch 调试变量

| 变量 | 位置 | 关键字段 |
| --- | --- | --- |
| `g_friction_dbg` | `calculate/friction_control/friction_control.c` | `target_rpm`、`speed_rpm[2]`、`cmd[2]`、`ready`、`online` |
| `g_gantry_dbg` | `calculate/gantry_control/gantry_control.c` | `target_rpm[4]`、`speed_rpm[4]`、`cmd[4]`、`online`、`enabled` |
| `g_slave_board_dbg` | `app/board_comm/board_comm_slave.c` | `rx_flags`、`rx_seq`、`rx_gantry_x/z`、`tx_status`、`tx_seq`、`tx_rpm_l/r`、`online` |

---

## 8. 构建

环境：CMake ≥ 3.22、Ninja、`arm-none-eabi-gcc`（GNU 14.3.1 验证通过），或支持 CMake Presets 的 STM32CubeCLT / VS Code。

```powershell
# 在 HeavyRobotSlaveBoard 根目录执行
cmake --preset Debug --fresh
cmake --build --preset Debug --clean-first
```

- 生成固件：`build/Debug/NewWorld.STM32H723VGT6.elf`（可执行文件名沿用 CubeMX `.ioc` 的工程名，仓库/项目名为 HeavyRobotSlaveBoard）。
- 实际编译链接使用 `STM32H723xG_ram_d1.ld`，不是 CubeMX 默认 `STM32H723xG_flash.ld`；重新 Generate Code 后根 `CMakeLists.txt` 的用户区与 `.ioc` 任务配置一般保留，若 CubeMX 提示覆盖用户文件需确认不要丢 `add_subdirectory`、`string(REPLACE ...)`、`LINK_DEPENDS`。
- 当前版本最近一次全量 Debug 编译：**69/69 步，0 error、0 warning**，`comm_task`、`slave_ctrl_task`、`board_comm_slave_*`、`Friction_Mode`、`Gantry_Mode` 及各调试结构体均已链接；使用内存约 `DTCMRAM 1536 B / RAM_D1 77864 B / FLASH 78856 B`（以实际构建输出为准）。

---

## 9. 当前状态与上车前检查

已实现并编译通过：

- [x] H7 底层从主板同步（FDCAN、DWT、dj_motor、PID、RAM_D1 脚本防覆盖构建）
- [x] FDCAN3 主从通信（主板侧 `board_comm` + 从板侧 `board_comm_slave`，8 字节帧定义/打包/解包、心跳、状态回填）
- [x] 摩擦轮 2×M3508 反向对转速度环、就绪判定、看门狗停机
- [x] 龙门架 4×M3508 前后/升降分组速度环、越权/离线停机、状态回填
- [x] `commTask` / `slaveCtrlTask` 任务接入与 `can_device_init()` 启动接入
- [ ] 实板闭环验收：电机 ID/转向/力矩方向、龙门架限位、摩擦轮出弹方向、与主板的 CAN3 互通与掉线保护

实车调试顺序建议：

1. 保持 `FRICTION_ACTUATION_ENABLED=0`、`GANTRY_ACTUATION_ENABLED=0`，核对 FDCAN1/FDCAN2 接线、终端电阻、电机供电与 ID；在 Live Watch 确认 `g_friction_dbg.online/speed_rpm`、`g_gantry_dbg.online/speed_rpm` 有反馈。
2. 断开轮子或让机构空载，先只把摩擦轮宏改为 `1`，在受限目标/安全供电条件下确认两轮转向相反且反馈为正目标方向（反向时调 `reversed` 或目标符号）。确认停权、心跳丢失后立即卸力。
3. 再单独打开龙门架宏，先小占空/低目标确认前后平移与升降方向、左右同步；核实机械限位与外部保护后再加载。
4. 联调主板：确认主板 `g_board_dbg` 的 `tx_* / online / rx_*` 与从板 `g_slave_board_dbg` 对应；确认只有 `FRICTION_READY` 后主板才允许拨弹。

> 本工程为比赛机器人固件，默认安全配置不等于硬件最终参数；上电前请自行核对供电、急停、机械干涉和 CAN 终端。
