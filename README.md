# HeavyRobotSlaveBoard · RM 2027 重装机器人从板固件

基于 **达妙 DM-MC02 控制板（STM32H723VGT6，Cortex-M7，520 MHz）** 的从板工程，负责 **龙门架 4×M2006** 与 **摩擦轮 2×M3508** 的本地实时控制，通过 **FDCAN3（Classic CAN 1 Mbps）** 接收主板 `HeavyRobotMainBoard` 的轻量指令并回传执行状态。

> 配套主板仓库：[yskill666/IronWorld-H7](https://github.com/yskill666/IronWorld-H7.git)（HeavyRobotMainBoard）
>
> 摩擦轮默认处于**安全失能状态**：`FRICTION_ACTUATION_ENABLED = 0`，只完成反馈读取、控制解算与状态上报，实际下发电流为 0。龙门架 `GANTRY_ACTUATION_ENABLED = 1` 且 `GANTRY_HOMING_ENABLED = 1U`：在主板下发 `ENABLE_ALL + GANTRY_EN` 后，先执行 X→Z 串行低流堵转回零，回零完成才进入正常双环/锁位。首次实车测试前务必核对 CAN、ID、方向、回零方向、电流限幅与机械限位。

---

## 1. 系统角色与数据流

```mermaid
flowchart LR
    RC["主板 DR16 遥控"] --> MAIN["HeavyRobotMainBoard\n模式仲裁 / 0x300 发送"]
    MAIN -- "FDCAN3\n0x300 每10 ms" --> SLAVE["HeavyRobotSlaveBoard"]
    SLAVE -- "FDCAN3\n0x301 每20 ms" --> MAIN
    SLAVE --> C1["FDCAN1\n龙门架 4×M2006"]
    SLAVE --> C2["FDCAN2\n摩擦轮 2×M3508"]
    C1 -. "反馈 0x201~0x204" .-> SLAVE
    C2 -. "反馈 0x201~0x202" .-> SLAVE
```

从板本地闭环只依赖主板下发的三个权限位与两个归一化目标量；即使主板遥控器离线，只要 `ENABLE_ALL` 与对应执行机构使能位仍有效且心跳未超时，从板就继续按最近命令运行。主板心跳超过 **100 ms** 未更新，或任一电机反馈超过 **50 ms** 未更新，对应执行机构立即停机并整组刷零。

---

## 2. 硬件资源与 CAN 分配

| 总线 | 外设配置 | 用途 | 电机与映射 | 控制/反馈帧 |
| --- | --- | --- | --- | --- |
| `FDCAN1` | Classic 1 Mbps，`TxFifo=16`，RX→`FIFO1` | 龙门架 | 4×M2006（配 C610）：**X 轴（前后）=ID3 左 / ID4 右**，**Z 轴（上下）=ID1 左 / ID2 右** | 控制 `0x200`，反馈 `0x201~0x204` |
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
| 2..3 | `gantry_x` | `int16_t` LE | 龙门架 X 轴（前后，从板 ID3/4）指令，归一化范围 `-1000..+1000` |
| 4..5 | `gantry_z` | `int16_t` LE | 龙门架 Z 轴（上下，从板 ID1/2）指令，归一化范围 `-1000..+1000` |
| 6..7 | reserved | — | 填 0，从板忽略 |

主板侧取值：`ENABLE_ALL ← robot_perm.enable_all`；`FRICTION_EN ← robot_perm.shoot_en`；`GANTRY_EN ← robot_perm.gantry_en`。仅在龙门架使能模式下，`gantry_x ← ch_ly × 1000`（左摇杆上下），`gantry_z ← ch_ry × 1000`（右摇杆上下），仅限幅取整、无额外符号取反或死区。从板不解释摇杆、不接收遥控器信号。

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
│   ├── bsp_dwt/                   # DWT CYCCNT 时间基准（PID dt）
│   ├── bsp_log/                   # RTT 日志
│   └── bsp_uart/                  # 与主板共用的 DMA 串口基础；从板当前业务不使用
├── modules/
│   └── motor/dj_motor/            # M3508/M2006/GM6020 CAN 路由、限幅、反馈解码、组播发送
├── PID/
│   ├── pid_incremental/           # 增量式 PID（摩擦轮速度环使用）
│   └── pid_location/              # 位置式 PID（龙门架位置-速度双环 / 自动调参使用）
├── app/
│   ├── board_comm/                # board_comm_slave.c/.h：FDCAN3 从板协议栈
│   └── can_device/                # can_device.c/.h：三路 CAN 设备注册与启动总入口
├── calculate/
│   ├── friction_control/          # friction_control.c/.h：双摩擦轮反向对转速度环
│   └── gantry_control/            # gantry_control.c/.h：龙门架 X/Z 各两颗 M2006 同步双环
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
| `slaveCtrlTask` | `slave_ctrl_task` | 1024 字 | `osPriorityAboveNormal` | 进入循环前初始化摩擦轮增量式 PID 及龙门架四电机位置/速度双环 PID；每 2 ms 依次执行 `Friction_Mode(); Gantry_Mode();` |

任务定义位于 `Core/Src/freertos.c` 并同步到 `.ioc` 的 `FREERTOS.Tasks01`；`task/comm_task` 与 `task/slave_ctrl_task` 提供强符号入口，覆盖 CubeMX 的 `__weak` 默认函数。

---

## 6. 控制策略与当前参数

所有可调参数均集中在各自 `.c` 顶部的 `static const` 配置结构体与宏中；业务代码零 `malloc`、零递归、每个 `if` 仅判断单一条件、全静态分配。

### 6.1 龙门架 `calculate/gantry_control`

- 四颗 M2006（配 C610）由 FDCAN1 的 `dj_motor_bus_t` 管理；`Gantry_Mode()` 读取四轮反馈并做主控心跳/权限/离线判断，只有 `ENABLE_ALL && GANTRY_EN` 且四轮在线才运行双环。
- 每颗 M2006 使用精确 36:1 减速比把单圈 8192 计数编码器展开为输出轴多圈角度（deg）。每颗电机各有一套外环（轴目标角−实际角→目标转子 rpm）与内环（目标 rpm−实际 rpm→电流指令）；同轴两颗电机共享一个目标角，但各自反馈闭环。运行期为 4 套独立实例 `s_angle_pid[GANTRY_MOTOR_COUNT]` / `s_speed_pid[GANTRY_MOTOR_COUNT]`，按 `gantry_motor_index_e`（`GANTRY_MOTOR_X0/X1/Z0/Z1`）下标 i 分别绑定 `static const` 配置数组 `s_gantry_angle_pid_cfg[i]` / `s_gantry_speed_pid_cfg[i]`；初始化、归零退出、SWD 调参退出与失能复位均按索引恢复各自默认参数。
- **零点偏移**：四颗 M2006 各保存 `zero_offset_deg[4]`，所有双环/软限位/调参反馈统一用 `rel_deg = raw_total_deg - zero_offset_deg`。
- **四电机独立卡弹回零 `HOME_X → HOME_Z → HOME_DONE`**：仅在 `ENABLE_ALL && GANTRY_EN` 且对应轴未整轴就绪时执行，回零完成前屏蔽该轴主板摇杆与调参。进入某轴时两颗电机都置 `homed[i]=false`、`stall_ms[i]=0`、`home_target[i]=raw_total_deg[i]`，每颗先按自身索引从 `s_gantry_angle_pid_cfg[i]` / `s_gantry_speed_pid_cfg[i]` 恢复默认外环/内环并清状态，再把内环 `max_out` 临时限到 X `2800` / Z `2500`。每颗未到位电机独立将 `home_target[i]` 以 `home_dir × 120°/s × dt` 匀速牵引（输出轴 120°/s＝转子 720 rpm），目标沿回零方向最多领先 `raw_total_deg[i]` 30°；随后直接走该电机原有位置外环→速度内环追自己的 `home_target[i]`。**两层卡弹确认**：只有 `|home_target-raw_total| > 15°`、`|given_current| > 1800`、`|speed_rpm| < 30` 三条件同时成立才 `stall_ms[i] += dt_ms`，任一不满足立即清零；累计 `≥200 ms` 即确认该颗到位，写自身 `zero_offset_deg[i]=raw_total_deg[i]`、`pid_loc_reset` 清外环内环、`homed[i]=true` 并撤掉该颗大电流。同轴先到位的一颗在内环仍限 X `2800` / Z `2500` 下用双环把目标原地锁在相对自身零点 `0°`，不提前恢复 8000；只有本轴两颗都 `homed==true` 才按索引 `[a,b]` 从默认配置数组恢复两颗完整的默认外环/内环参数（含 `max_out=8000`、kp/ki/积分限幅与 `PID_LOC_IMPROVE_*`）并清积分/电流快照，共享目标设 `home_backoff_deg=0.0°`（顶到位记零点后原地停在 0°，不再反向微退）并进入下一轴。**整轴总超时** `home_timeout_ms=10000 ms` 只用于断皮带/空转/方向反等保护，超时即该轴停机、按索引恢复默认 PID 并锁存内部故障标志 `s_gantry.home_x_fault/home_z_fault`，不参与到位判据。切入 ESTOP/`ENABLE_ALL=0` 自动清除内部故障标志、总计时与各 `stall_ms`，保留已到位标志/零点，切回 GANTRY 挡可直接重跑未完成轴。`GANTRY_HOMING_ENABLED=0` 时首次有效反馈直接作为零位。
- **切挡 vs 掉线/急停**：只有某轴任一 M2006 的 FDCAN1 反馈超过 `150 ms` 离线才清除该轴 `homed` 并复位待回零状态。正常切出龙门架挡（`ENABLE_ALL=1, GANTRY_EN=0`）不清零点，已回零轴忽略输入并原地双环锁位。急停/`ENABLE_ALL=0`/FDCAN3 心跳超时只清零输出，并把四颗 PID 恢复默认参数、清积分和速度前馈基线，不清零点/目标；`s_prev_enable_all` 检测 `ENABLE_ALL` 0→1 上升沿后，已回零轴把目标重新对齐当前相对实际角并过软限位、按索引恢复该轴双环 PID 默认参数，因此急停下手推后的恢复是原地接管而非抽回旧目标，恢复首帧只把 `target_prev` 同步为 `target_now`、前馈为 0。FDCAN1 掉线恢复后按待回零状态重新回零。
- 正常模式：`ENABLE_ALL` 0→1 时已回零轴把共享目标对齐当前相对实际角并过软限位；随后主板的 `gantry_x/gantry_z` 经 `BOARD_GANTRY_CMD_LIMIT=1000` 归一化、`deadband=0.05` 后乘 `max_dps_x/z=333.3333°/s`，每 2 ms 积分到目标角，再经软限位后进入双环。
- **速度前馈**（仅归零完成后的正常闭环阶段）：每拍用软限位裁剪后的共享目标角做差分 `v_ref = (target_now - target_prev) / dt`，`ff_rpm = clamp(v_ref × 6.0, -2500, +2500)`（M2006 36:1，输出轴 1 deg/s = 转子 6 rpm），同拍叠加到同轴两颗电机的目标转速。使能刚切换或归零刚完成的首帧只执行 `target_prev = target_now`、本拍前馈为 0；SWD 调参阶段前馈恒为 0，回零状态机不参与前馈。
- **同轴双电机交叉耦合同步环**（仅归零完成后的双环路径生效；回零状态机内严格关闭，SWD 调参接管时旁路）：`sync_kp = 80.0 rpm/deg`，`sync_max_rpm = 400.0 rpm`；`sync_err_x = actual_deg[X0] - actual_deg[X1]`，`sync_comp_x = clamp(80 × sync_err_x, -400, +400)`，`target_rpm[X0] -= sync_comp_x`、`target_rpm[X1] += sync_comp_x`；Z 轴用 `sync_err_z = actual_deg[Z0] - actual_deg[Z1]` 同理。外环输出叠加前馈与同步补偿后，统一 `clamp(±3000 rpm)` 再送入各自速度内环。保持锁位阶段目标不变故前馈差分为 0，同步环继续纠偏。
- 自动调参钩子（`pos_tune.h`，`SAFE_TUNE_ENABLED=1`）：`g_gantry_x_tune / g_gantry_x_tune_fb` 与 `g_gantry_z_tune / g_gantry_z_tune_fb`。仅当 `ENABLE_ALL=1`、`GANTRY_EN=1` 且对应轴 `homed=true` 时对应 `fb.active=1`；`tune.enable != 0` 时跳过主板增量，`pos_tune_apply_dual()` 同拍更新该轴左右两颗电机的内外环参数并接管共享目标角；目标仍先过软限位再进入双环。失能、非龙门架模式、通信超时或未回零会清对应 `active` 与 `tune.enable`。SWD 调参退出（`tune.enable→0` 或上述任一失能路径）时，该轴两颗电机按自身索引从 `static const` 默认表恢复完整外环/内环参数并清积分。
- 急停/失能/权限或心跳失效：`gantry_output_off()` 把四颗 PID 恢复默认参数、清积分与电流快照、整组 `0x200` 刷全零帧，但保持已建立的零点与目标；FDCAN1 离线仅复位对应轴并重新等待回零。

| 配置项 | 当前值 |
| --- | --- |
| `GANTRY_ACTUATION_ENABLED` / `GANTRY_HOMING_ENABLED` | `1` / `1U`（正常双环输出 + 低流堵转回零；上场禁用调参时改 `SAFE_TUNE_ENABLED=0`） |
| 电机与 ID（按 `[X0, X1, Z0, Z1]`，即 `GANTRY_MOTOR_X0/X1/Z0/Z1`） | `M2006`（C610），`{3, 4, 1, 2}`；X 轴（前后）=ID3/ID4（反馈 `0x203/0x204`），Z 轴（上下）=ID1/ID2（反馈 `0x201/0x202`） |
| 方向取反 `reversed` | `{false, true, false, true}`（新索引：X(ID3) 正 / X(ID4) 反；Z(ID1) 正 / Z(ID2) 反；实测后按需调整） |
| 外环输出上限 | 每颗独立 `s_gantry_angle_pid_cfg[i].max_out = 3000 rpm`（转子侧目标转速，不再被整体覆盖为 2000） |
| 正常模式目标角速度 | `max_dps_x = max_dps_z = 333.3333°/s`（≈2000 rpm÷36×6） |
| 角度软限位（相对零点） | X 轴（前后，ID3/ID4）`soft_min_x_deg = 10.0°`，`soft_max_x_deg = 1500.0°`；Z 轴（上下，ID1/ID2）`soft_min_z_deg = 10.0°`，`soft_max_z_deg = 880.0°` |
| 指令死区 / 指令范围 | `deadband = 0.05`；主板输入 `-1000..1000` |
| 正常电流指令上限 | `cmd_max = 8000`（回零完成原地锁位与正常控制） |
| 回零临时内环 `max_out` | X `x_home_cmd_max=2800`，Z `z_home_cmd_max=2500`；整轴两颗都到位后才恢复 `8000` |
| 回零方向 / 目标牵引速度 | `x_home_dir=z_home_dir=-1.0f`；`home_slew_dps=120°/s`（输出轴，转子 720 rpm） |
| 防跑飞目标领先限制 | `home_lead_limit_deg=30°`（沿 `home_dir` 方向最多领先当前 `raw_total_deg`） |
| 卡弹第一层（缺一不可） | `|home_target - raw_total| > 15°`；`|given_current| > 1800`；`|speed_rpm| < 30 rpm` |
| 卡弹第二层 | 三条件连续同时成立 `stall_ms[i] += dt_ms`，`stall_ms[i] ≥ 200 ms` 确认；任一失败立即清零 |
| 单颗到位后 | 记自身零点、清该颗外环/内环 PID、`homed[i]=true`；低限流双环原地锁相对零点 `0°` 等同伴 |
| 整轴收尾 | 仅 `homed[a] && homed[b]` 后按索引 `[a,b]` 从默认配置数组恢复两颗完整 PID 参数（含内环 `max_out=8000`）并清积分/电流快照、共享目标 `home_backoff_deg=0.0°`（不微退）、切下一轴 |
| 整轴总超时故障 | `home_timeout_ms=10000 ms` 仅防断皮带/空转/方向反；停机恢复默认 PID 并锁存内部故障标志，切入 ESTOP 自动清除后重试 |
| M2006 离线超时 | `offline_ms = 150 ms`（仅离线清除 homed） |
| 外环位置 PID 配置（4 套独立，纯比例） | 每颗 `kp=160.0, ki=0.0, kd=0.0, max_out=3000.0 rpm, deadband=0.0°, improve=PID_LOC_IMPROVE_NONE`；零死区、无外环积分残留 |
| 内环速度 PID 配置（4 套独立） | 位置式：X0/X1 `kp=16.0`，Z0/Z1 `kp=12.0`；全部 `ki=50.0, kd=0.0, max_out=8000.0, deadband=0.0, improve=PID_LOC_IMPROVE_INTEGRAL_LIMIT, integral_limit=3000.0` |
| 速度前馈 | 正常闭环 `v_ref=(target_now-target_prev)/dt`（目标先过软限位），`ff_rpm=clamp(v_ref×6.0, -2500.0, +2500.0)`；使能/归零/调参切换首帧仅 `target_prev=target_now` 输出 0；归零及 SWD 调参阶段为 0 |
| 同轴交叉耦合同步环 | `sync_kp=80.0 rpm/deg`，`sync_max_rpm=400.0 rpm`；`sync_err=actual[a]-actual[b]`，`sync_comp=clamp(sync_kp×sync_err, ±sync_max_rpm)`；X0/Z0 减补偿、X1/Z1 加补偿；仅归零完成后双环启用，归零阶段严格关闭 |
| 合成目标转速统一限幅 | 外环输出 + 前馈 ± 同步补偿后 `clamp(-3000.0, +3000.0) rpm` 再分别送入四颗速度内环 |
| 默认参数恢复时机 | `gantry_pid_init()` 初始化、每轴回零进入/退出（含超时、离线、失能）、SWD 调参退出均按循环下标或对应电机索引恢复 `static const` 默认配置；运行期零 `malloc` |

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

- **失能默认值**：`FRICTION_ACTUATION_ENABLED=0`，摩擦轮只解算不发电流；龙门架默认 `GANTRY_ACTUATION_ENABLED=1`、`GANTRY_HOMING_ENABLED=1U`，只在收到 `ENABLE_ALL + GANTRY_EN` 时按低流回零→双环流程动作。急停/心跳超时立即零输出，FDCAN1 离线才清除对应轴零点标志。
- **主板心跳看门狗**：`BOARD_COMM_TIMEOUT_MS=100`；超过 100 ms 未收到合法 `0x300`，`board_comm_slave_get_cmd()` 返回 `false`，摩擦轮与龙门架均停机刷零。
- **模式权限**：`BOARD_FLAG_ENABLE_ALL` 必须置位；摩擦轮还要求 `BOARD_FLAG_FRICTION_EN`，龙门架还要求 `BOARD_FLAG_GANTRY_EN`。
- **电机离线保护**：`dj_motor_is_online()` 使用 `HAL_GetTick()` 与反馈时间戳，超时 50 ms 判离线；停止时 `dj_motor_zero_and_flush()` 会清整组缓存并立即发全零帧。
- **反馈状态**：`BOARD_STAT_FRICTION_READY` 仅在双摩擦轮均在线且达到容差内目标转速时置位；`BOARD_STAT_GANTRY_ONLINE` 仅在四颗龙门架电机全部在线时置位；从板无主板命令或急停时 `FAULT` 会根据实际在线状态上报。
- **无动态内存**：业务模块均为静态控制块、固定数组与栈对象；仅 FreeRTOS 内核静态配置的 heap_4 用于创建动态任务。

### 7.1 Live Watch 调试变量

| 变量 | 位置 | 关键字段 |
| --- | --- | --- |
| `g_friction_dbg` | `calculate/friction_control/friction_control.c` | `target_rpm`、`speed_rpm[2]`、`cmd[2]`、`ready`、`online` |
| `g_gantry_dbg` | `calculate/gantry_control/gantry_control.c` | 仅 5 项：`target_x`、`target_z`、`actual_deg[4]`（`[X0,X1,Z0,Z1]` 零点校准后实际角）、`sync_err_x`、`sync_err_z`；每周期刷新 |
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
- 当前版本最近一次全量 Debug 编译：**69/69 步，0 error、0 warning**，`comm_task`、`slave_ctrl_task`、`board_comm_slave_*`、`Friction_Mode`、`Gantry_Mode` 及各调试结构体均已链接；使用内存约 `DTCMRAM 1536 B / RAM_D1 78432 B / FLASH 86500 B`（以实际构建输出为准）。

---

## 9. 当前状态与上车前检查

已实现并编译通过：

- [x] H7 底层从主板同步（FDCAN、DWT、dj_motor、PID、RAM_D1 脚本防覆盖构建）
- [x] FDCAN3 主从通信（主板侧 `board_comm` + 从板侧 `board_comm_slave`，8 字节帧定义/打包/解包、心跳、状态回填）
- [x] 摩擦轮 2×M3508 反向对转速度环、就绪判定、看门狗停机
- [x] 龙门架 4×M2006（C610）前后/升降同步位置-速度双环、X→Z 独立低流堵转回零、切挡锁位、越权/离线/急停区分、状态回填、X/Z 独立自动调参钩子
- [x] `commTask` / `slaveCtrlTask` 任务接入与 `can_device_init()` 启动接入
- [ ] 实板闭环验收：电机 ID/转向/力矩方向、龙门架限位、摩擦轮出弹方向、与主板的 CAN3 互通与掉线保护

实车调试顺序建议：

1. 首轮只查接线/反馈时先将龙门架临时设为 `GANTRY_HOMING_ENABLED=0`、`GANTRY_ACTUATION_ENABLED=0`，并保持 `FRICTION_ACTUATION_ENABLED=0`，核对 FDCAN1/FDCAN2 接线、终端电阻、电机供电与 ID；在 Live Watch 确认 `g_friction_dbg.online/speed_rpm` 有反馈，龙门架用 `g_gantry_dbg.actual_deg[X0/X1/Z0/Z1]`、`target_x/target_z`、`sync_err_x/sync_err_z` 观察；转速/指令/在线/回零状态改用 `g_gantry_x_tune_fb`、`g_gantry_z_tune_fb`（`speed_rpm/cmd/active/target_deg/actual_deg/limit_*`）与通信层公开状态接口，不再访问已删除的旧调试字段。
2. 断开轮子或让机构空载，先只把摩擦轮宏改为 `1`，在受限目标/安全供电条件下确认两轮转向相反且反馈为正目标方向（反向时调 `reversed` 或目标符号）。确认停权、心跳丢失后立即卸力。
3. 龙门架实板首次回零前先架空或卸掉负载，核对 `x_home_dir/z_home_dir` 指向安全的收回/落底方向、X/Z 低流限幅与堵转阈值；恢复 `GANTRY_HOMING_ENABLED=1U`、`GANTRY_ACTUATION_ENABLED=1`，只让主板下发 `ENABLE_ALL+GANTRY_EN` 触发 X→Z 回零，用 Live Watch 的 `g_gantry_dbg.target_x/target_z/actual_deg[]/sync_err_x/sync_err_z` 与 `g_gantry_*_tune_fb.active` 观察目标、实际角与调参可用状态，回零进度/故障通过内部状态或通信层状态上报确认；确认 X(ID3/4)、Z(ID1/2) 各两颗分别堵转、零点原地保持和 Z 轴锁位不掉落后再带载。若测得不顺可先 `GANTRY_HOMING_ENABLED=0` 以当前位为 0° 调试双环。
4. 联调主板：确认主板 `g_board_dbg` 的 `tx_* / online / rx_*` 与从板 `g_slave_board_dbg` 对应；确认只有 `FRICTION_READY` 后主板才允许拨弹。

> 本工程为比赛机器人固件，默认安全配置不等于硬件最终参数；上电前请自行核对供电、急停、机械干涉和 CAN 终端。
