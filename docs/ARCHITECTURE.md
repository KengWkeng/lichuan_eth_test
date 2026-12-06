# lc402_igh 项目总文档（架构与源码对照）

> 对照提交：`c14ee9f7406628807511090eb9a34ccd79dc8c72`（默认分支 `main`）。  
> 本文描述**当前源码实际行为**。根目录旧版 `ARCHITECTURE.md` / `ARCHITECTURE.html` 含过时结论，已用短指针替换或标注废弃，请勿再引用其中的 ESI、magic、停止时序等错误说法。

## 1. 项目是什么

CMake 工程名 `lc402_igh`（`CMakeLists.txt`）：用 IgH 用户态库驱动一台 CiA 402 伺服做实验。默认设备身份以实验室捕获 `ethinfo.txt`（2026-11-09）为准：

| 字段 | 值 |
| --- | --- |
| 设备名 | LC10E_V1.04 |
| Vendor | `0x00000766` |
| Product | `0x00000402` |
| Revision | `0x00000204` |

树中**没有** ESI XML、**没有** `esi_parser`、**没有** `docs/` 以外的既有架构稿、**没有** CI。设备描述来自运行时对从站的扫描（`src/bus_scan.c`），而不是解析厂家 XML。

## 2. 进程与可执行文件

| 目标 | 源文件 | 职责 |
| --- | --- | --- |
| `cia402`（静态库） | `include/cia402.h`、`src/cia402.c` | 状态字解码、按目标生成一拍控制字 |
| `cia402_test` | `src/cia402_test.c` | 状态机单元测试（无总线） |
| `pdo_parse_test` | `src/pdo_parse_test.c`、`src/pdo_parse.c` | 固定组 PDO 解析测试 |
| `lc402_rt` | `src/rt_main.c`、`src/bus_scan.c`、`src/pdo_parse.c` | 周期主站；`--scan [position]` 为同二进制扫描模式 |
| `lc402_gui` | `src/main_gui.cpp`、`src/MainWindow.cpp`、`src/MainWindow.h` | Qt6 界面：扫描/配置/启停/指令/显示 |

关系概要：

```text
lc402_gui  --QProcess-->  lc402_rt [--scan | 周期]
     ^                         |
     |      POSIX SHM          |
     +---- /lc402_igh_lc10e ---+
```

- GUI 用 `QProcess` 启动同目录下的 `lc402_rt`（周期）或 `lc402_rt --scan`（扫描）。
- 扫描与快环**互斥**：周期进程通过 `rt_pid` 占用主站；扫描前若 `lc402_rt_is_running(rt_pid)` 为真则拒绝（`src/bus_scan.c`）。扫描使用 `ecrt_open_master`，周期使用 `ecrt_request_master`。
- 界面约 **50 ms** 定时器轮询共享内存（`MainWindow` 中 `QTimer::start(50)`），并把 RT 日志环写入 `lc402.log`；可选跟随 `/var/log/kern.log` 或 `/var/log/syslog` 中的 IgH 行。

## 3. 共享内存协议

定义见 `include/lc402_ipc.h`。

| 项 | 值 / 说明 |
| --- | --- |
| 名称 | `/lc402_igh_lc10e` |
| Magic | `LC402_SHM_MAGIC = 0x3343324C`（布局在加入 `rt_pid` 后变更；**不是**旧文档中的 `0x3143324C`） |
| 顶层字段 | `magic`、`shutdown_request`、`rt_pid`、`config`、`command`、`status`、`scan`、`log` |

子结构要点：

- **`lc402_config_t`**：从站身份、Rx/Tx PDO 索引与条目、周期、`use_dc`、`dc_assign_activate`、`op_mode` 等。界面写入，周期在 `seq` 变化且 magic 匹配时应用。
- **`lc402_command_t`**：心跳、`goal` / 各类 `*_seq`、目标位置/速度/转矩、轮廓速度、点动 `jog`、halt、PP 触发等。
- **`lc402_status_t`**：周期、状态字/控制字、CiA 状态、实际值、总线标志、`mode_via_sdo`、`detail` 等。
- **`lc402_scan_t`**：从站列表 + 所选从站的 PDO 组（注释写明来自电机 SDO/IgH 读到的同步管理器，**不是 ESI 文件**）。
- **`lc402_log_t`**：48 槽环形缓冲，`LC402_LOG_TEXT` 180 字节。头文件注明：**单写者为实时进程（含 `--scan`），GUI 只读**。

无锁读写：`lc402_seq_store` / `lc402_seq_load`（序号锁：奇数表示写入中，最多尝试 8 次）。  
存活检测：`lc402_rt_is_running(pid)` 结合 `kill(pid,0)` 与 `/proc/<pid>/comm` 是否以 `lc402_rt` 开头，避免 pid 复用误判。

## 4. CiA 402 状态机（与总线无关）

实现：`include/cia402.h`、`src/cia402.c`，测试：`src/cia402_test.c`。

- 状态字掩码 `0x006F`；bit 5 在部分状态为无关位。
- **一次调用只推进一条转移命令**；控制字由当前状态 + 目标 + `elapsed_ms` 决定。
- 故障复位：`cia402_request_fault_reset` → 约 10 ms 输出 `0x0080`，再约 10 ms 输出 `0x0000`。
- **`elapsed_ms == 0` 不推进故障复位计时**（头文件与实现明确写出；旧文档“按 1 ms 计”错误）。
- 快速停止目标在尚未使能的状态只发断开电压类命令，不为停机而先使能。

界面按钮只改共享内存中的 **goal**（及故障复位序号等），**不直接写控制字**；控制字由周期进程内状态机计算后写入 PDO `0x6040`。

## 5. 设备描述与 PDO

### 5.1 扫描，而非 ESI

`src/bus_scan.c` / `src/bus_scan.h`：`lc402_scan_bus(shm, position)` 读取从站身份与映射组并发布到 `shm->scan`。  
仓库内无 ESI 解析器；`ethinfo.txt` 仅是人工/脚本捕获的对照笔记。

### 5.2 固定组改写

`include/pdo_parse.h`、`src/pdo_parse.c`：

- 解析固定组原始字节（雷赛 LC10E 上 `0x17xx` / `0x1Bxx` 并非标准 uint32 映射字）。
- `lc402_program_pdo_index()`：只读组 `0x1700–0x17FF` / `0x1B00–0x1BFF` 的条目在 PREOP 写入可变对象 **`0x1600` / `0x1A00`**；其它索引不变。

对象能力位与模式所需映射见 `include/lc402_objects.h`（PP=1、CSP=8、CSV=9、CST=10；CSP/CSV/CST 需要 DC）。

## 6. 周期路径（`src/rt_main.c`）

### 6.1 启动与调度

1. `open_shm` → `claim_rt`（CAS 写入 `rt_pid`；已有存活周期进程则退出）。
2. `mlockall(MCL_CURRENT | MCL_FUTURE)` 在 `run_master` **开头**尝试；失败只告警，循环继续。
3. **未配置**时按约 20 ms 空转并刷状态心跳。
4. 收到合法 `config` 后调用 `configure()`；**仅当配置成功**才 `use_fifo(shm, 1)` → `SCHED_FIFO` 优先级 **80**。失败或重配前会退回 `SCHED_OTHER`。  
   （旧文档“进程一启动就 FIFO”不准确。）
5. 睡眠：`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`。若唤醒点已落后，**空出一整拍再对齐**，避免在 FIFO 下空转占满 CPU（overrun 日志）。

### 6.2 `configure()`（非实时路径，持有主站）

概要顺序（细节以源码为准）：

1. `ecrt_request_master(0)` → domain → `ecrt_master_slave_config`（alias 固定为 0，position 为环上站号）。
2. 将所选组改写到可写 PDO 索引后 `ecrt_slave_config_pdos`；SM2 看门狗 **ENABLE**，邮箱与 SM3 看门狗关。
3. 若开 DC：写 `0x1C32:01 = 2`，并 `ecrt_slave_config_dc`。界面默认 AssignActivate 为 **`0x0300`**（是否适用于所有从站未在本仓库做通用性证明）。
4. PP 或（DC 且模式需要 DC）时，PREOP 用 `ecrt_slave_config_sdo8` 写 `0x6060`。
5. 注册 PDO 偏移；创建邮箱 SDO 请求：`0x6081`（轮廓速度），以及在 **未映射 `0x6060`** 时的 `0x6060`/`0x6061` 读写请求（超时参数为 500 ms）。
6. `ecrt_master_activate` → `ecrt_domain_data`。

周期小于 250 µs 的配置会被抬到 1 ms。缺少 `0x6040`/`0x6041` 或条目/字节超限则配置失败。

### 6.3 `cyclic_once()`（快环）

典型顺序：收帧 → 域处理 → 读状态/实际值 → 资格与安全策略 → 状态机 → 写控制字与设定 →（可选）邮箱 SDO 推进 → 排队发送 → 发布 `status`。

运动相关行为（源码已实现）：

- **CSP**：用累加器 `csp_acc` 按周期插补目标位置；点动在使能且总线合格时朝极限方向插补。
- **CSV / CST**：按确认后的目标速度/转矩写出（映射存在时）。
- **PP**：`run_pp` 拉高/拉低控制字 bit 4；等待确认或超时的量级为约 **30 ms / 20 ms**（**不是**旧文档的 500 ms）。轮廓速度走邮箱 `0x6081`。
- 刚进入运行使能时锁存实际位置；`target_seq` 变化前目标位置跟随实际位置。
- 未使能且本拍有效时：目标位置跟实际，速度/转矩写 0。

### 6.4 周期内邮箱 SDO（已知耦合）

当前实现**在 Active 周期路径中仍可能发起/推进邮箱 SDO**：

- 每拍可调用 `update_profile_velocity` 写 `0x6081`；
- 当 `0x6060` 未映射时，在 **Switch on disabled** 等条件下用 SDO 改模式并回读 `0x6061`。

这是现状，说明配置/邮箱与周期路径仍耦合在同一文件、同一主站持有期内。本文档只记录事实，不在此开改代码。

## 7. 故障安全与停机

下列阈值均可在 `cyclic_once` / `send_disable` / `MainWindow::stopCycle` 中直接对上。

| 场景 | 行为 |
| --- | --- |
| 丢帧 / 过程数据不完整 | 有过有效采样时，**200 ms 内**沿用上一拍状态字与实际位置，并保持上一拍控制字语义所需的保持逻辑；`bus_ok` 在“本拍完整”或“保持窗内”为真。超过 200 ms：`goal` 强制断开电压，控制字写 `0x0000`。 |
| 界面心跳 | `command.heartbeat_ms` 相对单调时钟 **> 2 s**，且当前状态为 **Operation Enabled** → 目标改为快速停止。 |
| 故障 | 进入 Fault（及部分路径下的故障反应）时目标降为断开电压；另有对短暂 `0x0608` 且错误码为 0 的约 **50 ms** 过滤，避免误降使能。 |
| 正常停止 | GUI：goal→断开电压，`shutdown_request=1`；子进程则 **最多等 3 s**，再 `SIGTERM`，再等 **1 s**，仍不退则 `SIGKILL`。对非本进程拉起的周期则 `kill(SIGTERM)`，约 3 s 轮询后再 `SIGKILL`。 |
| RT 退出前 | `send_disable`：连续 **5** 拍写控制字 0、目标位跟实际、速度/转矩 0，间隔 1 ms，再释放主站、清除 `rt_pid`、退回普通调度。 |

### 已知缺口与边界（事实，非指标）

1. **心跳快停仅在 Operation Enabled**：中间态（如 Switched on）界面卡死时，不会因同一心跳路径自动快停。
2. **软件停止 ≠ 已停稳**：写出断开电压/快停 PDO 不保证机构静止；崩溃后的安全依赖从站 **SM2 看门狗**（配置中已 ENABLE）以及设备侧看门狗 / STO / 硬件急停。软件路径不能替代后三者。
3. **保持窗内仍在写过程数据**：200 ms 内沿用上一拍控制字，与“过程数据不完整则立即冻结运动设定、只允许受限安全输出”的更严统一规则相比偏松——以本仓库现状为准。

## 8. 显示 / 应用职责在本仓库的落点

本仓库尚未按四层拆进程库，但职责可以对照源码阅读：

- **显示**：`MainWindow` 中的状态标签、按钮、PDO 表、日志窗；约 50 ms 只读快照。
- **应用（仍压在窗口内）**：扫描选站与选组、`startCycle` / `stopCycle` / `adoptCommand`、点动与 PP 触发、参数确认、写 `lc402.log`。这些与控件同文件，是已知耦合。
- **内核**：`cia402.*` + `cyclic_once` 的资格、降级、提交。
- **硬件**：`configure` / 周期收发 / `bus_scan` 中的 `ecrt_*`。

依赖应保持单向：显示 → 应用意图 → 内核准入 → 硬件。当前 GUI 既持有 `QProcess` 又写 command，RT 文件同时含配置与周期，是实验工程的折中，不是范本。

## 9. 源码文件地图

| 路径 | 说明 |
| --- | --- |
| `CMakeLists.txt` | 工程与目标定义；Qt 前缀路径硬编码 |
| `ethinfo.txt` | 2026-11-09 实验室 PDO/身份捕获 |
| `include/lc402_ipc.h` | SHM 布局、序号锁、日志、rt 存活 |
| `include/cia402.h` / `src/cia402.c` | CiA 402 FSM |
| `include/lc402_objects.h` | 模式与映射位 |
| `include/pdo_parse.h` / `src/pdo_parse.c` | 固定组解析与可编程索引 |
| `src/bus_scan.c` | 在线扫描 |
| `src/rt_main.c` | 配置、周期、停机、`--scan` 入口 |
| `src/MainWindow.*` / `src/main_gui.cpp` | Qt 界面 |
| `src/cia402_test.c` / `src/pdo_parse_test.c` | 测试 |

## 10. 构建说明（确认自 CMake）

```text
cmake_minimum_required(VERSION 3.21)
project(lc402_igh LANGUAGES C CXX)   # C11, C++17
```

- `lc402_rt` 链接：`cia402`、`ethercat`、`rt`、`pthread`
- `lc402_gui` 链接：`Qt6::Widgets`、`cia402`
- `ecrt.h`：`find_path` 于 `/usr/include`、`/usr/local/include`；找不到则 FATAL 提示安装 `libethercat-dev`

未在树内提供发行版打包或交叉编译脚本；目标机 Qt 路径与 IgH 版本需自行对齐。

## 11. 可复用经验与痛点（分析，非重构承诺）

**可复用**

1. **GUI / RT 分进程**：界面卡顿或退出不与周期同命运（相对单进程方案）；SHM + 序号锁足够简单。
2. **总线无关 FSM**：`cia402` 可单测，周期只供给状态字与时间。
3. **扫描代替 ESI**：适配厂家固定组/魔改映射时，以电机现场字典为准。
4. **主站独占显式化**：`rt_pid` + 扫描拒绝，避免双开主站。
5. **SM2 看门狗 ENABLE**：软件崩溃时的设备侧兜底方向正确。

**痛点 / 耦合**

1. `MainWindow` 兼任显示与应用编排（启停进程、写命令、日志）。
2. `rt_main.c` 同时含 PREOP 配置、Active 周期与邮箱 SDO。
3. 心跳快停覆盖面窄；丢帧保持窗仍写出运动相关 PDO。
4. 跨平台有限：强依赖 Linux IgH、POSIX SHM、`/proc`、可选 `SCHED_FIFO`。

## 12. 未核实与开放项

下列内容**没有**在本仓库用测量数据证明，文档不编造数字：

- 给定 IgH 版本 + 网卡上的周期有界性、抖动、IRQ 占用；
- 序号锁在重负载下的失败率；
- 从站 SM 看门狗实际超时时间；
- AssignActivate `0x0300` 对其它伺服的普适性；
- 生产环境长期运行的故障注入结果。

## 13. 对统一架构的提示（讨论笔记，非本仓实现）

以下**不是**本仓库已有模块名或目录：

- 执行进程只链周期收发库；配置/扫描计划由应用侧编译，真正的 `ecrt_*` 仅在持有主站的执行进程、于 Prepared / 停机重建阶段落地；
- Active 期避免通用邮箱 SDO，模式/轮廓变更走 PDO 或重建；
- 资格失效后冻结运动设定，不能把“已写出 PDO”当成“已停稳”。

本实验工程是上述边界的**对照样本**（含正反例），落地需另立统一仓库与接口，而不是改写本文档所能覆盖的范围。

## 14. 旧文档勘误摘要

根目录旧稿曾错误或过时地声称（现已纠正，勿再传播）：

| 旧说 | 现行源码 |
| --- | --- |
| ESI / `esi_parser.cpp` | 无；改为 `bus_scan` |
| magic `0x3143324C` | `0x3343324C` |
| 未描述 `rt_pid` / scan / log | 均在 `lc402_ipc.h` |
| 激活时总是 SDO `0x6060=8` | 按模式/DC 条件写；运行中还可能邮箱改模式 |
| PP 超时 500 ms | `run_pp` 约 30/20 ms |
| 停止 1.5 s 后 kill | 子进程 3 s → SIGTERM → 1 s → SIGKILL |
| 启动即 SCHED_FIFO | 配置成功后才提升 |
| `elapsed_ms==0` 按 1 ms | 不推进故障复位计时 |
