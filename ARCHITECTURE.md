# LC402 / IgH 软件架构

> 本文记录较早的桌面版本设计。`embedded-k1a` 嵌入式分支（从站扫描 PDO、触控界面、CSP 位置规划、共享内存 magic `0x3443324C`）请以仓库根目录的《嵌入式版本架构与算法说明.md》为准。下文仍提到 `esi_parser.cpp` 和由 ESI 驱动的 PDO，那已不是当前实现。

本程序用 IgH EtherCAT 主站驱动一台 CiA 402 伺服（默认 ESI 为雷赛 LC10E）。界面和周期循环分成两个进程，中间用一块 POSIX 共享内存交换配置、指令和状态。CiA 402 状态机是不依赖 EtherCAT 的纯逻辑，由周期进程每个总线周期调用一次。

## 进程划分

| 程序 | 源文件 | 职责 |
| --- | --- | --- |
| `libcia402.a` | `include/cia402.h`、`src/cia402.c` | 由状态字解码状态，按目标生成一拍控制字 |
| `cia402_test` | `src/cia402_test.c` | 状态字解码、控制字和故障复位时序的单元测试 |
| `lc402_gui` | `src/main_gui.cpp`、`src/MainWindow.cpp`、`src/esi_parser.cpp` | 解析 ESI，选择 PDO，启动周期进程，下发目标并显示反馈 |
| `lc402_rt` | `src/rt_main.c` | 请求 IgH 主站、映射 PDO、跑周期循环、调用状态机 |

`lc402_gui` 用 `QProcess` 启动同目录下的 `lc402_rt`。界面退出或点停止时，先把目标改成「断开电压」，再把共享内存里的 `shutdown_request` 置 1。周期进程收到该标志或 `SIGINT` / `SIGTERM` 后调用 `ecrt_release_master()` 退出。1.5 秒内没有退出时，界面再 `kill` 子进程。

```mermaid
flowchart LR
  ESI["LC10E V1.04.xml"] --> GUI["lc402_gui"]
  GUI -->|"config / command"| SHM["POSIX shm\n/lc402_igh_lc10e"]
  SHM -->|"status"| GUI
  GUI -->|QProcess| RT["lc402_rt\nSCHED_FIFO 80"]
  RT --> SHM
  RT --> FSM["libcia402"]
  RT -->|"PDO 0x6040 / 0x6041 ..."| IGH["IgH 主站 0"]
  IGH --> DRV["CiA402 从站"]
```

周期进程启动后执行 `mlockall(MCL_CURRENT | MCL_FUTURE)`，并把自己设成 `SCHED_FIFO`、优先级 80。加锁或提权失败只打印到标准错误，循环仍继续。未配置主站时按 20 ms 空转并刷新状态心跳；配置成功后按 ESI 下发的周期睡眠。

## CiA 402 状态机

实现在 `cia402_controlword()`。函数只看当前状态和目标，返回本拍要写进 `0x6040` 的控制字。驱动器自己走一步，下一拍用新的 `0x6041` 再算。一次调用只发一条转移命令。

### 状态字解码

`cia402_state_from_statusword()` 取掩码 `0x006F`（bit 0、1、2、3、5、6）。bit 4 不参与状态判断。bit 5 在「未就绪」「伺服无故障」「故障反应」「故障」里是无关位，比较前会清掉。

| 掩码后的值 | 状态 |
| --- | --- |
| `0x0000`，bit 5 可为 0 或 1 | 未就绪 `Not ready to switch on` |
| `0x0040`，bit 5 可为 0 或 1 | 伺服无故障 `Switch on disabled` |
| `0x0021` | 准备接通 `Ready to switch on` |
| `0x0023` | 伺服已接通 `Switched on` |
| `0x0027` | 运行使能 `Operation enabled` |
| `0x0007` | 快速停止 `Quick stop active` |
| `0x000F`，bit 5 可为 0 或 1 | 故障反应 `Fault reaction active` |
| `0x0008`，bit 5 可为 0 或 1 | 故障 `Fault` |
| 其余 | 未知 |

对得上的例子：`0x0627` 仍是运行使能（bit 10 目标到达、bit 9 远程），`0x0650` 仍是伺服无故障。

### 目标与控制字

界面按钮只写目标，不直接写控制字。目标枚举：

| 目标 | 界面 | 到达条件 |
| --- | --- | --- |
| `CIA402_GOAL_SWITCH_ON_DISABLED` | 断开电压 | 伺服无故障，或尚未就绪 |
| `CIA402_GOAL_READY` | 准备接通 | 准备接通 |
| `CIA402_GOAL_SWITCHED_ON` | 伺服接通 | 伺服已接通 |
| `CIA402_GOAL_OPERATION` | 运行使能 | 运行使能 |
| `CIA402_GOAL_QUICK_STOP` | 快速停止 | 快速停止，或已经回到伺服无故障 |

基础命令与标准一致：断开电压 `0x0000`，快速停止 `0x0002`，Shutdown `0x0006`，Switch on `0x0007`，Enable operation `0x000F`。

按当前状态选择的命令：

| 当前状态 | 目标 | 控制字 | 对应转移 |
| --- | --- | --- | --- |
| 伺服无故障 | 准备接通 / 伺服接通 / 运行使能 | `0x0006` | 2，Shutdown |
| 伺服无故障 | 断开电压 / 快速停止 | `0x0000` | 保持断开电压 |
| 准备接通 | 伺服接通 / 运行使能 | `0x0007` | 3，Switch on |
| 准备接通 | 准备接通 | `0x0006` | 保持 |
| 准备接通 | 断开电压 / 快速停止 | `0x0000` | 7 |
| 伺服已接通 | 运行使能 | `0x000F` | 4，Enable operation |
| 伺服已接通 | 伺服已接通 | `0x0007` | 保持 |
| 伺服已接通 | 准备接通 | `0x0006` | 6 |
| 伺服已接通 | 断开电压 / 快速停止 | `0x0000` | 10。停机不先使能 |
| 运行使能 | 运行使能 | `0x000F`，可加 bit 4/5/8 | 保持使能 |
| 运行使能 | 伺服已接通 | `0x0007` | 5 |
| 运行使能 | 准备接通 | `0x0006` | 8 |
| 运行使能 | 断开电压 | `0x0000` | 9 |
| 运行使能 | 快速停止 | `0x0002` | 11 |
| 快速停止 | 运行使能 | `0x000F` | 16，重新使能 |
| 快速停止 | 快速停止 | `0x0002` | 保持 |
| 快速停止 | 其余目标 | `0x0000` | 12，再按目标往上爬，中途不使能 |
| 未就绪 / 故障 / 故障反应 / 未知 | 任意 | `0x0000` | 等待驱动器自己离开该状态 |

快速停止这条目标在「尚未使能」的状态里只发 `0x0000`，不会为了停机而先发使能。

运行使能且目标仍是运行使能时，控制字还会带上运动位：

- bit 4 `pp_new_setpoint`：PP 新设定点
- bit 5 `pp_change_immediately`：立即更换设定点
- bit 8 `halt`：暂停

三个位都置位时控制字为 `0x013F`。

### 故障复位

`cia402_request_fault_reset()` 把 `fault_reset_phase` 设为 1。之后的 `cia402_controlword()` 不再走上表，先输出 `0x0080`（bit 7 为 1）约 10 ms，再输出 `0x0000` 约 10 ms，然后回到空闲。bit 7 必须先拉高再拉低，下一次复位才能再次产生上升沿。复位期间 `elapsed_ms` 为 0 时按 1 ms 计。

### 周期进程里的附加策略

状态机本身不看总线。`cyclic_once()` 在调用它之前先处理这些情况：

- 工作计数器完整、从站 AL 为 `0x08`（OP）且 online，才算本拍帧有效。
- 丢帧时域镜像可能是 0。有过有效采样后，200 ms 内继续用上一拍状态字和实际位置，控制字也保持上一拍，避免把丢帧当成状态字 `0x0000` 再写出断开电压。
- 超过 200 ms 仍无有效帧时，目标强制为断开电压，控制字写 `0x0000`。
- 从非故障进入故障时，目标降为断开电压。
- 界面心跳（`CLOCK_MONOTONIC` 毫秒）超过 2 秒，且当前已是运行使能，目标改为快速停止。
- 目标未到达且不在故障复位中，同一状态持续超过 2 秒，状态里的 `timed_out` 置位。这一拍的控制字算法不变。
- 刚进入运行使能时锁存实际位置。`target_seq` 没变之前，目标位置 PDO 跟着实际位置走。界面改位置或点动使 `target_seq` 加一后，才把 `0x607A` 写成新目标。
- 未使能且本拍帧有效时，目标位置写成实际位置，目标速度和目标转矩写 0。
- PP 模式（mode = 1）且已使能时，`pp_trigger_seq` 变化就把控制字 bit 4 拉高。状态字 bit 12（设定点确认）变 1，或等待超过 500 ms，再把 bit 4 拉低。

运动对象与模式：

| 索引 | 方向 | 含义 |
| --- | --- | --- |
| `0x6040` | Rx | 控制字，映射里必须有 |
| `0x6041` | Tx | 状态字，映射里必须有 |
| `0x6060` | Rx | 运行模式。激活前还会用 SDO 写成 8（CSP） |
| `0x6061` | Tx | 模式显示 |
| `0x607A` | Rx | 目标位置 |
| `0x60FF` | Rx | 目标速度 |
| `0x6071` | Rx | 目标转矩 |
| `0x6064` | Tx | 实际位置 |
| `0x606C` | Tx | 实际速度 |
| `0x6077` | Tx | 实际转矩 |
| `0x603F` | Tx | 错误码 |

界面可选模式：CSP 8、CSV 9、CST 10、PP 1。`0x6060` 在 PDO 里时，每拍按指令里的模式重写。

## IgH 主站调用

头文件来自 `/usr/src/ethercat-dkms-1.6.9/include/ecrt.h`，`lc402_rt` 链接 `ethercat`、`rt`、`pthread`。只用主站 0、一个从站、一个过程数据域。

### 配置

界面把一份 `lc402_config_t` 写入共享内存。`config.seq` 相对上次应用的序号发生变化，并且 `config.magic == 0x3143324C` 时，周期进程先 `ecrt_release_master()`，再执行 `configure()`：

1. `ecrt_request_master(0)`
2. `ecrt_master_create_domain()`
3. `ecrt_master_slave_config(master, alias, position, vendor_id, product_code)`
4. 用配置里的 Rx/Tx 条目填 `ec_pdo_entry_info_t`，两条 PDO 分别用 `rx_pdo_index`、`tx_pdo_index`
5. 同步管理器：
   - SM0 输出、无 PDO、看门狗关（邮箱）
   - SM1 输入、无 PDO、看门狗关（邮箱）
   - SM2 输出、挂 1 条 RxPDO、看门狗开
   - SM3 输入、挂 1 条 TxPDO、看门狗关
   - 以 `index = 0xff` 结束
6. `ecrt_slave_config_pdos(sc, EC_END, syncs)`
7. `ecrt_slave_config_sdo8(sc, 0x6060, 0, 8)`，上电默认 CSP
8. 每个条目 `ecrt_slave_config_reg_pdo_entry()`，记下域内字节偏移
9. 勾选 DC 且 `dc_assign_activate != 0` 时，`ecrt_slave_config_dc(sc, assign, period_ns, shift_ns, 0, 0)`。Sync1 周期和移相为 0
10. `ecrt_master_activate()`，再用 `ecrt_domain_data()` 取得过程数据指针

周期小于 250 µs 时按 1 ms 跑。Rx 或 Tx 为空、条目超过 24、或映射里没有 `0x6040` / `0x6041`，配置失败并释放主站。失败原因写进 `status.detail`。

ESI 由 `EsiParser` 读 XML。设备身份、`0x1C12` / `0x1C13` 上电分配、对象字典默认映射和 DC `AssignActivate` 都从文件来。界面可以选择 ESI 里的 PDO 条目，或对象字典上的默认映射。

### 周期

睡眠用 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`，每拍把唤醒点加上 `period_ns`。醒来后的调用顺序：

1. `ecrt_master_application_time(master, wakeup_ns)`
2. `ecrt_master_receive()`
3. `ecrt_domain_process()`
4. `ecrt_domain_state()`、`ecrt_master_state()`、`ecrt_slave_config_state()`
5. 用 `EC_READ_*` 读状态字和实际值，调用状态机，用 `EC_WRITE_*` 写控制字、模式和目标值
6. 使能 DC 时：`ecrt_master_sync_reference_clock_to()` 把从站参考时钟对齐到 `CLOCK_MONOTONIC`，再 `ecrt_master_sync_slave_clocks()`
7. `ecrt_domain_queue()`
8. `ecrt_master_send()`
9. 把本拍结果写入 `status` 并发布

读 PDO 时 8 位及以下用 `EC_READ_U8` / `EC_READ_S8`，16 位用 16 位宏，更宽按 32 位读。写操作同样按位宽选择宏。周期里这些 `ecrt_*` 的返回值没有再判断。

### 运动指令怎样进主站

周期运动不走邮箱，也不每拍下发 SDO。界面给出的模式、目标位置、目标速度、目标转矩和控制字，都写进过程数据域，由一条逻辑读/写（LRW）数据报带上总线。`0x6060 = 8` 的 SDO 只在激活主站时下载一次，用来给从站一个上电默认模式；之后模式若映射在 PDO 里，每拍由 `0x6060` 覆盖。

`lc402_rt` 链的是用户态 `libethercat`。它打开 `/dev/EtherCAT0`，配置和收发都通过 `ioctl` 交给内核主站。过程数据本身不经过 `ioctl` 拷贝：`ecrt_master_activate()` 成功后，库用 `mmap` 把内核里的域内存映射进本进程，`ecrt_domain_data()` 只返回这个映射里的指针。`EC_WRITE_*` 写的就是内核数据报的负载页。

激活时内核做三件事（`ec_ioctl_activate`）：

1. `vmalloc` 一块过程数据，大小是全部域的字节数之和。
2. 把这块内存设成域的外部过程数据。本程序同时有 Rx 和 Tx，域因此编成一条 LRW 数据报，数据报的 `data` 指向这块内存。
3. 调用内核的 `ecrt_master_activate()`，算出逻辑地址和期望工作计数器，并把 PDO 映射下到从站。

用户态库接着 `mmap(fd, PROT_READ|PROT_WRITE, MAP_SHARED)`，再按每个域的偏移把 `ecrt_domain_data()` 指到同一块页上。所以周期进程里的 `rt->pd` 和内核数据报负载是同一片内存。

一拍里和运动有关的内存布局由 `ecrt_slave_config_reg_pdo_entry()` 的返回偏移决定。`write_pdo()` / `read_pdo()` 用这个偏移加上位宽选宏：

| 对象 | 何时写入 `rt->pd` | 内容 |
| --- | --- | --- |
| `0x6040` 控制字 | 每拍都写 | 状态机给出的控制字；丢帧但总线仍算有效时沿用上一拍 |
| `0x6060` 模式 | 映射存在时每拍写 | `command.mode`（8/9/10/1） |
| `0x607A` 目标位置 | 已使能且总线有效 | `held_position`。刚使能时等于实际位置，`target_seq` 变化后才换成界面目标 |
| `0x60FF` 目标速度 | 同上 | `command.target_velocity` |
| `0x6071` 目标转矩 | 同上 | `command.target_torque` |
| 后三个对象 | 未使能但本拍帧有效 | 目标位置写成实际位置，速度和转矩写 0 |

PP 的新设定点不是单独一帧。它是控制字 bit 4，和 `0x607A` 在同一拍 PDO 里一起发出。

收发顺序固定，不能对调。`ecrt_master_receive()` 把返回帧里的 LRW 负载拷回同一块域内存，输入区和输出区都会被覆盖。所以先读 `0x6041`、`0x6064` 等，再写本拍的控制字和目标值，最后排队并发送。先写再收会把刚写的目标值盖掉。

```mermaid
sequenceDiagram
  participant GUI as lc402_gui
  participant SHM as 共享内存 command
  participant RT as lc402_rt
  participant PD as 域内存 rt->pd
  participant K as 内核主站 /dev/EtherCAT0
  participant NIC as 网卡

  GUI->>SHM: 目标位置、模式、goal_seq
  RT->>SHM: lc402_seq_load
  RT->>RT: cia402_controlword
  RT->>K: ioctl RECEIVE
  K->>PD: 拷回上一拍 LRW 负载
  RT->>PD: EC_READ 状态字、实际位置
  RT->>PD: EC_WRITE 控制字、模式、目标值
  RT->>K: ioctl DOMAIN_QUEUE
  RT->>K: ioctl SEND
  K->>NIC: 把数据报打进以太网帧
  NIC-->>K: 从站改写输入区后送回
```

`ecrt_master_send()` 在内核里把已排队的数据报装进以太网帧：数据报头、`memcpy` 负载、工作计数器清零，再 `ec_device_send()` 交给网卡。负载就是上面那块域内存，因此本拍写入的控制字和目标值会原样出现在 LRW 数据里。返回帧由 `ecrt_master_receive()` 收上来；LRW 不是纯写命令，内核会把返回负载拷回 `datagram->data`，也就是同一块 `rt->pd`。`ecrt_domain_process()` 只根据工作计数器判断这拍交换是否完整，不再搬一次 PDO 字节。

DC 的两步不携带运动量。`ecrt_master_sync_reference_clock_to()` 和 `ecrt_master_sync_slave_clocks()` 各往主站队列里放一条时钟数据报，跟在同一拍的 `ecrt_master_send()` 里和 PDO 帧一起出去，用来对齐 SYNC0。应用时间在循环开头用 `ecrt_master_application_time()` 设成这一拍的唤醒时刻。

### `ecrt.h` 中实际用到的接口

下面每条都出现在 `src/rt_main.c`。头文件是 IgH 1.6.9 的 `ecrt.h`。用户态库把多数调用转成对 `/dev/EtherCAT0` 的 `ioctl`；`ecrt_domain_data()` 和 `EC_READ_*` / `EC_WRITE_*` 只碰已经映射好的内存。

配置阶段，主站还没激活，这些调用不能放在实时循环里：

| 接口 | 作用 |
| --- | --- |
| `ecrt_request_master(0)` | 用户态里等于 `ecrt_open_master(0)` 再 `ecrt_master_reserve()`。打开 `/dev/EtherCAT0` 并独占主站 0。失败返回 `NULL`，通常是已有程序占着主站。 |
| `ecrt_master_create_domain()` | 建一个过程数据域。之后注册的 PDO 条目都进这个域，收发时合成数据报。激活前调用，会分配内存。 |
| `ecrt_master_slave_config(master, alias, position, vendor, product)` | 按别名和站号建立从站配置。本程序 `alias` 来自配置，界面启动时站号来自界面上的位置。别名为 0 时，`position` 就是环上位置。厂商号或产品号和网上从站不一致时，主站拒绝配置这台从站。 |
| `ecrt_slave_config_pdos(sc, EC_END, syncs)` | 一次写完同步管理器、PDO 分配和 PDO 映射。`EC_END` 表示一直处理到 `index == 0xff` 的结束项。成功返回 0。映射内容来自界面选中的 ESI 条目，不在运行中改。 |
| `ecrt_slave_config_sdo8(sc, 0x6060, 0, 8)` | 把一条 8 位 SDO 配置存进从站配置。主站每次把从站配进 PREOP/SAFEOP 时下载它，激活时会下一次，从站掉电重连后也会再下。这里固定写成 CSP（8）。PDO 分配对象 `0x1C12`/`0x1C13` 不用这个函数写，它们由上面的 `ecrt_slave_config_pdos()` 负责。 |
| `ecrt_slave_config_reg_pdo_entry(sc, index, subindex, domain, &bit)` | 在已分配的 PDO 里查找该条目，把它所在的同步管理器挂到域上，并返回该条目在域内存中的字节偏移。条目必须按字节对齐，否则传了 `bit_position` 仍会失败。本程序把偏移存进 `rt->off[]`，运动量后来就写在这些偏移上。激活前调用。 |
| `ecrt_slave_config_dc(sc, assign, sync0_cycle, sync0_shift, 0, 0)` | 设置 DC 的 AssignActivate、SYNC0 周期和移相。AssignActivate 来自 ESI。SYNC0 周期等于总线周期，移相来自界面。SYNC1 的周期和移相都传 0；头文件写明 `sync1_shift` 会被忽略。不调用则从站不做 DC。 |
| `ecrt_master_activate()` | 配置结束。内核分配域和数据报，计算 FMMU 逻辑地址，并开始把配置应用到网络。返回之后，收发改由本进程负责，主站自己的空闲线程不再代发应用数据。这个函数会分配内存，放在实时循环外面。用户态实现接着 `mmap` 过程数据，并用 `EC_IOCTL_DOMAIN_OFFSET` 填好每个域的指针。 |
| `ecrt_domain_data(domain)` | 返回域的过程数据首地址。用户态必须在激活之后调用。本进程里它就是 `mmap` 得到的那块内存加域偏移，类型是 `uint8_t *`。 |
| `ecrt_release_master()` | 释放主站。若已经激活，内部会先反激活，从站配置、域和过程数据指针全部失效。退出、以及应用一份新配置之前都会调用。不能放在实时路径里。 |

随配置一起填写、由 `ecrt_slave_config_pdos()` 消费的类型和常量：

| 符号 | 作用 |
| --- | --- |
| `ec_pdo_entry_info_t` | 一个映射条目：索引、子索引、位长。 |
| `ec_pdo_info_t` | 一条 PDO：索引、条目数、条目数组。 |
| `ec_sync_info_t` | 一个同步管理器：编号、方向、挂接的 PDO、看门狗。 |
| `EC_DIR_OUTPUT` | 主站写出。SM0、SM2 使用。运动指令在 SM2。 |
| `EC_DIR_INPUT` | 主站读入。SM1、SM3 使用。状态字在 SM3。 |
| `EC_WD_ENABLE` | 打开该同步管理器的看门狗。只加在 SM2，过程数据输出中断后从站能自己退出运行。 |
| `EC_WD_DISABLE` | 关闭看门狗。邮箱 SM0/SM1 和输入 SM3 使用。 |
| `EC_END` | 传给 `ecrt_slave_config_pdos()` 的个数，表示以 `0xff` 结尾，不靠调用者再数一遍。 |

每个总线周期调用的接口：

| 接口 | 作用 |
| --- | --- |
| `ecrt_master_application_time(master, app_time)` | 把应用时间告诉主站，单位是纳秒。主站不自己累加，所以每拍都要给。这个时间决定从站 SYNC0/SYNC1 的相位，也参与系统时间偏移和 DC 参考时钟同步。头文件要求放在循环里固定的位置；本程序放在睡眠醒来之后、收帧之前，传入值是这一拍的绝对唤醒时刻。 |
| `ecrt_master_receive()` | 从网卡取回帧，按数据报索引匹配，把读到的负载拷进数据报内存。LRW 会拷回，因此域内存里的状态字和实际值在这一刻更新。已超时仍未返回的数据报被标成超时并移出队列。激活之后由实时程序每拍调用。 |
| `ecrt_domain_process()` | 汇总这个域各数据报的工作计数器，供随后的 `ecrt_domain_state()` 使用。必须在 `ecrt_master_receive()` 之后。它不负责把运动字节从帧里拆出来，那一步已经在接收时完成。 |
| `ecrt_domain_state(domain, &state)` | 读出域状态。`working_counter` 是上一拍的工作计数器，`wc_state` 为 `EC_WC_ZERO`、`EC_WC_INCOMPLETE` 或 `EC_WC_COMPLETE`。本程序用 `EC_WC_COMPLETE` 作为「本拍帧有效」的条件之一。 |
| `ecrt_master_state(master, &state)` | 读主站总状态：`slaves_responding`、全体从站 AL 状态位、`link_up`。界面上的链路和响应从站数来自这里。 |
| `ecrt_slave_config_state(sc, &state)` | 读这一份从站配置对应的状态：`online`、`operational`、`al_state`。`al_state` 按位编码，OP 是 `0x08`。主站状态机会晚几拍才刷新它。过程数据是否交换完整仍以 `ecrt_domain_state()` 为准。 |
| `ecrt_master_sync_reference_clock_to(master, time)` | 排队一条数据报，把 DC 参考时钟对齐到传入的时间。本程序传入调用时刻的 `CLOCK_MONOTONIC` 纳秒，只在勾选 DC 时调用。没有参考时钟时内核返回 `-ENXIO`。 |
| `ecrt_master_sync_slave_clocks(master)` | 再排队一条数据报，把各从站时钟对齐到参考时钟。同样只在 DC 打开时调用，并且要在 `ecrt_master_send()` 之前，这样才会进本拍的帧。 |
| `ecrt_domain_queue()` | 把本域的数据报放进主站发送队列，标记给下一次 `ecrt_master_send()`。不调用就不会发 PDO。排队前域内存里必须已经写好本拍控制字和目标值。 |
| `ecrt_master_send()` | 把队列中的数据报装进以太网帧并交给网卡。激活之后每拍由本进程调用。同一拍里主站状态机产生的非应用数据报也会被插进这次发送。 |

读写域内存的宏。它们只做小端访问，不进内核：

| 宏 | 本程序里的用途 |
| --- | --- |
| `EC_READ_U8` / `EC_READ_S8` | 位长不超过 8 的对象。模式显示 `0x6061` 按有符号读。 |
| `EC_READ_U16` / `EC_READ_S16` | 状态字 `0x6041`、错误码 `0x603F` 按无符号；转矩 `0x6077` 按有符号。 |
| `EC_READ_U32` / `EC_READ_S32` | 实际位置 `0x6064`、实际速度 `0x606C` 按有符号 32 位。 |
| `EC_WRITE_U8` / `EC_WRITE_S8` | 模式 `0x6060` 按有符号 8 位写。`EC_WRITE_S8` 就是 `EC_WRITE_U8`。 |
| `EC_WRITE_U16` / `EC_WRITE_S16` | 控制字 `0x6040` 按无符号 16 位；目标转矩 `0x6071` 按有符号。 |
| `EC_WRITE_U32` / `EC_WRITE_S32` | 目标位置 `0x607A`、目标速度 `0x60FF` 按有符号 32 位。`EC_WRITE_S32` 就是 `EC_WRITE_U32`，写入前转成小端。 |

16 位和 32 位宏在小端机器上不交换字节，和 EtherCAT 线上的小端一致。位长大于 16 时本程序一律按 32 位读写。

配合这些调用读回来的状态字段：

| 字段 | 含义 |
| --- | --- |
| `ec_domain_state_t.wc_state` | `EC_WC_COMPLETE` 表示注册过的过程数据全部交换到。 |
| `ec_master_state_t.link_up` | 至少一条以太网链路是 UP。 |
| `ec_master_state_t.slaves_responding` | 当前有响应的从站数。 |
| `ec_slave_config_state_t.online` | 这份配置对应的从站在线上。 |
| `ec_slave_config_state_t.al_state` | 1 INIT，2 PREOP，4 SAFEOP，8 OP。运动 PDO 在 OP 才按配置交换。 |

## 跨进程通信

两个进程映射同一块 POSIX 共享内存，名字是 `/lc402_igh_lc10e`（即 `/dev/shm/lc402_igh_lc10e`）。权限 `0666`。任一方都可以 `shm_open(O_CREAT)`；长度不足 `sizeof(lc402_shm_t)` 时 `ftruncate` 后再 `mmap(MAP_SHARED)`。界面在首次启动周期时创建；若顶层 `magic` 还不是 `0x3143324C`，界面会把整块清零并写上 magic。

```c
typedef struct {
    uint32_t magic;
    uint32_t shutdown_request; /* 界面原子写，周期进程原子读 */
    lc402_config_t config;     /* 界面写，周期进程读 */
    lc402_command_t command;   /* 界面写，周期进程读 */
    lc402_status_t status;     /* 周期进程写，界面读 */
} lc402_shm_t;
```

没有互斥锁。`config`、`command`、`status` 各用自己开头的 `seq` 做序号锁，读多写一。约定每个区域只有一个写者。

写（`lc402_seq_store`）：

1. 读出当前 `seq`
2. 把它写成 `seq + 1`（奇数表示正在写）
3. release 栅栏
4. `memcpy` 序号之后的负载
5. release 栅栏
6. 把 `seq` 写成 `seq + 2`（偶数表示稳定），用 release 存储

读（`lc402_seq_load`）最多试 8 次：

1. acquire 读 `seq`
2. 奇数则重试
3. 整结构 `memcpy` 到本地副本
4. acquire 栅栏后再读一次 `seq`
5. 两次序号相等且为偶数则成功

8 次都撞上写者时返回 0。界面轮询失败就跳过这一拍显示；周期进程读指令失败时使用本拍清零后的局部 `cmd`（目标序号为 0，不会被当成新边沿）。

`shutdown_request` 不在序号锁里。界面用 `__ATOMIC_RELEASE` 存储，周期进程用 `__ATOMIC_ACQUIRE` 读取。

### 指令里的序号边沿

`lc402_command_t` 里除了整包 `seq`，还有四个业务序号。周期进程只在序号变化时动作，避免界面每 50 ms 重发同一条命令：

| 字段 | 谁递增 | 周期进程做什么 |
| --- | --- | --- |
| `goal` + `goal_seq` | 状态按钮、停止 | 总线有效时更新 `fsm.goal` |
| `fault_reset_seq` | 故障复位 | `cia402_request_fault_reset()` |
| `target_seq` | 改目标位置、点动、PP 触发 | 解除位置保持，采用新的 `target_position` |
| `pp_trigger_seq` | PP 触发定位 | 已使能且模式为 1 时拉高控制字 bit 4 |
| `heartbeat_ms` | 每次 `publishCommand` | 超过 2 秒未更新则快速停止 |

界面定时器 50 ms 一次 `poll()`。周期进程还在跑时，这次轮询会再次 `publishCommand(false)`，从而刷新心跳，但不增加 `target_seq`。然后 `lc402_seq_load` 读状态，刷新状态名、链路、AL、工作计数器、控制字、状态字、位置速度转矩和 `detail` 文本。

配置也走同一套序号锁。`startCycle()` 填厂商号、产品号、站号、周期、DC、Rx/Tx 条目后 `lc402_seq_store`。周期进程用 `cfg.seq != applied` 识别新配置，应用成功后把 `status.config_applied` 设成该序号。

### 一次启动的顺序

1. 界面解析 ESI，用户选定设备和 PDO。
2. `startCycle()` 创建共享内存，写入 `config`，清掉 `shutdown_request`，写一拍当前 `command`。
3. `QProcess` 启动 `lc402_rt`。
4. 周期进程映射同一块内存，看到新的 `config.seq` 后按上面的步骤激活主站。
5. 进入绝对时间循环：收帧、跑状态机、写 PDO、发帧、发布 `status`。
6. 界面每 50 ms 读 `status`，用户按钮只改 `command` 里的目标和序号。
7. 停止时先写断开电压目标，再置 `shutdown_request`。周期进程退回 PREOP 之前会 `ecrt_release_master()`，并把 `master_active` 清 0。
