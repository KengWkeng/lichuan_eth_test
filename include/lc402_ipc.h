#ifndef LC402_IPC_H
#define LC402_IPC_H

#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

/* 双进程框架：lc402_gui 写配置和指令，lc402_rt 跑 EtherCAT 周期并回写状态。
   双方映射同一块 POSIX 共享内存，段名为 LC402_SHM_NAME（即 /dev/shm/lc402_igh_lc10e）。
   顶层 magic 必须等于 LC402_SHM_MAGIC，否则任一方会整段清零后重写。
   加入 CSP 位置规划的指令/状态字段后，magic 从 0x3143324C 改为 0x3443324C；
   再加入虚拟手轮字段后改为 0x3543324C（'LC25'）。旧界面与新周期进程
   （或反过来）不能混用，必须两边一起重启。

   子结构 config / command / status / scan 各自用开头的 seq 做序号锁，读多写一，
   不用互斥锁。约定写者：界面写 config、command、shutdown_request；周期进程写
   status、scan、log、rt_pid。日志环是单写者（周期进程及其 --scan 子进程）。 */
#define LC402_SHM_NAME "/lc402_igh_lc10e"
#define LC402_SHM_MAGIC 0x3543324Cu /* 'LC25' little-endian: 布局含规划器与虚拟手轮字段 */
#define LC402_MAX_ENTRIES 24
#define LC402_MAX_SLAVES 32
#define LC402_MAX_GROUPS 24
#define LC402_LOG_CAP 48
#define LC402_LOG_TEXT 180

#define LC402_LOG_RT 1
#define LC402_LOG_GUI 2
#define LC402_LOG_IGH 3
#define LC402_LOG_INFO 0
#define LC402_LOG_WARN 1
#define LC402_LOG_ERR 2

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t index;
    uint8_t subindex;
    uint8_t bit_len;
    char name[40];
} lc402_entry_t;

typedef struct {
    uint16_t index;
    uint8_t n_entries;
    uint8_t assigned;
    char name[48];
    lc402_entry_t entries[LC402_MAX_ENTRIES];
} lc402_pdo_group_t;

typedef struct {
    uint16_t position;
    uint16_t alias;
    uint32_t vendor_id;
    uint32_t product_code;
    uint32_t revision;
    uint32_t serial;
    uint8_t al_state;
    uint8_t error_flag;
    uint8_t present;
    uint8_t reserved;
    char name[64];
} lc402_slave_brief_t;

/* One scan: every slave's identity, plus the PDO mapping groups of `selected`.
   Groups come from the motor (SDO 0x16xx/0x17xx/0x1Axx/0x1Bxx and the sync
   managers IgH read from the slave), not from an ESI file. */
typedef struct {
    uint32_t seq;
    uint32_t magic;
    uint16_t slave_count;
    uint16_t selected;
    uint16_t assigned_rx;
    uint16_t assigned_tx;
    int32_t error;
    uint8_t n_rx;
    uint8_t n_tx;
    uint8_t reserved[2];
    char detail[160];
    lc402_slave_brief_t slaves[LC402_MAX_SLAVES];
    lc402_pdo_group_t rx[LC402_MAX_GROUPS];
    lc402_pdo_group_t tx[LC402_MAX_GROUPS];
} lc402_scan_t;

/* 界面在「启动周期」时写入，周期进程在 config.seq 变化且 magic 匹配时重新配置主站。 */
typedef struct {
    uint32_t seq;
    uint32_t magic;
    uint32_t vendor_id;
    uint32_t product_code;
    uint32_t revision_no;
    uint16_t alias;
    uint16_t position;
    uint16_t rx_pdo_index;
    uint16_t tx_pdo_index;
    uint16_t dc_assign_activate;
    uint32_t period_ns;
    uint32_t dc_sync0_shift_ns;
    uint8_t n_rx;
    uint8_t n_tx;
    uint8_t use_dc;
    int8_t op_mode; /* 1 PP, 8 CSP, 9 CSV, 10 CST. 0 means unset. */
    lc402_entry_t rx[LC402_MAX_ENTRIES];
    lc402_entry_t tx[LC402_MAX_ENTRIES];
    char device_name[64];
} lc402_config_t;

typedef struct {
    uint32_t seq;
    uint32_t heartbeat_ms;
    uint32_t goal;
    uint32_t goal_seq;
    uint32_t fault_reset_seq;
    uint32_t target_seq;
    uint32_t pp_trigger_seq;
    uint32_t param_seq;
    int32_t mode;
    int32_t target_position; /* 0x607A */
    int32_t target_velocity; /* 0x60FF, signed */
    int32_t profile_velocity; /* 0x6081, counts per second */
    int16_t target_torque; /* 0x6071 */
    uint16_t positive_torque_limit; /* 0x60E0 */
    uint16_t negative_torque_limit; /* 0x60E1 */
    uint8_t halt;
    uint8_t pp_change_immediately;
    int8_t jog; /* -1, 0, +1 while a jog button is held. */
    /* 规划页合约：进入「位置规划」时 planner_enable=1 并立刻把限制写入；
       只有「下发并执行」才把 planner_seq 加一，周期进程见到边沿才规划。
       改 vmax/amax/jmax/pref 不会重规划正在跑的那一段。离开该页时清掉 enable。 */
    uint8_t planner_enable; /* 1：位置规划页处于活动状态，周期走规划器路径 */
    uint8_t planner_pref; /* 0 自动（S→梯形→三角），1 仅 S 曲线，2 仅梯形/三角 */
    uint8_t reserved;
    uint32_t planner_seq; /* 仅在下发运动时递增 */
    uint32_t planner_abort_seq; /* 递增则取消当前轮廓并保持指令位置 */
    int32_t planner_target; /* 终末位置，计数 */
    int32_t planner_vmax; /* 计数/秒，同时同步到 profile_velocity / 0x6081 */
    int32_t planner_amax; /* 计数/秒² */
    int32_t planner_jmax; /* 计数/秒³ */
    /* 虚拟手轮合约：进入「虚拟手轮」页时 hw_enable=1、当场写入 vmax/amax
       并锁定 CSP；只有转动圆盘才把增量累加进 hw_demand（已含一圈脉冲×倍率）。
       与位置规划互斥。hw_stop_seq 边沿请求停止并保持。离开该页时清掉 enable。 */
    int32_t hw_vmax; /* 计数/秒，当场生效 */
    int32_t hw_amax; /* 计数/秒²，当场生效 */
    int32_t hw_gear; /* 倍率：1、10，或手动输入的 >=100 整数 */
    int32_t hw_pulses_per_rev; /* 默认 100000，一圈脉冲 = 该值 × 倍率 */
    uint32_t hw_stop_seq; /* 递增则停止并保持，减速后放弃剩余滞后 */
    uint8_t hw_enable; /* 1：虚拟手轮页处于活动状态，周期走跟随路径 */
    uint8_t reserved_hw[7]; /* 使 hw_demand 按 8 字节对齐 */
    int64_t hw_demand; /* 界面累加写入的绝对目标，已含一圈脉冲 × 倍率 */
} lc402_command_t;

typedef struct {
    uint32_t seq;
    uint32_t heartbeat_ms;
    uint32_t cycle;
    uint32_t config_applied;
    uint32_t pdo_map; /* LC402_MAP_* of the active group */
    uint16_t al_state;
    uint16_t statusword;
    uint16_t controlword;
    uint16_t error_code;
    uint16_t cia_state;
    uint16_t slaves_responding;
    int32_t actual_position;
    int32_t actual_velocity;
    int32_t target_position;
    int32_t target_velocity;
    int16_t actual_torque;
    int16_t target_torque;
    int8_t mode_display;
    int8_t mode_command;
    uint8_t wc_complete;
    uint8_t link_up;
    uint8_t online;
    uint8_t master_active;
    uint8_t timed_out;
    uint8_t mode_via_sdo; /* 1 when 0x6060 is not mapped and 0x6061 is read by SDO. */
    /* 仅在规划页活动且模式为 CSP 时填充；离开该页后 shape 回到 IDLE。 */
    uint8_t planner_active; /* 轮廓仍在采样 */
    uint8_t planner_shape; /* TRAJ_SHAPE_*：S / 梯形 / 三角 / 保持 / 失败 */
    int32_t planner_cmd_vel; /* 规划器本拍指令速度，计数/秒 */
    int32_t planner_remaining; /* 终末位置减当前指令位置 */
    char planner_reason[80];
    char detail[160];
    /* 仅在手轮页活动且模式为 CSP 时填充；离开该页后 hw_active 回到 0。 */
    uint8_t hw_active; /* 手轮跟随路径本拍处于活动状态 */
    uint8_t reserved_hw_st[7]; /* 使 hw_lag 按 8 字节对齐 */
    int64_t hw_lag; /* demand - cmd，限速时允许滞后 */
    int32_t hw_cmd_vel; /* 手轮跟随器本拍指令速度，计数/秒 */
} lc402_status_t;

typedef struct {
    uint32_t seq;
    uint32_t ms;
    uint8_t level;
    uint8_t source;
    char text[LC402_LOG_TEXT];
} lc402_log_line_t;

typedef struct {
    uint32_t write_seq;
    lc402_log_line_t line[LC402_LOG_CAP];
} lc402_log_t;

typedef struct {
    uint32_t magic;
    uint32_t shutdown_request; /* 界面原子写，周期进程原子读；不走序号锁 */
    uint32_t rt_pid; /* 仅周期进程占用；退出时清 0。扫描进程不写这个字段 */
    lc402_config_t config;   /* 界面写，周期读 */
    lc402_command_t command; /* 界面写，周期读 */
    lc402_status_t status;   /* 周期写，界面读 */
    lc402_scan_t scan;       /* --scan 写，界面读 */
    lc402_log_t log;         /* 周期 / 扫描写，界面读 */
} lc402_shm_t;

/* 序号锁写：先把 seq 写成奇数（正在写），拷贝序号之后的负载，再写成偶数（稳定）。 */
static inline void lc402_seq_store(void *dst, const void *src, uint32_t bytes)
{
    uint32_t seq = __atomic_load_n((uint32_t *)dst, __ATOMIC_RELAXED);
    __atomic_store_n((uint32_t *)dst, seq + 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy((char *)dst + sizeof(uint32_t), (const char *)src + sizeof(uint32_t), bytes - sizeof(uint32_t));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n((uint32_t *)dst, seq + 2u, __ATOMIC_RELEASE);
}

/* 序号锁读：最多试 8 次。seq 为奇数或前后两次不一致则重试；成功要求两次都是同一偶数。
   全部撞上写者时返回 0。界面跳过这一拍显示；周期进程读指令失败则沿用上一拍成功的副本。 */
static inline int lc402_seq_load(const void *src, void *out, uint32_t bytes)
{
    int attempt;
    for (attempt = 0; attempt < 8; ++attempt) {
        uint32_t a = __atomic_load_n((const uint32_t *)src, __ATOMIC_ACQUIRE);
        if (a & 1u) {
            continue;
        }
        memcpy(out, src, bytes);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t b = __atomic_load_n((const uint32_t *)src, __ATOMIC_ACQUIRE);
        if (a == b && (b & 1u) == 0u) {
            return 1;
        }
    }
    return 0;
}

/* Single writer: the realtime process (and its --scan run). The GUI only reads. */
static inline void lc402_log_write(lc402_shm_t *shm, uint8_t level, uint8_t source, const char *fmt, ...)
{
    lc402_log_line_t line;
    va_list ap;
    uint32_t seq;
    unsigned slot;

    if (!shm || !fmt) {
        return;
    }
    memset(&line, 0, sizeof line);
    line.level = level;
    line.source = source;
    va_start(ap, fmt);
    vsnprintf(line.text, sizeof line.text, fmt, ap);
    va_end(ap);
    seq = __atomic_load_n(&shm->log.write_seq, __ATOMIC_RELAXED);
    line.seq = seq + 1u;
    slot = seq % LC402_LOG_CAP;
    memcpy(&shm->log.line[slot], &line, sizeof line);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&shm->log.write_seq, seq + 1u, __ATOMIC_RELEASE);
}

/* True when pid is a live lc402_rt. A recycled pid with another comm is not. */
static inline int lc402_rt_is_running(uint32_t pid)
{
    char path[64];
    char comm[32];
    FILE *fp;

    if (pid <= 1u) {
        return 0;
    }
    if (kill((pid_t)pid, 0) != 0) {
        return 0;
    }
    snprintf(path, sizeof path, "/proc/%u/comm", pid);
    fp = fopen(path, "r");
    if (!fp) {
        return 0;
    }
    if (!fgets(comm, sizeof comm, fp)) {
        fclose(fp);
        return 0;
    }
    fclose(fp);
    return strncmp(comm, "lc402_rt", 8) == 0;
}

#ifdef __cplusplus
}
#endif

#endif
