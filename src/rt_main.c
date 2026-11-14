/* lc402_rt：EtherCAT 周期进程，与 lc402_gui 经 POSIX 共享内存协作。
   界面写 config、command、shutdown_request；本进程写 status、scan、log、
   rt_pid。段名是 LC402_SHM_NAME（/dev/shm/lc402_igh_lc10e），顶层 magic 必须
   等于 LC402_SHM_MAGIC（0x3543324C，'LC25'）。magic 不匹配时任一方会整段清零
   后重写，因此带规划器与虚拟手轮字段的新布局不能与旧界面混用。子结构用 seq 序号锁，
   不用互斥：本进程读 command 失败则沿用上一拍成功的副本，写 status 走
   lc402_seq_store() / publish()。

   入口：main() 见到 `lc402_rt --scan [站号]` 只 open_shm()，再调用
   lc402_scan_bus() 用邮箱读身份和 PDO 映射（不读 ESI，结果写入 shm->scan），
   不占用 rt_pid，扫完即退出。默认入口走 run_master()，初始化顺序是：
   install_signals() → open_shm() → claim_rt() 独占主站 → traj_planner_init()
   → handwheel_init() → mlockall（需 CAP_IPC_LOCK，失败只告警）→ 等待界面写入 config →
   configure() 成功后再 use_fifo() 设 SCHED_FIFO 80（需 CAP_SYS_NICE，失败
   只告警，循环仍继续）。开发板上通常用 setcap cap_sys_nice,cap_ipc_lock+ep
   授权。

   configure() 里的 IgH 调用顺序：ecrt_request_master(0) → 创建域 → 按站号
   配置从站 → PREOP 写入 PDO 映射（只读的 0x17xx/0x1Bxx 会抄到可写的
   0x1600/0x1A00）→ 若开 DC 则写 0x1C32:01=2 并 ecrt_slave_config_dc() →
   必要时 PREOP 写 0x6060 → 注册 PDO 条目并记下对象偏移 → 创建 0x6081
   （以及 PDO 没有 0x6060 时的 0x6060/0x6061）邮箱请求 → ecrt_master_activate()
   → ecrt_domain_data()。从站 AL 以 0x08 为 OP；周期里不按 INIT/PREOP/SAFEOP
   再分支，未到 OP 只在 status.detail 里说明。

   已配置后的周期循环在 run_master()：按 period_ns 绝对睡眠，醒来后先
   ecrt_master_application_time()，序号锁读 command，再进入 cyclic_once()
   收 PDO、处理状态、写设定、发 PDO，最后 publish() 回写 status。周期路径
   只用 RtCtx、栈、SHM 和 IgH 域镜像，不得 malloc。goal_seq、fault_reset_seq、
   planner_seq、planner_abort_seq、hw_stop_seq、target_seq、pp_trigger_seq、
   param_seq，以及 planner_enable / hw_enable 下降沿才改目标或规划；其余每拍
   只采样和写过程数据。

   关闭路径：SIGINT/SIGTERM 或 shutdown_request 使循环退出，先 send_disable()
   连续数拍写控制字 0x0000，再降回 SCHED_OTHER、ecrt_release_master()、清
   rt_pid。CSP/CSV/CST 必须开分布时钟，否则不把 0x6060 写成这些模式，也不下发
   对应设定。0x607A 有三条互斥路径：伺服控制页用恒速 csp_approach()；位置规划
   页在 planner_enable 且本拍有效模式为 CSP（且手轮未使能）时走
   traj_planner_*()，只有 planner_seq 边沿才调用 traj_planner_plan()；虚拟手轮
   页在 hw_enable 且 CSP（且规划器未使能）时每拍走 handwheel_step() 连续跟随。
   CiA 402 状态迁移在 cia402.c：本文件每拍调用 cia402_state_from_statusword()
   和 cia402_controlword()。 */
#include "bus_scan.h"
#include "cia402.h"
#include "lc402_ipc.h"
#include "lc402_objects.h"
#include "pdo_parse.h"
#include "handwheel.h"
#include "traj_planner.h"

#include <errno.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <time.h>
#include <unistd.h>

#include <ecrt.h>

static volatile sig_atomic_t g_stop;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static void install_signals(void)
{
    struct sigaction sa;

    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    /* No SA_RESTART: clock_nanosleep must return so the loop can exit. */
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
}

static uint64_t timespec_ns(const struct timespec *ts)
{
    return (uint64_t)ts->tv_sec * 1000000000ull + (uint64_t)ts->tv_nsec;
}

static struct timespec timespec_add_ns(struct timespec ts, uint32_t ns)
{
    ts.tv_nsec += (long)ns;
    while (ts.tv_nsec >= 1000000000L) {
        ts.tv_nsec -= 1000000000L;
        ts.tv_sec += 1;
    }
    return ts;
}

static uint32_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)(ts.tv_sec * 1000u + ts.tv_nsec / 1000000u);
}

static lc402_shm_t *open_shm(void)
{
    int fd = shm_open(LC402_SHM_NAME, O_RDWR, 0666);
    if (fd < 0) {
        fd = shm_open(LC402_SHM_NAME, O_CREAT | O_RDWR, 0666);
    }
    if (fd < 0) {
        perror("shm_open");
        return NULL;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || st.st_size < (off_t)sizeof(lc402_shm_t)) {
        if (ftruncate(fd, sizeof(lc402_shm_t)) != 0) {
            perror("ftruncate");
            close(fd);
            return NULL;
        }
    }
    void *mem = mmap(NULL, sizeof(lc402_shm_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (mem == MAP_FAILED) {
        perror("mmap");
        return NULL;
    }
    /* A matching magic means another process already published this layout.
       Do not wipe it just because this call also created the segment. */
    if (__atomic_load_n(&((lc402_shm_t *)mem)->magic, __ATOMIC_ACQUIRE) != LC402_SHM_MAGIC) {
        memset(mem, 0, sizeof(lc402_shm_t));
        __atomic_store_n(&((lc402_shm_t *)mem)->magic, LC402_SHM_MAGIC, __ATOMIC_RELEASE);
    }
    return (lc402_shm_t *)mem;
}

/* One cyclic process may own the master. A stale pid from a dead process is replaced. */
static int claim_rt(lc402_shm_t *shm)
{
    uint32_t self = (uint32_t)getpid();

    for (;;) {
        uint32_t pid = __atomic_load_n(&shm->rt_pid, __ATOMIC_ACQUIRE);
        if (pid == self) {
            return 0;
        }
        if (lc402_rt_is_running(pid)) {
            fprintf(stderr, "周期进程已在运行，pid %u。\n", pid);
            lc402_log_write(shm, LC402_LOG_ERR, LC402_LOG_RT,
                            "已有周期进程 pid %u 占着主站，本次退出。", pid);
            return -1;
        }
        if (__atomic_compare_exchange_n(&shm->rt_pid, &pid, self, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE)) {
            return 0;
        }
    }
}

static void release_rt_pid(lc402_shm_t *shm)
{
    uint32_t self;
    uint32_t pid;

    if (!shm) {
        return;
    }
    self = (uint32_t)getpid();
    pid = __atomic_load_n(&shm->rt_pid, __ATOMIC_ACQUIRE);
    if (pid == self) {
        __atomic_store_n(&shm->rt_pid, 0u, __ATOMIC_RELEASE);
    }
}

static void set_detail(lc402_status_t *st, const char *text)
{
    snprintf(st->detail, sizeof st->detail, "%s", text);
}

static int32_t read_pdo(const uint8_t *base, int offset, int bit_len, int is_signed)
{
    if (offset < 0 || base == NULL) {
        return 0;
    }
    const uint8_t *p = base + offset;
    if (bit_len <= 8) {
        return is_signed ? (int32_t)EC_READ_S8(p) : (int32_t)EC_READ_U8(p);
    }
    if (bit_len <= 16) {
        return is_signed ? (int32_t)EC_READ_S16(p) : (int32_t)EC_READ_U16(p);
    }
    return is_signed ? EC_READ_S32(p) : (int32_t)EC_READ_U32(p);
}

static void write_pdo(uint8_t *base, int offset, int bit_len, int is_signed, int32_t value)
{
    uint8_t *p;
    if (offset < 0 || base == NULL) {
        return;
    }
    p = base + offset;
    if (bit_len <= 8) {
        if (is_signed) {
            EC_WRITE_S8(p, (int8_t)value);
        } else {
            EC_WRITE_U8(p, (uint8_t)value);
        }
    } else if (bit_len <= 16) {
        if (is_signed) {
            EC_WRITE_S16(p, (int16_t)value);
        } else {
            EC_WRITE_U16(p, (uint16_t)value);
        }
    } else if (is_signed) {
        EC_WRITE_S32(p, value);
    } else {
        EC_WRITE_U32(p, (uint32_t)value);
    }
}

/* 周期上下文：IgH 主站/域/从站句柄、PDO 对象偏移、CiA402 状态机、规划器，
   以及丢帧时锁存的上一拍过程数据。configure() 开头会整段清零再重建；
   配置完成后的周期循环只改字段，不再分配内存。 */
typedef struct {
    lc402_shm_t *shm;
    ec_master_t *master;
    ec_domain_t *domain;
    ec_slave_config_t *sc;
    uint8_t *pd;
    uint32_t period_ns;
    uint32_t applied_seq;
    uint32_t pdo_map;
    int off[LC402_MAX_ENTRIES * 2];
    int bits[LC402_MAX_ENTRIES * 2];
    uint16_t obj[LC402_MAX_ENTRIES * 2];
    int nobj;
    int off_cw;
    int off_mo;
    int off_tp;
    int off_tv;
    int off_tt;
    int off_vmax;
    int off_tpos;
    int off_tneg;
    int off_sw;
    int off_md;
    int off_ap;
    int off_av;
    int off_ec;
    int off_tq;
    int bits_cw, bits_mo, bits_tp, bits_tv, bits_tt;
    int bits_sw, bits_md, bits_ap, bits_av, bits_ec, bits_tq, bits_vmax;
    int bits_tpos, bits_tneg;
    ec_sdo_request_t *profile_req;
    uint32_t profile_applied;
    uint32_t profile_inflight;
    ec_sdo_request_t *mode_write_req;
    ec_sdo_request_t *mode_read_req;
    int8_t mode_applied;
    int8_t mode_seen;
    int8_t mode_request;
    int8_t mode_inflight;
    int8_t mode_logged;
    int mode_seen_valid;
    int mode_checked;
    int mode_phase;
    int mode_armed;
    int mode_confirm_left;
    int mode_write_count;
    int mode_give_up;
    int mode_fail_logged;
    int mode_block;
    int mode_block_logged;
    uint32_t mode_cooldown_ms;
    int pp_sent;
    int pp_phase;
    uint64_t csp_acc;
    uint16_t latched_error;
    uint32_t fault_ms;
    uint16_t good_sw;
    cia402_state_t good_state;
    int have_good;
    cia402_fsm_t fsm;
    uint32_t seen_goal_seq;
    uint32_t seen_fault_seq;
    uint32_t seen_target_seq;
    uint32_t seen_pp_seq;
    uint32_t seen_param_seq;
    uint32_t stall_ms;
    cia402_state_t last_state;
    int32_t held_position;
    int hold_position;
    int use_dc;
    uint32_t pp_wait_ms;
    uint32_t bad_bus_ms;
    uint16_t held_controlword;
    uint16_t held_statusword;
    int32_t held_actual;
    int have_sample;
    int jog_was;
    int logged_op;
    int logged_bus;
    int logged_hb;
    int logged_timeout;
    int logged_nodc;
    int logged_overrun;
    uint32_t overrun_count;
    uint64_t overrun_worst_ns;
    uint64_t overrun_log_ns;
    traj_planner_t traj;
    uint32_t seen_planner_seq;
    uint32_t seen_planner_abort;
    double traj_vel;
    double traj_acc;
    int planner_was_enable;
    handwheel_t hw;
    int64_t hw_origin_gui; /* 使能或停止完成时见到的界面 hw_demand */
    int64_t hw_origin_cmd; /* 同时刻的指令位置，后续 demand = origin_cmd + (gui - origin_gui) */
    uint32_t seen_hw_stop_seq;
    int hw_was_enable;
} RtCtx;

static int obj_off(RtCtx *rt, uint16_t index, int *bits)
{
    int i;
    for (i = 0; i < rt->nobj; ++i) {
        if (rt->obj[i] == index) {
            if (bits) {
                *bits = rt->bits[i];
            }
            return rt->off[i];
        }
    }
    if (bits) {
        *bits = 0;
    }
    return -1;
}

static void publish(lc402_shm_t *shm, const lc402_status_t *st)
{
    lc402_seq_store(&shm->status, st, sizeof(*st));
}

static int fail_cfg(RtCtx *rt, lc402_status_t *st, const char *text)
{
    set_detail(st, text);
    if (rt->shm) {
        lc402_log_write(rt->shm, LC402_LOG_ERR, LC402_LOG_RT, "%s", text);
    }
    return -1;
}

static void format_indices(const lc402_entry_t *entries, int count, char *buf, size_t cap)
{
    size_t used = 0;
    int i;
    buf[0] = '\0';
    for (i = 0; i < count; ++i) {
        int wrote = snprintf(buf + used, cap - used, "%s%04X", used ? " " : "", entries[i].index);
        if (wrote < 0 || (size_t)wrote >= cap - used) {
            break;
        }
        used += (size_t)wrote;
    }
}

static int mapped_bytes(const lc402_entry_t *entries, int count)
{
    int i;
    int bits = 0;

    for (i = 0; i < count; ++i) {
        bits += entries[i].bit_len;
    }
    if (bits <= 0 || (bits % 8) != 0) {
        return -1;
    }
    return bits / 8;
}

static void log_active_mapping(RtCtx *rt, const lc402_config_t *cfg,
                               uint16_t rx_index, uint16_t tx_index)
{
    char rx[160];
    char tx[160];
    char other[160];
    size_t used = 0;
    int i;

    format_indices(cfg->rx, cfg->n_rx, rx, sizeof rx);
    format_indices(cfg->tx, cfg->n_tx, tx, sizeof tx);
    other[0] = '\0';
    for (i = 0; i < cfg->n_rx; ++i) {
        uint16_t index = cfg->rx[i].index;
        int wrote;
        if (index == 0 || lc402_map_bit(index) != 0) {
            continue;
        }
        wrote = snprintf(other + used, sizeof other - used, "%s%04X", used ? " " : "", index);
        if (wrote < 0 || (size_t)wrote >= sizeof other - used) {
            break;
        }
        used += (size_t)wrote;
    }
    lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                    "主站已激活。站 %u %s，写入 Rx 0x%04X（来源 0x%04X：%s），Tx 0x%04X（来源 0x%04X：%s），模式 %d，周期 %u µs，DC %s，AssignActivate 0x%04X。",
                    cfg->position, cfg->device_name, rx_index, cfg->rx_pdo_index, rx,
                    tx_index, cfg->tx_pdo_index, tx,
                    (int)cfg->op_mode, cfg->period_ns / 1000u, rt->use_dc ? "开" : "关",
                    cfg->dc_assign_activate);
    if (other[0] != '\0') {
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "映射里还有界面不写设定的对象，周期内保持 0：%s。", other);
    }
    if ((rt->pdo_map & LC402_MAP_VEL_MAX) && cfg->op_mode != LC402_MODE_CSP) {
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "0x607F 在映射中。本模式不把它当设定，周期写宽限速，避免映射值停在 0。");
    }
    if (rt->pdo_map & (LC402_MAP_TRQ_POS | LC402_MAP_TRQ_NEG)) {
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "0x60E0/0x60E1 在映射中，按已确认的转矩限制下发。");
    }
    if ((rt->pdo_map & lc402_mode_required_map(cfg->op_mode)) != lc402_mode_required_map(cfg->op_mode)) {
        lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                        "当前映射缺少模式 %d 必需的对象。", (int)cfg->op_mode);
    }
}

/* 按界面刚写入的 config 重建主站。IgH 在 PREOP 写完映射并 activate 后才请求
   OP；失败时由调用方 release_master()。只在 config.seq 变化时于周期循环外
   调用，不是每拍路径。调用顺序见文件头。 */
static int configure(RtCtx *rt, lc402_shm_t *shm, const lc402_config_t *cfg, lc402_status_t *st)
{
    ec_pdo_entry_info_t rx[LC402_MAX_ENTRIES];
    ec_pdo_entry_info_t tx[LC402_MAX_ENTRIES];
    ec_pdo_info_t pdos[2];
    ec_sync_info_t syncs[5];
    uint16_t rx_index;
    uint16_t tx_index;
    int rx_bytes;
    int tx_bytes;
    int i;

    memset(rt, 0, sizeof(*rt));
    rt->shm = shm;
    cia402_init(&rt->fsm);
    rt->period_ns = cfg->period_ns >= 250000u ? cfg->period_ns : 1000000u;
    rt->use_dc = cfg->use_dc && cfg->dc_assign_activate != 0;
    rt->applied_seq = cfg->seq;
    rt->off_cw = rt->off_mo = rt->off_tp = rt->off_tv = rt->off_tt = rt->off_vmax = -1;
    rt->off_tpos = rt->off_tneg = -1;
    rt->off_sw = rt->off_md = rt->off_ap = rt->off_av = rt->off_ec = rt->off_tq = -1;

    rt->master = ecrt_request_master(0);
    if (!rt->master) {
        return fail_cfg(rt, st, "无法请求 IgH 主站 0。先停掉其它占用主站的程序。");
    }
    rt->domain = ecrt_master_create_domain(rt->master);
    if (!rt->domain) {
        return fail_cfg(rt, st, "创建过程数据域失败。");
    }
    /* Alias stays 0. A non-zero alias would make `position` an offset from
       that alias, not the ring position read from the motor. */
    rt->sc = ecrt_master_slave_config(rt->master, 0, cfg->position, cfg->vendor_id, cfg->product_code);
    if (!rt->sc) {
        return fail_cfg(rt, st, "从站配置失败。核对扫描到的厂商号、产品号和站号。");
    }

    if (cfg->n_rx == 0 || cfg->n_tx == 0 || cfg->n_rx > LC402_MAX_ENTRIES || cfg->n_tx > LC402_MAX_ENTRIES) {
        return fail_cfg(rt, st, "PDO 条目为空，不能启动周期。");
    }
    /* Fixed maps 0x17xx/0x1Bxx are read-only. Copy their entries into the
       writable objects. IgH writes that copy while the slave is in PREOP,
       before it requests SAFEOP or OP. 0x1600/0x1A00 hold at most 10 entries
       and 40 bytes. */
    rx_index = lc402_program_pdo_index(cfg->rx_pdo_index);
    tx_index = lc402_program_pdo_index(cfg->tx_pdo_index);
    rx_bytes = mapped_bytes(cfg->rx, cfg->n_rx);
    tx_bytes = mapped_bytes(cfg->tx, cfg->n_tx);
    if (cfg->n_rx > 10 || cfg->n_tx > 10 || rx_bytes < 0 || tx_bytes < 0 || rx_bytes > 40 || tx_bytes > 40) {
        return fail_cfg(rt, st, "PDO 超过可变对象 0x1600/0x1A00 的 10 项或 40 字节，或位宽没有对齐到字节。");
    }
    if (rx_index != cfg->rx_pdo_index || tx_index != cfg->tx_pdo_index) {
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "固定组只读。PREOP 阶段把 0x%04X 的 %u 项 %d 字节写入 0x%04X，把 0x%04X 的 %u 项 %d 字节写入 0x%04X。",
                        cfg->rx_pdo_index, cfg->n_rx, rx_bytes, rx_index,
                        cfg->tx_pdo_index, cfg->n_tx, tx_bytes, tx_index);
    } else {
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "PREOP 阶段写入 Rx 0x%04X（%u 项 %d 字节）和 Tx 0x%04X（%u 项 %d 字节），然后再请求 OP。",
                        rx_index, cfg->n_rx, rx_bytes, tx_index, cfg->n_tx, tx_bytes);
    }
    for (i = 0; i < cfg->n_rx; ++i) {
        rx[i].index = cfg->rx[i].index;
        rx[i].subindex = cfg->rx[i].subindex;
        rx[i].bit_length = cfg->rx[i].bit_len;
    }
    for (i = 0; i < cfg->n_tx; ++i) {
        tx[i].index = cfg->tx[i].index;
        tx[i].subindex = cfg->tx[i].subindex;
        tx[i].bit_length = cfg->tx[i].bit_len;
    }
    pdos[0].index = rx_index;
    pdos[0].n_entries = cfg->n_rx;
    pdos[0].entries = rx;
    pdos[1].index = tx_index;
    pdos[1].n_entries = cfg->n_tx;
    pdos[1].entries = tx;
    syncs[0].index = 0;
    syncs[0].dir = EC_DIR_OUTPUT;
    syncs[0].n_pdos = 0;
    syncs[0].pdos = NULL;
    syncs[0].watchdog_mode = EC_WD_DISABLE;
    syncs[1].index = 1;
    syncs[1].dir = EC_DIR_INPUT;
    syncs[1].n_pdos = 0;
    syncs[1].pdos = NULL;
    syncs[1].watchdog_mode = EC_WD_DISABLE;
    syncs[2].index = 2;
    syncs[2].dir = EC_DIR_OUTPUT;
    syncs[2].n_pdos = 1;
    syncs[2].pdos = &pdos[0];
    syncs[2].watchdog_mode = EC_WD_ENABLE;
    syncs[3].index = 3;
    syncs[3].dir = EC_DIR_INPUT;
    syncs[3].n_pdos = 1;
    syncs[3].pdos = &pdos[1];
    syncs[3].watchdog_mode = EC_WD_DISABLE;
    syncs[4].index = 0xff;

    if (ecrt_slave_config_pdos(rt->sc, EC_END, syncs)) {
        return fail_cfg(rt, st, "写入 PDO 映射失败。电机拒绝了这一组，换一组再启动。");
    }
    /* CSP/CSV/CST need DC. 0x1C32:01 is the drive sync type. AssignActivate
       alone leaves it at SM-event (1). 0x1C32:02 is read-only. Queuing that
       download makes IgH set the slave error flag before SM2/SM3 are
       programmed, so the drive never leaves PREOP. */
    if (rt->use_dc) {
        if (ecrt_slave_config_sdo8(rt->sc, 0x1C32, 1, 2)) {
            return fail_cfg(rt, st, "写入 0x1C32 同步类型失败。");
        }
    }
    if (cfg->op_mode == LC402_MODE_PP || (rt->use_dc && lc402_mode_needs_dc(cfg->op_mode))) {
        if (ecrt_slave_config_sdo8(rt->sc, 0x6060, 0, (uint8_t)cfg->op_mode)) {
            return fail_cfg(rt, st, "写入 0x6060 运行模式失败。");
        }
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "PREOP 写入 0x6060 = %d。运行中 PDO 没有该对象时，回到未使能再用 SDO 改。",
                        (int)cfg->op_mode);
    }

    rt->nobj = 0;
    for (i = 0; i < cfg->n_rx; ++i) {
        unsigned int bit = 0;
        int off = ecrt_slave_config_reg_pdo_entry(rt->sc, cfg->rx[i].index, cfg->rx[i].subindex, rt->domain, &bit);
        if (off < 0) {
            return fail_cfg(rt, st, "RxPDO 条目注册失败。");
        }
        rt->obj[rt->nobj] = cfg->rx[i].index;
        rt->off[rt->nobj] = off;
        rt->bits[rt->nobj] = cfg->rx[i].bit_len;
        rt->pdo_map |= lc402_map_bit(cfg->rx[i].index);
        rt->nobj++;
    }
    for (i = 0; i < cfg->n_tx; ++i) {
        unsigned int bit = 0;
        int off = ecrt_slave_config_reg_pdo_entry(rt->sc, cfg->tx[i].index, cfg->tx[i].subindex, rt->domain, &bit);
        if (off < 0) {
            return fail_cfg(rt, st, "TxPDO 条目注册失败。");
        }
        rt->obj[rt->nobj] = cfg->tx[i].index;
        rt->off[rt->nobj] = off;
        rt->bits[rt->nobj] = cfg->tx[i].bit_len;
        rt->pdo_map |= lc402_map_bit(cfg->tx[i].index);
        rt->nobj++;
    }
    rt->off_cw = obj_off(rt, 0x6040, &rt->bits_cw);
    rt->off_mo = obj_off(rt, 0x6060, &rt->bits_mo);
    rt->off_tp = obj_off(rt, 0x607A, &rt->bits_tp);
    rt->off_tv = obj_off(rt, 0x60FF, &rt->bits_tv);
    rt->off_tt = obj_off(rt, 0x6071, &rt->bits_tt);
    rt->off_vmax = obj_off(rt, 0x607F, &rt->bits_vmax);
    rt->off_tpos = obj_off(rt, 0x60E0, &rt->bits_tpos);
    rt->off_tneg = obj_off(rt, 0x60E1, &rt->bits_tneg);
    rt->off_sw = obj_off(rt, 0x6041, &rt->bits_sw);
    rt->off_md = obj_off(rt, 0x6061, &rt->bits_md);
    rt->off_ap = obj_off(rt, 0x6064, &rt->bits_ap);
    rt->off_av = obj_off(rt, 0x606C, &rt->bits_av);
    rt->off_ec = obj_off(rt, 0x603F, &rt->bits_ec);
    rt->off_tq = obj_off(rt, 0x6077, &rt->bits_tq);
    if (rt->off_cw < 0 || rt->off_sw < 0) {
        return fail_cfg(rt, st, "映射里缺少 0x6040 或 0x6041，不能做 CiA402 控制。");
    }

    if (rt->use_dc) {
        ecrt_slave_config_dc(rt->sc, cfg->dc_assign_activate, rt->period_ns, cfg->dc_sync0_shift_ns, 0, 0);
    }
    /* 0x6081 is profile velocity. PP needs it. CSP uses the same value as the
       master-side interpolation rate and mirrors it into the object. */
    rt->profile_req = ecrt_slave_config_create_sdo_request(rt->sc, 0x6081, 0, 4);
    if (rt->profile_req) {
        ecrt_sdo_request_timeout(rt->profile_req, 500);
    }
    rt->mode_applied = (int8_t)cfg->op_mode;
    if (rt->off_mo >= 0) {
        rt->mode_checked = 1;
    } else {
        /* 0x6060 is not in the PDO. The startup download above runs in PREOP.
           Later changes use these mailbox requests only while the drive is
           Switch on disabled and the slave is already in OP. */
        rt->mode_write_req = ecrt_slave_config_create_sdo_request(rt->sc, 0x6060, 0, 1);
        rt->mode_read_req = ecrt_slave_config_create_sdo_request(rt->sc, 0x6061, 0, 1);
        if (rt->mode_write_req) {
            ecrt_sdo_request_timeout(rt->mode_write_req, 500);
        }
        if (rt->mode_read_req) {
            ecrt_sdo_request_timeout(rt->mode_read_req, 500);
        }
        if (!rt->mode_write_req || !rt->mode_read_req) {
            rt->mode_checked = 1;
            lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                            "创建 0x6060/0x6061 的 SDO 请求失败。运行中不能改模式。");
        }
    }
    if (ecrt_master_activate(rt->master)) {
        return fail_cfg(rt, st, "激活主站失败。");
    }
    rt->pd = ecrt_domain_data(rt->domain);
    if (!rt->pd) {
        return fail_cfg(rt, st, "没有过程数据内存。");
    }
    log_active_mapping(rt, cfg, rx_index, tx_index);
    if (!rt->use_dc && lc402_mode_needs_dc(cfg->op_mode)) {
        set_detail(st, "未开分布时钟，启动时不写 CSP/CSV/CST。");
    } else {
        set_detail(st, "周期已启动。从站进入 OP 前控制字保持断开电压。");
    }
    return 0;
}

static void release_master(RtCtx *rt)
{
    if (rt->master) {
        ecrt_release_master(rt->master);
        rt->master = NULL;
        rt->domain = NULL;
        rt->sc = NULL;
        rt->pd = NULL;
    }
}

/* 退出或重新配置前，连续数拍下发 Disable voltage（0x0000），并把位置设定钉在
   实际位置、速度/转矩清零，避免晚到的一帧继续带动电机。 */
static void send_disable(RtCtx *rt)
{
    struct timespec now;
    int i;

    if (!rt->master || !rt->domain || !rt->pd) {
        return;
    }
    rt->fsm.goal = CIA402_GOAL_SWITCH_ON_DISABLED;
    rt->fsm.halt = 0;
    rt->fsm.pp_new_setpoint = 0;
    rt->fsm.pp_change_immediately = 0;
    for (i = 0; i < 5; ++i) {
        struct timespec step;
        int32_t actual = 0;
        uint64_t now_ns;

        clock_gettime(CLOCK_MONOTONIC, &now);
        now_ns = timespec_ns(&now);
        ecrt_master_application_time(rt->master, now_ns);
        ecrt_master_receive(rt->master);
        ecrt_domain_process(rt->domain);
        if (rt->off_ap >= 0) {
            actual = read_pdo(rt->pd, rt->off_ap, rt->bits_ap ? rt->bits_ap : 32, 1);
        }
        /* Disable voltage, and drop setpoints so one late frame cannot keep moving. */
        write_pdo(rt->pd, rt->off_cw, rt->bits_cw ? rt->bits_cw : 16, 0, 0x0000);
        if (rt->off_tp >= 0) {
            write_pdo(rt->pd, rt->off_tp, rt->bits_tp ? rt->bits_tp : 32, 1, actual);
        }
        if (rt->off_tv >= 0) {
            write_pdo(rt->pd, rt->off_tv, rt->bits_tv ? rt->bits_tv : 32, 1, 0);
        }
        if (rt->off_tt >= 0) {
            write_pdo(rt->pd, rt->off_tt, rt->bits_tt ? rt->bits_tt : 16, 1, 0);
        }
        if (rt->use_dc) {
            ecrt_master_sync_reference_clock_to(rt->master, now_ns);
            ecrt_master_sync_slave_clocks(rt->master);
        }
        ecrt_domain_queue(rt->domain);
        ecrt_master_send(rt->master);
        step.tv_sec = 0;
        step.tv_nsec = 1000000L;
        nanosleep(&step, NULL);
    }
}

/* 配置成功后打开实时调度；需要 CAP_SYS_NICE（或 root）。失败不退出。 */
static int use_fifo(lc402_shm_t *shm, int on)
{
    struct sched_param param;
    static int logged;

    memset(&param, 0, sizeof param);
    param.sched_priority = on ? 80 : 0;
    if (sched_setscheduler(0, on ? SCHED_FIFO : SCHED_OTHER, &param) != 0) {
        if (on && !logged) {
            logged = 1;
            fprintf(stderr, "sched_setscheduler: %s\n", strerror(errno));
            if (shm) {
                lc402_log_write(shm, LC402_LOG_WARN, LC402_LOG_RT,
                                "SCHED_FIFO 80 没有加上：%s。周期继续跑，抖动会变大。", strerror(errno));
            }
        }
        return -1;
    }
    if (on && shm) {
        lc402_log_write(shm, LC402_LOG_INFO, LC402_LOG_RT, "已加上 SCHED_FIFO 80。");
    }
    return 0;
}

/* 0 = deadline reached, 1 = stop. EINTR is retried so a signal cannot shorten the period. */
static int wait_until(const struct timespec *deadline, const lc402_shm_t *shm)
{
    for (;;) {
        int rc;

        if (g_stop || __atomic_load_n(&shm->shutdown_request, __ATOMIC_ACQUIRE)) {
            return 1;
        }
        rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, deadline, NULL);
        if (rc == 0) {
            return g_stop || __atomic_load_n(&shm->shutdown_request, __ATOMIC_ACQUIRE);
        }
        if (rc != EINTR) {
            return 0;
        }
    }
}

static int timespec_before(const struct timespec *a, const struct timespec *b)
{
    return a->tv_sec < b->tv_sec || (a->tv_sec == b->tv_sec && a->tv_nsec < b->tv_nsec);
}

static uint32_t command_speed(int32_t velocity)
{
    if (velocity < 0) {
        if (velocity == (-2147483647 - 1)) {
            return 2147483648u;
        }
        return (uint32_t)(-velocity);
    }
    return (uint32_t)velocity;
}

static int32_t confirmed_speed(const lc402_command_t *cmd)
{
    int32_t speed = cmd->mode == LC402_MODE_CSV ? cmd->target_velocity : cmd->profile_velocity;
    if (speed < 0) {
        speed = -speed;
    }
    return speed;
}

/* 伺服控制页的 CSP 路径：每周期按已确认的 0x6081（计数/秒）匀速靠近目标。
   用周期内剩余纳秒累加，避免把速度截成整数步长后走不动。速度为 0 则保持当前指令。
   位置规划页活动时不走这条路径。 */
static int32_t csp_approach(RtCtx *rt, int32_t current, int32_t target, int32_t velocity)
{
    uint32_t speed = command_speed(velocity);
    uint32_t step;
    int64_t delta;
    int64_t next;

    if (speed == 0) {
        rt->csp_acc = 0;
        return current;
    }
    rt->csp_acc += (uint64_t)speed * (uint64_t)rt->period_ns;
    step = (uint32_t)(rt->csp_acc / 1000000000ull);
    rt->csp_acc -= (uint64_t)step * 1000000000ull;
    if (step == 0) {
        return current;
    }
    delta = (int64_t)target - (int64_t)current;
    if (delta > (int64_t)step) {
        next = (int64_t)current + (int64_t)step;
    } else if (delta < -(int64_t)step) {
        next = (int64_t)current - (int64_t)step;
    } else {
        rt->csp_acc = 0;
        return target;
    }
    if (next > 2147483647LL) {
        return 2147483647;
    }
    if (next < -2147483647LL - 1) {
        return -2147483647 - 1;
    }
    return (int32_t)next;
}

static void update_profile_velocity(RtCtx *rt, int32_t profile_velocity)
{
    uint32_t profile;
    ec_request_state_t req;

    if (!rt->profile_req) {
        return;
    }
    profile = command_speed(profile_velocity);
    req = ecrt_sdo_request_state(rt->profile_req);
    if (req == EC_REQUEST_BUSY) {
        return;
    }
    if (req == EC_REQUEST_SUCCESS) {
        rt->profile_applied = rt->profile_inflight;
    }
    if (rt->profile_applied == profile) {
        return;
    }
    if (req == EC_REQUEST_ERROR && rt->profile_inflight == profile) {
        return;
    }
    EC_WRITE_U32(ecrt_sdo_request_data(rt->profile_req), profile);
    ecrt_sdo_request_write(rt->profile_req);
    rt->profile_inflight = profile;
}

/* 0x6060 takes effect when the servo is not enabled (manual 8.3).
   Write it by SDO only in Switch on disabled, after the slave is in OP,
   then read 0x6061 before the state machine is allowed to leave that state. */
static void service_mode_sdo(RtCtx *rt, int al_op, cia402_state_t state, int request_mode, uint32_t elapsed_ms)
{
    ec_request_state_t req;
    uint32_t step;

    rt->mode_block = 0;
    if (rt->off_mo >= 0 || !rt->mode_read_req || !rt->mode_write_req) {
        return;
    }
    step = elapsed_ms == 0 ? 1u : elapsed_ms;
    if (rt->mode_cooldown_ms > step) {
        rt->mode_cooldown_ms -= step;
    } else {
        rt->mode_cooldown_ms = 0;
    }

    if (rt->mode_phase == 1) {
        req = ecrt_sdo_request_state(rt->mode_write_req);
        if (req == EC_REQUEST_BUSY) {
            goto done;
        }
        rt->mode_phase = 0;
        if (req != EC_REQUEST_SUCCESS) {
            rt->mode_armed = 0;
            rt->mode_cooldown_ms = 500;
            if (!rt->mode_fail_logged) {
                rt->mode_fail_logged = 1;
                lc402_log_write(rt->shm, LC402_LOG_ERR, LC402_LOG_RT,
                                "SDO 写 0x6060 = %d 失败。仍停在未使能。", (int)rt->mode_inflight);
            }
            goto done;
        }
        rt->mode_confirm_left = 4;
        rt->mode_phase = 2;
        if (ecrt_sdo_request_read(rt->mode_read_req) < 0) {
            rt->mode_phase = 0;
            rt->mode_cooldown_ms = 500;
        }
        goto done;
    }

    if (rt->mode_phase == 2) {
        req = ecrt_sdo_request_state(rt->mode_read_req);
        if (req == EC_REQUEST_BUSY) {
            goto done;
        }
        rt->mode_phase = 0;
        if (req != EC_REQUEST_SUCCESS) {
            rt->mode_cooldown_ms = 500;
            if (!rt->mode_fail_logged) {
                rt->mode_fail_logged = 1;
                lc402_log_write(rt->shm, LC402_LOG_ERR, LC402_LOG_RT, "SDO 读 0x6061 失败。");
            }
            goto done;
        }
        rt->mode_seen = EC_READ_S8(ecrt_sdo_request_data(rt->mode_read_req));
        rt->mode_seen_valid = 1;
        if (rt->mode_seen == (int8_t)request_mode && lc402_mode_ok(request_mode)) {
            rt->mode_applied = rt->mode_seen;
            rt->mode_checked = 1;
            rt->mode_armed = 0;
            rt->mode_confirm_left = 0;
            rt->mode_fail_logged = 0;
            rt->mode_give_up = 0;
            if (rt->mode_logged != rt->mode_seen) {
                rt->mode_logged = rt->mode_seen;
                lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                                "0x6061 = %d，与请求的模式一致。", (int)rt->mode_seen);
            }
        } else if (rt->mode_confirm_left > 0) {
            rt->mode_confirm_left--;
            rt->mode_cooldown_ms = 20;
        } else if (rt->mode_armed && !rt->mode_fail_logged) {
            rt->mode_fail_logged = 1;
            lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                            "0x6061 = %d，不是请求的 %d。", (int)rt->mode_seen, request_mode);
        }
        goto done;
    }

    if (!al_op || !lc402_mode_ok(request_mode)) {
        goto done;
    }
    if ((int8_t)request_mode != rt->mode_request) {
        rt->mode_request = (int8_t)request_mode;
        rt->mode_armed = 0;
        rt->mode_confirm_left = 0;
        rt->mode_write_count = 0;
        rt->mode_fail_logged = 0;
        rt->mode_give_up = 0;
        rt->mode_logged = 0;
    }
    if (rt->mode_seen_valid && rt->mode_seen == (int8_t)request_mode) {
        rt->mode_applied = rt->mode_seen;
        rt->mode_checked = 1;
        rt->mode_armed = 0;
        rt->mode_give_up = 0;
        if (rt->mode_logged != rt->mode_seen) {
            rt->mode_logged = rt->mode_seen;
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "0x6061 = %d，与请求的模式一致。", (int)rt->mode_seen);
        }
        goto done;
    }
    if (rt->mode_cooldown_ms > 0 || state != CIA402_SWITCH_ON_DISABLED || rt->mode_give_up) {
        goto done;
    }
    if (!rt->mode_seen_valid || (rt->mode_armed && rt->mode_confirm_left > 0)) {
        if (rt->mode_armed && rt->mode_confirm_left > 0) {
            rt->mode_confirm_left--;
        }
        rt->mode_phase = 2;
        if (ecrt_sdo_request_read(rt->mode_read_req) < 0) {
            rt->mode_phase = 0;
            rt->mode_cooldown_ms = 500;
        }
        goto done;
    }
    if (rt->mode_write_count >= 5) {
        rt->mode_give_up = 1;
        if (!rt->mode_fail_logged) {
            rt->mode_fail_logged = 1;
            lc402_log_write(rt->shm, LC402_LOG_ERR, LC402_LOG_RT,
                            "0x6060 写了 5 次，0x6061 仍不是 %d。换回当前模式，或重新启动。",
                            request_mode);
        }
        goto done;
    }
    EC_WRITE_S8(ecrt_sdo_request_data(rt->mode_write_req), (int8_t)request_mode);
    if (ecrt_sdo_request_write(rt->mode_write_req) < 0) {
        rt->mode_cooldown_ms = 500;
        goto done;
    }
    rt->mode_phase = 1;
    rt->mode_inflight = (int8_t)request_mode;
    rt->mode_armed = 1;
    rt->mode_write_count++;
    rt->mode_checked = 0;
    lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                    "未使能，SDO 写 0x6060 = %d。", request_mode);

done:
    rt->mode_block = rt->off_mo < 0 && rt->mode_read_req && rt->mode_write_req
        && lc402_mode_ok(request_mode)
        && (!rt->mode_checked || rt->mode_applied != (int8_t)request_mode);
}

/* Bit 4 is the PP new-setpoint edge. Bit 12 must be low before that edge,
   otherwise this drive treats the pulse as the previous acknowledge and
   drops it. Bit 5 may be high only during the same short pulse. */
static void arm_pp(RtCtx *rt, uint16_t statusword)
{
    rt->hold_position = 0;
    rt->csp_acc = 0;
    rt->pp_sent = 0;
    rt->pp_wait_ms = 0;
    if ((statusword & 0x1000u) == 0) {
        rt->pp_phase = 2;
        rt->fsm.pp_new_setpoint = 1;
    } else {
        rt->pp_phase = 1;
        rt->fsm.pp_new_setpoint = 0;
    }
}

static void run_pp(RtCtx *rt, uint16_t statusword, uint32_t elapsed_ms)
{
    if (rt->pp_phase == 1) {
        rt->fsm.pp_new_setpoint = 0;
        rt->pp_wait_ms += elapsed_ms == 0 ? 1u : elapsed_ms;
        if ((statusword & 0x1000u) == 0 || rt->pp_wait_ms >= 30u) {
            rt->pp_phase = 2;
            rt->fsm.pp_new_setpoint = 1;
            rt->pp_sent = 0;
            rt->pp_wait_ms = 0;
        }
        return;
    }
    if (rt->pp_phase == 2 && rt->fsm.pp_new_setpoint && rt->pp_sent) {
        rt->pp_wait_ms += elapsed_ms == 0 ? 1u : elapsed_ms;
        if ((rt->pp_wait_ms >= 2u && (statusword & 0x1000u) != 0) || rt->pp_wait_ms >= 20u) {
            rt->pp_phase = 0;
            rt->fsm.pp_new_setpoint = 0;
            rt->pp_sent = 0;
            rt->pp_wait_ms = 0;
        }
    }
}

static void write_aux_objects(RtCtx *rt, const lc402_command_t *cmd, int mode)
{
    uint16_t pos_lim;
    uint16_t neg_lim;
    uint32_t cap;
    uint32_t speed;
    uint32_t margin;

    pos_lim = cmd->positive_torque_limit;
    neg_lim = cmd->negative_torque_limit;
    /* A mapped limit left at 0 disables torque. Before the first confirm,
       both boxes are still 0 in a zeroed command, so use the same default
       the interface shows. */
    if (cmd->param_seq == 0 && pos_lim == 0 && neg_lim == 0) {
        pos_lim = 5000;
        neg_lim = 5000;
    }
    if (rt->off_tpos >= 0) {
        write_pdo(rt->pd, rt->off_tpos, rt->bits_tpos ? rt->bits_tpos : 16, 0, pos_lim);
    }
    if (rt->off_tneg >= 0) {
        write_pdo(rt->pd, rt->off_tneg, rt->bits_tneg ? rt->bits_tneg : 16, 0, neg_lim);
    }
    if (rt->off_vmax < 0) {
        return;
    }
    if (mode == LC402_MODE_CSP) {
        speed = command_speed(cmd->profile_velocity);
        if (speed == 0) {
            cap = 0x06400000u;
        } else {
            margin = rt->period_ns >= 1000u ? (uint32_t)(1000000000ull / rt->period_ns) : 1000u;
            cap = speed > 0x7FFFFFFFu - margin ? 0x7FFFFFFFu : speed + margin;
        }
    } else {
        cap = 0x06400000u;
    }
    write_pdo(rt->pd, rt->off_vmax, rt->bits_vmax ? rt->bits_vmax : 32, 0, (int32_t)cap);
}


/* 把界面累加的 hw_demand 映射成跟随器内部目标：以最近一次使能或停止完成
   时的指令位置为原点，避免停止后界面尚未改写的旧绝对值把轴再拉走。 */
static int64_t hw_mapped_demand(const RtCtx *rt, int64_t gui_demand)
{
    __int128 v = (__int128)rt->hw_origin_cmd + ((__int128)gui_demand - (__int128)rt->hw_origin_gui);
    if (v > (int64_t)9223372036854775807LL) {
        return (int64_t)9223372036854775807LL;
    }
    if (v < (-(int64_t)9223372036854775807LL - 1)) {
        return (-(int64_t)9223372036854775807LL - 1);
    }
    return (int64_t)v;
}

static void hw_reorigin(RtCtx *rt, int32_t pos, int64_t gui_demand)
{
    handwheel_sync(&rt->hw, (double)pos);
    rt->hw_origin_gui = gui_demand;
    rt->hw_origin_cmd = pos;
}

/* 一拍实时循环。调用顺序必须按下面执行，中途不得 malloc。

   1) ecrt_master_receive()、ecrt_domain_process()，再读域、主站、从站状态。
   2) 从已映射的 TxPDO 读 0x6041 / 0x6064，用 cia402_state_from_statusword()
      解码当前 CiA402 状态。状态迁移规则在 cia402.c，这里只消费当前状态字。
   3) frame_ok 要求工作计数完整、从站在线且 AL==0x08（OP）。丢帧时域镜像会
      变成 0，不能当成状态字 0x0000。200 ms 内沿用上一拍状态字、实际位置和
      控制字（bus_ok 仍为真）；满 200 ms 后 bus_ok 变假，控制字改写 0x0000，
      取消规划并保持位置。
   4) 消费界面经 SHM 写来的边沿：goal_seq 把 command.goal 记入 fsm.goal
      （断开电压 / 准备接通 / 伺服接通 / 运行使能 / 快速停止）；
      fault_reset_seq 调用 cia402_request_fault_reset()（控制字 bit7 先置约
      10 ms 再清约 10 ms，实现在 cia402.c）；halt 写入 fsm.halt（运行使能时
      由控制字 bit8 发出）。总线失效会把目标改回断开电压；刚进入故障也改回
      断开电压。
   5) 模式：无 DC 时不把请求写成 CSP/CSV/CST。0x6060 在 PDO 里则每拍直接写；
      否则 service_mode_sdo() 仅在从站已 OP 且状态为「未使能」时用邮箱改，
      读回 0x6061 一致前 mode_block 把控制字按断开电压挡住。planner_enable
      只在本拍有效模式已是 CSP 时打开规划器路径；本文件不把 0x6060 强行改成
      8，CSP 锁定由界面进入规划页时写入 command.mode。
   6) 刚进入运行使能：0x607A 锁在实际位置，取消规划，并吃掉进入前的
      target_seq / planner_seq / pp_trigger_seq，等下一次边沿再跟踪。
   7) 规划器与手轮互斥。规划器（planner_enable 且 CSP 且手轮未使能）：
      planner_seq 边沿且运行使能、bus_ok、未 halt 时调用 traj_planner_plan()，
      起点是当前指令位置和规划器速度/加速度，因此中途再规划不会跳变。
      随后每拍 traj_planner_sample()。planner_abort_seq、离开规划页、halt、
      失能、总线失效或离开 OPERATION_ENABLED，则 traj_planner_cancel() 并保持。
      虚拟手轮（hw_enable 且 CSP 且规划器未使能）：hw_enable 上升沿把 demand
      与 cmd 同步到当前已下发的 0x607A（held_position），vel=0。之后每拍按
      界面累加的 hw_demand（相对使能时的原点）调用 handwheel_step()。
      vmax/amax 当场生效。hw_stop_seq 边沿只减速到 0，停稳后放弃滞后并重新
      标定 demand 原点，避免界面尚未改写的旧 demand 再次把轴拉走。halt、失能、
      总线失效、离开 OPERATION_ENABLED 或离开手轮页，则立即取消跟随并保持，
      行为与规划器一致。两者都未使能时走伺服控制页：CSP 用 csp_approach()
      按 0x6081 匀速靠近，或 jog 点动；PP 用 arm_pp()/run_pp() 打控制字 bit4。
   8) 本拍控制字：bus_ok 为假则 0x0000；帧丢失但未满 200 ms 则沿用
      held_controlword；否则 cia402_controlword()（一次只发一条转移）。再写
      0x6040 及本模式设定；未在运行使能时把位置钉在实际位置、速度/转矩清零。
   9) 若界面 heartbeat 超过 2000 ms 且仍在运行使能，把 fsm.goal 改为快速停止。
      本拍控制字此时已经算完并写入镜像，0x0002 从下一拍才发出。
  10) 若开 DC：ecrt_master_sync_reference_clock_to()、
      ecrt_master_sync_slave_clocks()，然后 ecrt_domain_queue()、
      ecrt_master_send()。最后填 status。stall_ms>2000 只置 timed_out，供
      界面显示「状态 2 秒未按控制字切换」，不改控制字、也不取消运动。 */
static void cyclic_once(RtCtx *rt, lc402_status_t *st, const lc402_command_t *cmd, uint32_t elapsed_ms, uint64_t now_ns)
{
    ec_domain_state_t domain_state;
    ec_master_state_t master_state;
    ec_slave_config_state_t slave_state;
    cia402_state_t state;
    cia402_state_t prev_state;
    uint16_t statusword = 0;
    uint16_t controlword;
    int32_t actual = 0;
    int frame_ok;
    int bus_ok;
    int jogging = 0;
    int state_changed = 0;
    int use_pos;
    int use_vel;
    int use_trq;
    int mode;
    int request_mode = 0;
    int armed_pp = 0;
    int planner_on = 0;
    int hw_on = 0;
    int32_t jspeed = 0;
    int32_t velocity_out = 0;
    cia402_goal_t saved_goal;

    ecrt_master_receive(rt->master);
    ecrt_domain_process(rt->domain);
    ecrt_domain_state(rt->domain, &domain_state);
    ecrt_master_state(rt->master, &master_state);
    ecrt_slave_config_state(rt->sc, &slave_state);

    if (rt->off_sw >= 0) {
        statusword = (uint16_t)read_pdo(rt->pd, rt->off_sw, rt->bits_sw, 0);
    }
    state = cia402_state_from_statusword(statusword);
    actual = rt->off_ap >= 0 ? read_pdo(rt->pd, rt->off_ap, rt->bits_ap ? rt->bits_ap : 32, 1) : 0;

    /* 主站/从站在线判据：域工作计数完整、从站 online、AL 状态 0x08（OP）。
       本函数不按 INIT(0x01)/PREOP(0x02)/SAFEOP(0x04) 再分支；未到 OP 只在
       后面的 status.detail 里提示。 */
    frame_ok = domain_state.wc_state == EC_WC_COMPLETE && slave_state.al_state == 0x08 && slave_state.online;
    /* A missed frame leaves the domain image at zero. Do not treat that as
       statusword 0x0000, or the next good frame carries Disable voltage. */
    if (frame_ok) {
        rt->bad_bus_ms = 0;
        rt->have_sample = 1;
        rt->held_statusword = statusword;
        rt->held_actual = actual;
        if (rt->logged_bus) {
            rt->logged_bus = 0;
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT, "过程数据恢复。");
        }
    } else {
        rt->bad_bus_ms += elapsed_ms;
        if (rt->have_sample) {
            statusword = rt->held_statusword;
            actual = rt->held_actual;
            state = cia402_state_from_statusword(statusword);
        }
        if (rt->bad_bus_ms >= 200u && !rt->logged_bus) {
            rt->logged_bus = 1;
            lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                            "过程数据中断超过 200 ms，控制字改为断开电压。");
        }
    }
    bus_ok = frame_ok || (rt->have_sample && rt->bad_bus_ms < 200u);
    if (slave_state.al_state == 0x08 && !rt->logged_op) {
        rt->logged_op = 1;
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT, "从站进入 OP。");
    }
    /* 0x0608 shows up for one frame with error code 0 while the drive is
       still healthy. Acting on it sends Disable voltage and enable drops.
       A real fault either sets 0x603F or keeps the statusword. */
    if (state == CIA402_FAULT || state == CIA402_FAULT_REACTION_ACTIVE) {
        uint16_t err_now = 0;
        if (frame_ok && rt->off_ec >= 0) {
            err_now = (uint16_t)read_pdo(rt->pd, rt->off_ec, rt->bits_ec ? rt->bits_ec : 16, 0);
        }
        if (err_now != 0) {
            rt->latched_error = err_now;
        }
        rt->fault_ms += elapsed_ms == 0 ? 1u : elapsed_ms;
        if (err_now == 0 && rt->fault_ms < 50u && rt->have_good) {
            statusword = rt->good_sw;
            state = rt->good_state;
        }
    } else {
        rt->fault_ms = 0;
    }
    if (frame_ok && state != CIA402_FAULT && state != CIA402_FAULT_REACTION_ACTIVE) {
        rt->good_sw = statusword;
        rt->good_state = state;
        rt->have_good = 1;
    }
    /* 界面按钮经 command 序号锁进来：断开电压/准备接通/伺服接通/运行使能/
       快速停止写 goal 并加 goal_seq；故障复位加 fault_reset_seq；暂停 Halt
       写 halt。下面只在序号变化时采纳，每拍重复写不会重新触发。 */
    if (bus_ok && cmd->goal_seq != rt->seen_goal_seq) {
        rt->seen_goal_seq = cmd->goal_seq;
        if (cmd->goal <= CIA402_GOAL_QUICK_STOP) {
            rt->fsm.goal = (cia402_goal_t)cmd->goal;
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT, "状态机目标：%s。",
                            cia402_goal_name(rt->fsm.goal));
        }
        rt->stall_ms = 0;
    }
    if (!bus_ok) {
        rt->fsm.goal = CIA402_GOAL_SWITCH_ON_DISABLED;
        rt->hold_position = 1;
        rt->held_position = actual;
    } else if (frame_ok && state == CIA402_FAULT && rt->last_state != CIA402_FAULT) {
        rt->fsm.goal = CIA402_GOAL_SWITCH_ON_DISABLED;
    }
    if (cmd->fault_reset_seq != rt->seen_fault_seq) {
        rt->seen_fault_seq = cmd->fault_reset_seq;
        cia402_request_fault_reset(&rt->fsm);
        rt->stall_ms = 0;
        lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT, "故障复位：控制字 bit7 先置位再清零。");
    }
    rt->fsm.halt = cmd->halt ? 1 : 0;
    if (cmd->mode != LC402_MODE_PP) {
        rt->fsm.pp_new_setpoint = 0;
        rt->pp_phase = 0;
        rt->pp_sent = 0;
    }
    if (cmd->param_seq != rt->seen_param_seq) {
        rt->seen_param_seq = cmd->param_seq;
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "参数确认：模式 %d，0x607A=%d（%s），0x60FF=%d（%s），0x6071=%d（%s），0x6081=%d（%s）。",
                        cmd->mode, cmd->target_position,
                        lc402_mode_setpoint(cmd->mode, 0x607A) && rt->off_tp >= 0 ? "下发" : "不下发",
                        cmd->target_velocity,
                        lc402_mode_setpoint(cmd->mode, 0x60FF) && rt->off_tv >= 0 ? "下发" : "不下发",
                        (int)cmd->target_torque,
                        lc402_mode_setpoint(cmd->mode, 0x6071) && rt->off_tt >= 0 ? "下发" : "不下发",
                        cmd->profile_velocity,
                        lc402_mode_setpoint(cmd->mode, 0x6081) ? "SDO" : "不下发");
    }

    /* Cyclic modes generate the setpoint in the master. Without DC the drive
       must not be switched into them, and a mapped setpoint must not move. */
    request_mode = cmd->mode;
    if (!lc402_mode_ok(request_mode) || (!rt->use_dc && lc402_mode_needs_dc(request_mode))) {
        if (lc402_mode_needs_dc(cmd->mode) && !rt->use_dc && !rt->logged_nodc) {
            rt->logged_nodc = 1;
            lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                            "没有分布时钟，不把 0x6060 写成 %d，也不下发该模式的设定。", cmd->mode);
        }
        request_mode = 0;
    } else {
        rt->logged_nodc = 0;
    }
    service_mode_sdo(rt, slave_state.al_state == 0x08, state, request_mode, elapsed_ms);
    if (rt->off_mo >= 0) {
        mode = request_mode;
    } else if (request_mode != 0 && rt->mode_checked && rt->mode_applied == (int8_t)request_mode) {
        mode = request_mode;
    } else if ((state == CIA402_OPERATION_ENABLED || state == CIA402_QUICK_STOP_ACTIVE)
               && lc402_mode_ok(rt->mode_applied)) {
        mode = rt->mode_applied;
    } else {
        mode = 0;
    }
    use_pos = lc402_mode_setpoint(mode, 0x607A) && rt->off_tp >= 0;
    use_vel = lc402_mode_setpoint(mode, 0x60FF) && rt->off_tv >= 0;
    use_trq = lc402_mode_setpoint(mode, 0x6071) && rt->off_tt >= 0;
    prev_state = rt->last_state;
    if (state != rt->last_state) {
        state_changed = 1;
        rt->stall_ms = 0;
        if (state == CIA402_OPERATION_ENABLED && rt->last_state != CIA402_OPERATION_ENABLED) {
            rt->held_position = actual;
            rt->hold_position = 1;
            rt->seen_target_seq = cmd->target_seq;
            rt->seen_pp_seq = cmd->pp_trigger_seq;
            rt->seen_planner_seq = cmd->planner_seq;
            rt->seen_hw_stop_seq = cmd->hw_stop_seq;
            rt->pp_phase = 0;
            rt->pp_sent = 0;
            rt->fsm.pp_new_setpoint = 0;
            rt->traj_vel = 0;
            rt->traj_acc = 0;
            traj_planner_cancel(&rt->traj, actual);
            handwheel_sync(&rt->hw, actual);
            rt->hw_origin_gui = cmd->hw_demand;
            rt->hw_origin_cmd = actual;
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "进入运行使能，目标位置先锁在实际位置 %d。再次确认后才跟踪 0x607A。", actual);
        }
        rt->last_state = state;
    } else if (bus_ok
               && state != CIA402_NOT_READY_TO_SWITCH_ON
               && state != CIA402_FAULT_REACTION_ACTIVE
               && state != CIA402_FAULT
               && state != CIA402_UNKNOWN
               && !cia402_goal_reached(state, rt->fsm.goal)
               && rt->fsm.fault_reset_phase == 0
               && !rt->mode_block) {
        rt->stall_ms += elapsed_ms;
    }

    /* 规划器与手轮互斥：两者同时使能时本拍都不走，避免两条 0x607A 路径抢写。
       规划器限制可随时更新，但只有 planner_seq 变化才调用 plan()。
       手轮 vmax/amax 当场生效，每拍按当前 demand 重规划一步。
       离开对应页、halt、失能或总线失效会取消并保持。 */
    planner_on = cmd->planner_enable && mode == LC402_MODE_CSP && !cmd->hw_enable;
    hw_on = cmd->hw_enable && mode == LC402_MODE_CSP && !cmd->planner_enable;
    if (cmd->planner_abort_seq != rt->seen_planner_abort) {
        rt->seen_planner_abort = cmd->planner_abort_seq;
        if (rt->traj.running) {
            traj_planner_cancel(&rt->traj, rt->held_position);
            rt->traj_vel = 0.0;
            rt->traj_acc = 0.0;
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "位置规划已停止，保持指令位置 %d。", rt->held_position);
        }
    }
    if (rt->planner_was_enable && !planner_on) {
        if (rt->traj.running) {
            traj_planner_cancel(&rt->traj, rt->held_position);
        } else {
            traj_planner_cancel(&rt->traj, rt->held_position);
        }
        rt->traj_vel = 0.0;
        rt->traj_acc = 0.0;
        rt->hold_position = 1;
        rt->csp_acc = 0;
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "离开位置规划页，0x607A 先保持当前位置。");
    }
    rt->planner_was_enable = planner_on;
    if (rt->traj.running && (state != CIA402_OPERATION_ENABLED || !bus_ok || cmd->halt)) {
        int32_t hold = (!bus_ok || state != CIA402_OPERATION_ENABLED) ? actual : rt->held_position;
        traj_planner_cancel(&rt->traj, hold);
        rt->held_position = hold;
        rt->traj_vel = 0.0;
        rt->traj_acc = 0.0;
        if (!bus_ok || state != CIA402_OPERATION_ENABLED) {
            rt->hold_position = 1;
        }
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "位置规划已取消，保持位置 %d。", hold);
    }

    if (rt->hw_was_enable && !hw_on) {
        hw_reorigin(rt, rt->held_position, cmd->hw_demand);
        rt->hold_position = 1;
        rt->csp_acc = 0;
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "离开虚拟手轮页，0x607A 先保持当前位置。");
    }
    if (!rt->hw_was_enable && hw_on) {
        hw_reorigin(rt, rt->held_position, cmd->hw_demand);
        rt->hold_position = 0;
        rt->csp_acc = 0;
        rt->seen_hw_stop_seq = cmd->hw_stop_seq;
        lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                        "进入虚拟手轮，指令位置锁在 %d，等待转动圆盘。", rt->held_position);
    }
    rt->hw_was_enable = hw_on;
    if (hw_on && (state != CIA402_OPERATION_ENABLED || !bus_ok || cmd->halt)) {
        int32_t hold = (!bus_ok || state != CIA402_OPERATION_ENABLED) ? actual : rt->held_position;
        int moving = (rt->hw.vel != 0.0 || rt->hw.stopping
                      || rt->hw.demand != (int64_t)hold);
        hw_reorigin(rt, hold, cmd->hw_demand);
        rt->held_position = hold;
        if (!bus_ok || state != CIA402_OPERATION_ENABLED) {
            rt->hold_position = 1;
        }
        if (moving) {
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "虚拟手轮已取消，保持位置 %d。", hold);
        }
    }

    if (planner_on) {
        if (cmd->target_seq != rt->seen_target_seq) {
            rt->seen_target_seq = cmd->target_seq;
        }
        if (rt->jog_was) {
            rt->jog_was = 0;
            rt->csp_acc = 0;
        }
        if (cmd->planner_seq != rt->seen_planner_seq) {
            rt->seen_planner_seq = cmd->planner_seq;
            if (state == CIA402_OPERATION_ENABLED && bus_ok && use_pos && !cmd->halt) {
                double dt = (double)rt->period_ns / 1000000000.0;
                int planned = traj_planner_plan(&rt->traj, (double)rt->held_position, rt->traj_vel,
                                                rt->traj_acc, cmd->planner_target,
                                                (double)cmd->planner_vmax, (double)cmd->planner_amax,
                                                (double)cmd->planner_jmax, dt, (int)cmd->planner_pref);
                if (!planned || rt->traj.shape == TRAJ_SHAPE_FAILED) {
                    rt->traj_vel = 0.0;
                    rt->traj_acc = 0.0;
                    lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                                    "位置规划失败：%s。保持 %d。", rt->traj.reason, rt->held_position);
                } else if (rt->traj.shape == TRAJ_SHAPE_HOLD) {
                    rt->traj_vel = 0.0;
                    rt->traj_acc = 0.0;
                    lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT, "位置规划：%s。", rt->traj.reason);
                } else {
                    rt->hold_position = 0;
                    lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                                    "位置规划开始，目标 %d，轮廓 %d，vmax=%d amax=%d jmax=%d。%s",
                                    cmd->planner_target, rt->traj.shape, cmd->planner_vmax,
                                    cmd->planner_amax, cmd->planner_jmax, rt->traj.reason);
                }
            } else {
                lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                                "位置规划未执行：需要运行使能、CSP，并且过程数据正常。");
            }
        }
        if (rt->traj.running && state == CIA402_OPERATION_ENABLED && bus_ok && use_pos && !cmd->halt) {
            int32_t pos;
            double vel = 0.0;
            double acc = 0.0;
            if (traj_planner_sample(&rt->traj, &pos, &vel, &acc)) {
                rt->held_position = pos;
                rt->traj_vel = vel;
                rt->traj_acc = acc;
            } else {
                rt->held_position = rt->traj.target;
                rt->traj_vel = 0.0;
                rt->traj_acc = 0.0;
            }
        } else if (!rt->traj.running) {
            rt->traj_vel = 0.0;
            rt->traj_acc = 0.0;
        }
    } else if (hw_on) {
        int32_t hw_pos;
        int was_stopping;
        double dt;

        if (cmd->target_seq != rt->seen_target_seq) {
            rt->seen_target_seq = cmd->target_seq;
        }
        if (rt->jog_was) {
            rt->jog_was = 0;
            rt->csp_acc = 0;
        }
        if (cmd->hw_stop_seq != rt->seen_hw_stop_seq) {
            rt->seen_hw_stop_seq = cmd->hw_stop_seq;
            if (state == CIA402_OPERATION_ENABLED && bus_ok && use_pos && !cmd->halt) {
                handwheel_request_stop(&rt->hw);
                lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                                "虚拟手轮停止并保持，按最大加速度减速，停稳后放弃剩余滞后。");
            }
        }
        if (state == CIA402_OPERATION_ENABLED && bus_ok && use_pos && !cmd->halt) {
            rt->hold_position = 0;
            was_stopping = rt->hw.stopping;
            if (!was_stopping) {
                handwheel_set_demand(&rt->hw, hw_mapped_demand(rt, cmd->hw_demand));
            }
            dt = (double)rt->period_ns / 1000000000.0;
            handwheel_step(&rt->hw, (double)cmd->hw_vmax, (double)cmd->hw_amax, dt, &hw_pos);
            rt->held_position = hw_pos;
            if (was_stopping && !rt->hw.stopping) {
                rt->hw_origin_gui = cmd->hw_demand;
                rt->hw_origin_cmd = hw_pos;
                lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                                "虚拟手轮已停止并保持在 %d，已放弃剩余滞后。", hw_pos);
            }
        }
    } else if (cmd->planner_enable && cmd->hw_enable && mode == LC402_MODE_CSP) {
        /* 界面不应同时打开两页；若指令里两者都为 1，保持当前位置，不要落入点动/匀速靠近。 */
        if (rt->jog_was) {
            rt->jog_was = 0;
            rt->csp_acc = 0;
        }
    } else {
        if (cmd->target_seq != rt->seen_target_seq) {
            rt->seen_target_seq = cmd->target_seq;
            rt->hold_position = 0;
            rt->csp_acc = 0;
            if (mode != LC402_MODE_CSP) {
                rt->held_position = cmd->target_position;
            }
            if (mode == LC402_MODE_PP && state == CIA402_OPERATION_ENABLED && bus_ok && use_pos) {
                rt->held_position = cmd->target_position;
                arm_pp(rt, statusword);
                armed_pp = 1;
                lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                                "PP 新设定点，0x607A=%d，0x6081=%d，控制字 bit4。",
                                cmd->target_position, cmd->profile_velocity);
            }
        }
        jogging = (cmd->jog == 1 || cmd->jog == -1);
        jspeed = jogging ? confirmed_speed(cmd) : 0;
        if (jogging && jspeed > 0 && state == CIA402_OPERATION_ENABLED && bus_ok
            && mode == LC402_MODE_CSP && use_pos) {
            int32_t aim = cmd->jog > 0 ? 2147483647 : (-2147483647 - 1);
            rt->hold_position = 0;
            rt->held_position = csp_approach(rt, rt->held_position, aim, jspeed);
            rt->jog_was = 1;
        } else {
            if (rt->jog_was) {
                rt->jog_was = 0;
                rt->hold_position = 1;
                rt->held_position = actual;
                rt->csp_acc = 0;
            }
            if (rt->hold_position) {
                rt->held_position = actual;
                rt->csp_acc = 0;
            } else if (mode == LC402_MODE_CSP && state == CIA402_OPERATION_ENABLED && bus_ok && use_pos) {
                rt->held_position = csp_approach(rt, rt->held_position, cmd->target_position, cmd->profile_velocity);
            }
        }
    }

    if (cmd->pp_trigger_seq != rt->seen_pp_seq && state == CIA402_OPERATION_ENABLED && bus_ok
        && mode == LC402_MODE_PP && use_pos) {
        rt->seen_pp_seq = cmd->pp_trigger_seq;
        if (!armed_pp) {
            rt->held_position = cmd->target_position;
            arm_pp(rt, statusword);
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "PP 触发定位，0x607A=%d，0x6081=%d。", cmd->target_position, cmd->profile_velocity);
        }
    } else if (cmd->pp_trigger_seq != rt->seen_pp_seq) {
        rt->seen_pp_seq = cmd->pp_trigger_seq;
    }
    if (mode == LC402_MODE_PP) {
        run_pp(rt, statusword, elapsed_ms);
    }

    rt->fsm.pp_change_immediately = (mode == LC402_MODE_PP && cmd->pp_change_immediately && rt->fsm.pp_new_setpoint) ? 1 : 0;

    /* 真正的 CiA402 转移在 cia402_controlword()：一次调用只发一条控制字，
       驱动器走一步后下一拍再用新的 0x6041。故障复位脉冲优先于普通转移。
       mode_block 时若尚未使能/故障，只是临时把目标改成断开电压，算完控制字
       后恢复 saved_goal，避免把界面请求丢掉。 */
    saved_goal = rt->fsm.goal;
    if (rt->mode_block
        && state != CIA402_OPERATION_ENABLED
        && state != CIA402_QUICK_STOP_ACTIVE
        && state != CIA402_FAULT
        && state != CIA402_FAULT_REACTION_ACTIVE) {
        rt->fsm.goal = CIA402_GOAL_SWITCH_ON_DISABLED;
        if (saved_goal != CIA402_GOAL_SWITCH_ON_DISABLED
            && saved_goal != CIA402_GOAL_QUICK_STOP
            && !rt->mode_block_logged) {
            rt->mode_block_logged = 1;
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "0x6061 还不是 %d，控制字保持断开电压。", request_mode);
        }
    } else if (!rt->mode_block) {
        rt->mode_block_logged = 0;
    }
    if (!bus_ok) {
        controlword = 0x0000u;
    } else if (!frame_ok) {
        controlword = rt->held_controlword;
    } else {
        controlword = cia402_controlword(&rt->fsm, state, elapsed_ms);
    }
    rt->fsm.goal = saved_goal;
    rt->held_controlword = controlword;
    if (rt->fsm.pp_new_setpoint && (controlword & 0x0010u) != 0) {
        rt->pp_sent = 1;
    }
    if (state_changed && (frame_ok || rt->have_sample)) {
        if (state == CIA402_FAULT || state == CIA402_FAULT_REACTION_ACTIVE) {
            lc402_log_write(rt->shm, LC402_LOG_ERR, LC402_LOG_RT,
                            "CiA402 %s -> %s，状态字 0x%04X，控制字 0x%04X，错误码 0x%04X。",
                            cia402_state_name(prev_state), cia402_state_name(state), statusword, controlword,
                            rt->latched_error);
        } else {
            lc402_log_write(rt->shm, LC402_LOG_INFO, LC402_LOG_RT,
                            "CiA402 %s -> %s，状态字 0x%04X，控制字 0x%04X。",
                            cia402_state_name(prev_state), cia402_state_name(state), statusword, controlword);
        }
    }

    /* 把本拍控制字和设定写入域镜像。运行使能且 bus_ok 才下发跟踪值；
       其它状态若本帧有效，则 0x607A 钉在实际位置，速度/转矩写 0。 */
    write_pdo(rt->pd, rt->off_cw, rt->bits_cw ? rt->bits_cw : 16, 0, controlword);
    if (rt->off_mo >= 0 && mode != 0) {
        write_pdo(rt->pd, rt->off_mo, rt->bits_mo ? rt->bits_mo : 8, 1, mode);
    }
    if (use_vel) {
        velocity_out = cmd->target_velocity;
        if (jogging && jspeed > 0) {
            velocity_out = (int32_t)cmd->jog * jspeed;
        }
    }
    if (slave_state.al_state == 0x08 && lc402_mode_setpoint(mode, 0x6081)) {
        update_profile_velocity(rt, cmd->profile_velocity);
    }
    write_aux_objects(rt, cmd, mode);
    if (state == CIA402_OPERATION_ENABLED && bus_ok) {
        if (rt->off_tp >= 0) {
            write_pdo(rt->pd, rt->off_tp, rt->bits_tp ? rt->bits_tp : 32, 1, use_pos ? rt->held_position : actual);
        }
        if (rt->off_tv >= 0) {
            write_pdo(rt->pd, rt->off_tv, rt->bits_tv ? rt->bits_tv : 32, 1, use_vel ? velocity_out : 0);
        }
        if (rt->off_tt >= 0) {
            write_pdo(rt->pd, rt->off_tt, rt->bits_tt ? rt->bits_tt : 16, 1, use_trq ? cmd->target_torque : 0);
        }
    } else if (frame_ok) {
        if (rt->off_tp >= 0) {
            write_pdo(rt->pd, rt->off_tp, rt->bits_tp ? rt->bits_tp : 32, 1, actual);
        }
        if (rt->off_tv >= 0) {
            write_pdo(rt->pd, rt->off_tv, rt->bits_tv ? rt->bits_tv : 32, 1, 0);
        }
        if (rt->off_tt >= 0) {
            write_pdo(rt->pd, rt->off_tt, rt->bits_tt ? rt->bits_tt : 16, 1, 0);
        }
    }

    /* 界面心跳超时只改 fsm.goal。本拍控制字已经算完并写入镜像，
       快速停止从下一拍的 cia402_controlword() 才变成 0x0002。 */
    if (cmd->heartbeat_ms != 0) {
        uint32_t now = mono_ms();
        uint32_t age = now - cmd->heartbeat_ms;
        if (age > 2000u && state == CIA402_OPERATION_ENABLED) {
            rt->fsm.goal = CIA402_GOAL_QUICK_STOP;
            set_detail(st, "界面心跳丢失，已下发快速停止。");
            if (!rt->logged_hb) {
                rt->logged_hb = 1;
                lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT, "界面心跳丢失，已下发快速停止。");
            }
        } else if (age < 1000u) {
            rt->logged_hb = 0;
        }
    }

    /* CSP/CSV/CST 依赖分布时钟：先对齐参考时钟和从站时钟，再排队发送过程数据。 */
    if (rt->use_dc) {
        ecrt_master_sync_reference_clock_to(rt->master, now_ns);
        ecrt_master_sync_slave_clocks(rt->master);
    }
    ecrt_domain_queue(rt->domain);
    ecrt_master_send(rt->master);

    st->al_state = slave_state.al_state;
    st->statusword = statusword;
    st->controlword = controlword;
    st->error_code = rt->off_ec >= 0 ? (uint16_t)read_pdo(rt->pd, rt->off_ec, rt->bits_ec ? rt->bits_ec : 16, 0) : 0;
    st->cia_state = (uint16_t)state;
    st->slaves_responding = master_state.slaves_responding;
    st->actual_position = actual;
    st->actual_velocity = rt->off_av >= 0 ? read_pdo(rt->pd, rt->off_av, rt->bits_av ? rt->bits_av : 32, 1) : 0;
    st->target_position = rt->held_position;
    st->target_velocity = velocity_out;
    if (planner_on) {
        st->planner_active = rt->traj.running ? 1 : 0;
        st->planner_shape = (uint8_t)rt->traj.shape;
        st->planner_cmd_vel = (int32_t)(rt->traj_vel >= 0.0 ? rt->traj_vel + 0.5 : rt->traj_vel - 0.5);
        st->planner_remaining = rt->traj.target - rt->held_position;
        snprintf(st->planner_reason, sizeof st->planner_reason, "%s", rt->traj.reason);
    } else {
        st->planner_active = 0;
        st->planner_shape = TRAJ_SHAPE_IDLE;
        st->planner_cmd_vel = 0;
        st->planner_remaining = 0;
        st->planner_reason[0] = '\0';
    }
    if (hw_on) {
        double v = rt->hw.vel;
        st->hw_active = 1;
        st->hw_lag = rt->hw.demand - (int64_t)rt->held_position;
        if (v >= 2147483647.0) {
            st->hw_cmd_vel = 2147483647;
        } else if (v <= -2147483648.0) {
            st->hw_cmd_vel = -2147483647 - 1;
        } else {
            st->hw_cmd_vel = (int32_t)(v >= 0.0 ? v + 0.5 : v - 0.5);
        }
    } else {
        st->hw_active = 0;
        st->hw_lag = 0;
        st->hw_cmd_vel = 0;
    }
    st->actual_torque = rt->off_tq >= 0 ? (int16_t)read_pdo(rt->pd, rt->off_tq, rt->bits_tq ? rt->bits_tq : 16, 1) : 0;
    st->target_torque = use_trq ? cmd->target_torque : 0;
    if (rt->off_md >= 0) {
        st->mode_display = (int8_t)read_pdo(rt->pd, rt->off_md, rt->bits_md ? rt->bits_md : 8, 1);
    } else if (rt->mode_seen_valid) {
        st->mode_display = rt->mode_seen;
    } else {
        st->mode_display = 0;
    }
    st->mode_command = (int8_t)cmd->mode;
    st->mode_via_sdo = (rt->off_mo < 0 && rt->mode_read_req) ? 1 : 0;
    st->wc_complete = domain_state.wc_state == EC_WC_COMPLETE;
    st->link_up = master_state.link_up ? 1 : 0;
    st->online = slave_state.online ? 1 : 0;
    st->master_active = 1;
    st->pdo_map = rt->pdo_map;
    /* timed_out 只表示 CiA402 状态 2 秒未走到目标，供界面显示；
       不改控制字、也不取消规划。周期落后的统计在 run_master()。 */
    st->timed_out = rt->stall_ms > 2000u;
    st->cycle += 1;
    if (st->timed_out) {
        set_detail(st, "CiA402 状态在 2 秒内没有按控制字切换。");
        if (!rt->logged_timeout) {
            rt->logged_timeout = 1;
            lc402_log_write(rt->shm, LC402_LOG_WARN, LC402_LOG_RT,
                            "状态停在%s，2 秒内没有走到%s。", cia402_state_name(state), cia402_goal_name(rt->fsm.goal));
        }
    } else {
        rt->logged_timeout = 0;
        if (!master_state.link_up) {
            set_detail(st, "网口链路 DOWN。接上伺服后再扫描。");
        } else if (!slave_state.online) {
            set_detail(st, "从站不在线。核对站号、厂商号和产品号。");
        } else if (slave_state.al_state != 0x08) {
            set_detail(st, "从站尚未进入 OP。");
        } else if (!frame_ok) {
            set_detail(st, "过程数据短时丢失，仍保持上一拍控制字。");
        } else if (state == CIA402_FAULT || state == CIA402_FAULT_REACTION_ACTIVE) {
            uint16_t err = rt->off_ec >= 0
                ? (uint16_t)read_pdo(rt->pd, rt->off_ec, rt->bits_ec ? rt->bits_ec : 16, 0) : 0;
            if (err != 0) {
                rt->latched_error = err;
            }
            snprintf(st->detail, sizeof st->detail, "驱动器故障，状态字 0x%04X，错误码 0x%04X。点故障复位。",
                     statusword, rt->latched_error ? rt->latched_error : err);
        } else if (rt->mode_block) {
            if (rt->mode_give_up) {
                snprintf(st->detail, sizeof st->detail, "0x6061 = %d，没有变成 %d。换回当前模式，或重新启动。",
                         (int)rt->mode_seen, request_mode);
            } else if (state != CIA402_SWITCH_ON_DISABLED) {
                if (rt->mode_checked && rt->mode_applied != (int8_t)request_mode) {
                    set_detail(st, "要改模式，先点断开电压，回到未使能。");
                } else {
                    set_detail(st, "等回到未使能后，用 SDO 确认 0x6060。");
                }
            } else if (rt->mode_phase == 1) {
                snprintf(st->detail, sizeof st->detail, "未使能，正在用 SDO 写 0x6060 = %d。", (int)rt->mode_inflight);
            } else if (rt->mode_phase == 2) {
                set_detail(st, "未使能，正在读 0x6061。");
            } else {
                set_detail(st, "未使能，等待写 0x6060。");
            }
        } else if (rt->fsm.goal == CIA402_GOAL_OPERATION && state == CIA402_OPERATION_ENABLED) {
            rt->latched_error = 0;
            if (!rt->use_dc && lc402_mode_needs_dc(cmd->mode)) {
                set_detail(st, "运行使能，但没有分布时钟，周期同步模式没有写入 0x6060。");
            } else if (jogging && jspeed > 0 && cmd->mode == LC402_MODE_CSP && use_pos) {
                snprintf(st->detail, sizeof st->detail, "CSP 点动，按 0x6081 = %d 计数/秒插补 0x607A。松开后停在实际位置。", jspeed);
            } else if (jogging && cmd->mode == LC402_MODE_CSV && !use_vel) {
                set_detail(st, "CSV 点动没有发出。当前 PDO 没有目标速度 0x60FF。");
            } else if (jogging && jspeed > 0 && cmd->mode == LC402_MODE_CSV && use_vel) {
                snprintf(st->detail, sizeof st->detail, "CSV 点动，0x60FF = %d。松开后回到已确认的目标速度。", (int)cmd->jog * jspeed);
            } else if (cmd->mode == LC402_MODE_CSP && !use_pos) {
                set_detail(st, "运行使能。当前 PDO 没有 0x607A，CSP 位置不会下发。");
            } else if (cmd->planner_enable && cmd->mode == LC402_MODE_CSP) {
                if (rt->traj.running) {
                    set_detail(st, "运行使能。位置规划正在按轮廓下发 0x607A。");
                } else if (rt->traj.shape == TRAJ_SHAPE_FAILED) {
                    set_detail(st, "运行使能。位置规划失败，已保持指令位置。");
                } else {
                    set_detail(st, "运行使能。位置规划页已锁定 CSP，等待下发终末位置。");
                }
            } else if (cmd->hw_enable && cmd->mode == LC402_MODE_CSP) {
                if (rt->hw.stopping) {
                    set_detail(st, "运行使能。虚拟手轮正在减速并保持。");
                } else if (rt->hw.vel != 0.0 || st->hw_lag != 0) {
                    set_detail(st, "运行使能。虚拟手轮正在按梯形限制跟随，限速时允许滞后。");
                } else {
                    set_detail(st, "运行使能。虚拟手轮页已锁定 CSP，转动圆盘才会运动。");
                }
            } else if (cmd->mode == LC402_MODE_CSP && rt->hold_position) {
                set_detail(st, "运行使能。CSP 先保持实际位置。确认目标位置后，按 0x6081 插补 0x607A。");
            } else if (cmd->mode == LC402_MODE_CSP) {
                set_detail(st, "运行使能。CSP 正在按 0x6081 靠近 0x607A。");
            } else if (cmd->mode == LC402_MODE_CSV && !use_vel) {
                set_detail(st, "运行使能。当前 PDO 没有 0x60FF，CSV 目标速度不会下发。");
            } else if (cmd->mode == LC402_MODE_CSV) {
                set_detail(st, "运行使能。CSV 目标速度写在 0x60FF。");
            } else if (cmd->mode == LC402_MODE_CST && !use_trq) {
                set_detail(st, "运行使能。当前 PDO 没有 0x6071，CST 目标转矩不会下发。");
            } else if (cmd->mode == LC402_MODE_CST) {
                set_detail(st, "运行使能。CST 目标转矩写在 0x6071。");
            } else if (cmd->mode == LC402_MODE_PP && !use_pos) {
                set_detail(st, "运行使能。当前 PDO 没有 0x607A，PP 目标位置不会下发。");
            } else if (cmd->mode == LC402_MODE_PP) {
                set_detail(st, "运行使能。PP 先停在当前位置。确认参数或点触发定位后，按 0x607A 和 0x6081 走。");
            } else {
                set_detail(st, "运行使能。");
            }
        } else if (rt->latched_error != 0) {
            snprintf(st->detail, sizeof st->detail, "已离开故障，上次错误码 0x%04X。", rt->latched_error);
        } else {
            set_detail(st, cia402_state_name(state));
        }
    }
}

/* 默认入口的主循环。初始化顺序与关闭路径见文件头。未配置时每 20 ms 回写一次
   status；已配置后按 period_ns 对齐。周期一旦落后，只对齐到最近的未来拍并记
   日志，本身不下发断开电压；若因此过程数据连续中断满 200 ms，才由
   cyclic_once() 把控制字写成 0x0000。 */
static int run_master(void)
{
    lc402_shm_t *shm;
    RtCtx rt;
    lc402_status_t status;
    lc402_command_t cmd;
    struct timespec wakeup;
    uint64_t last_wake_ns = 0;
    uint64_t acc_ns = 0;
    uint32_t applied = 0;
    int configured = 0;
    int have_cmd = 0;
    int stopped_by_signal = 0;

    install_signals();

    shm = open_shm();
    if (!shm) {
        return 1;
    }
    if (claim_rt(shm) != 0) {
        return 1;
    }
    memset(&rt, 0, sizeof rt);
    rt.shm = shm;
    traj_planner_init(&rt.traj);
    handwheel_init(&rt.hw);
    memset(&status, 0, sizeof status);
    memset(&cmd, 0, sizeof cmd);
    set_detail(&status, "等待界面写入从站和 PDO 配置。");
    publish(shm, &status);
    lc402_log_write(shm, LC402_LOG_INFO, LC402_LOG_RT, "周期进程启动，等待 PDO 配置。");

    /* 锁页需要 CAP_IPC_LOCK。与 SCHED_FIFO 一样，失败只告警。 */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        fprintf(stderr, "mlockall: %s\n", strerror(errno));
        lc402_log_write(shm, LC402_LOG_WARN, LC402_LOG_RT, "mlockall 失败：%s。", strerror(errno));
    }

    clock_gettime(CLOCK_MONOTONIC, &wakeup);
    while (!g_stop && !__atomic_load_n(&shm->shutdown_request, __ATOMIC_ACQUIRE)) {
        struct timespec now;
        uint64_t now_ns;
        uint64_t scheduled_ns;
        uint64_t elapsed_ns;
        uint32_t elapsed_ms;
        uint32_t cfg_seq;

        /* config.seq 变为新的偶数且 magic 匹配时重建主站：先 send_disable、
           退出 FIFO、释放主站，等从站回到 PREOP，再 configure()；成功后重新
           打开 SCHED_FIFO。 */
        cfg_seq = __atomic_load_n(&shm->config.seq, __ATOMIC_ACQUIRE);
        if ((cfg_seq & 1u) == 0u && cfg_seq != 0u && cfg_seq != applied) {
            lc402_config_t cfg;
            if (lc402_seq_load(&shm->config, &cfg, sizeof cfg)
                && cfg.magic == LC402_SHM_MAGIC && cfg.seq == cfg_seq) {
                if (configured) {
                    send_disable(&rt);
                    lc402_log_write(shm, LC402_LOG_INFO, LC402_LOG_RT,
                                    "收到新的 PDO。先断开电压并释放主站，等从站回到 PREOP，再写映射。");
                } else {
                    lc402_log_write(shm, LC402_LOG_INFO, LC402_LOG_RT,
                                    "收到配置。主站激活时先把从站停在 PREOP，写完映射再请求 OP。");
                }
                use_fifo(shm, 0);
                release_master(&rt);
                configured = configure(&rt, shm, &cfg, &status) == 0;
                applied = cfg.seq;
                status.config_applied = applied;
                status.master_active = configured ? 1 : 0;
                status.pdo_map = configured ? rt.pdo_map : 0;
                publish(shm, &status);
                if (!configured) {
                    release_master(&rt);
                }
                last_wake_ns = 0;
                acc_ns = 0;
                clock_gettime(CLOCK_MONOTONIC, &wakeup);
                if (configured && !g_stop && !__atomic_load_n(&shm->shutdown_request, __ATOMIC_ACQUIRE)) {
                    use_fifo(shm, 1);
                }
            }
        }
        if (g_stop || __atomic_load_n(&shm->shutdown_request, __ATOMIC_ACQUIRE)) {
            break;
        }
        if (!configured) {
            struct timespec deadline = timespec_add_ns(wakeup, 20000000u);
            if (wait_until(&deadline, shm)) {
                break;
            }
            wakeup = deadline;
            status.heartbeat_ms = mono_ms();
            publish(shm, &status);
            continue;
        }

        wakeup = timespec_add_ns(wakeup, rt.period_ns);
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (timespec_before(&wakeup, &now)) {
            uint64_t late_ns = timespec_ns(&now) - timespec_ns(&wakeup);
            uint32_t skipped = 0;
            /* 周期一旦落后，对齐到最近的未来拍，而不是再睡整整一个周期。
               否则过程数据会中断过久，触发 200 ms 断开电压的失效保护。 */
            while (timespec_before(&wakeup, &now) && skipped < 10000u) {
                wakeup = timespec_add_ns(wakeup, rt.period_ns);
                skipped++;
            }
            if (skipped >= 10000u) {
                wakeup = timespec_add_ns(now, rt.period_ns);
            }
            rt.overrun_count += skipped ? skipped : 1u;
            if (late_ns > rt.overrun_worst_ns) {
                rt.overrun_worst_ns = late_ns;
            }
            {
                uint64_t stamp = timespec_ns(&now);
                if (rt.overrun_log_ns == 0 || stamp - rt.overrun_log_ns >= 2000000000ull) {
                    lc402_log_write(shm, LC402_LOG_WARN, LC402_LOG_RT,
                                    "周期落后 %u µs，已对齐到下一拍（累计 %u 次，最大 %u µs）。",
                                    (unsigned)(late_ns / 1000u), rt.overrun_count,
                                    (unsigned)(rt.overrun_worst_ns / 1000u));
                    rt.overrun_log_ns = stamp;
                    rt.overrun_count = 0;
                    rt.overrun_worst_ns = 0;
                }
            }
        }
        if (wait_until(&wakeup, shm)) {
            break;
        }

        clock_gettime(CLOCK_MONOTONIC, &now);
        now_ns = timespec_ns(&now);
        scheduled_ns = timespec_ns(&wakeup);
        elapsed_ns = rt.period_ns;
        if (last_wake_ns != 0 && now_ns > last_wake_ns) {
            elapsed_ns = now_ns - last_wake_ns;
        }
        last_wake_ns = now_ns;
        acc_ns += elapsed_ns;
        elapsed_ms = (uint32_t)(acc_ns / 1000000ull);
        acc_ns %= 1000000ull;

        ecrt_master_application_time(rt.master, scheduled_ns);
        if (lc402_seq_load(&shm->command, &cmd, sizeof cmd)) {
            have_cmd = 1;
        } else if (!have_cmd) {
            memset(&cmd, 0, sizeof cmd);
        }
        cyclic_once(&rt, &status, &cmd, elapsed_ms, scheduled_ns);
        status.heartbeat_ms = mono_ms();
        status.config_applied = applied;
        publish(shm, &status);
    }

    stopped_by_signal = g_stop;
    if (configured) {
        send_disable(&rt);
    }
    use_fifo(shm, 0);
    release_master(&rt);
    status.master_active = 0;
    status.pdo_map = 0;
    set_detail(&status, "周期进程已退出。");
    publish(shm, &status);
    lc402_log_write(shm, LC402_LOG_INFO, LC402_LOG_RT, stopped_by_signal
                        ? "收到信号，已下发断开电压并释放主站。"
                        : "收到停止请求，已下发断开电压并释放主站。");
    release_rt_pid(shm);
    return 0;
}

/* --scan 只占用主站做一次邮箱扫描然后退出；默认入口才是周期循环。 */
int main(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "--scan") == 0) {
        uint16_t position = 0;
        lc402_shm_t *shm;
        if (argc >= 3) {
            position = (uint16_t)strtoul(argv[2], NULL, 10);
        }
        shm = open_shm();
        if (!shm) {
            return 1;
        }
        return lc402_scan_bus(shm, position) == 0 ? 0 : 1;
    }
    return run_master();
}
