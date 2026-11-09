#ifndef LC402_IPC_H
#define LC402_IPC_H

#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define LC402_SHM_NAME "/lc402_igh_lc10e"
/* Layout changed when rt_pid was added next to the shutdown flag. */
#define LC402_SHM_MAGIC 0x3343324Cu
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
    uint8_t reserved;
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
    uint8_t reserved[2];
    char detail[160];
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
    uint32_t shutdown_request;
    uint32_t rt_pid; /* cyclic lc402_rt only; 0 when that process has left */
    lc402_config_t config;
    lc402_command_t command;
    lc402_status_t status;
    lc402_scan_t scan;
    lc402_log_t log;
} lc402_shm_t;

static inline void lc402_seq_store(void *dst, const void *src, uint32_t bytes)
{
    uint32_t seq = __atomic_load_n((uint32_t *)dst, __ATOMIC_RELAXED);
    __atomic_store_n((uint32_t *)dst, seq + 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    memcpy((char *)dst + sizeof(uint32_t), (const char *)src + sizeof(uint32_t), bytes - sizeof(uint32_t));
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n((uint32_t *)dst, seq + 2u, __ATOMIC_RELEASE);
}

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
