#include "bus_scan.h"
#include "lc402_objects.h"
#include "pdo_parse.h"

#include <ecrt.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static void publish_scan(lc402_shm_t *shm, lc402_scan_t *scan)
{
    scan->magic = LC402_SHM_MAGIC;
    lc402_seq_store(&shm->scan, scan, sizeof(*scan));
}

static int upload(ec_master_t *master, uint16_t slave, uint16_t index, uint8_t sub,
                  uint8_t *buf, size_t cap, size_t *got, uint32_t *abort_code)
{
    size_t n = 0;
    uint32_t abort = 0;
    int ret = ecrt_master_sdo_upload(master, slave, index, sub, buf, cap, &n, &abort);
    if (got) {
        *got = ret < 0 ? 0 : n;
    }
    if (abort_code) {
        *abort_code = abort;
    }
    return ret;
}

static void name_entry(lc402_entry_t *entry)
{
    const char *known;
    if (entry->index == 0) {
        snprintf(entry->name, sizeof entry->name, "填充");
        return;
    }
    known = lc402_object_name(entry->index);
    if (known) {
        snprintf(entry->name, sizeof entry->name, "%s", known);
    } else {
        snprintf(entry->name, sizeof entry->name, "0x%04X", entry->index);
    }
}

static int find_group(const lc402_pdo_group_t *groups, int count, uint16_t index)
{
    int i;
    for (i = 0; i < count; ++i) {
        if (groups[i].index == index) {
            return i;
        }
    }
    return -1;
}

static void store_entries(lc402_pdo_group_t *group, const lc402_entry_t *entries, int count)
{
    int i;

    group->n_entries = (uint8_t)count;
    for (i = 0; i < count; ++i) {
        group->entries[i] = entries[i];
        name_entry(&group->entries[i]);
    }
}

/* Standard CoE mapping: every subindex is 4 bytes. Bit length 0 is an empty slot. */
static int parse_standard(const uint8_t raw[][8], const uint8_t *lens, unsigned nent,
                          lc402_entry_t *out, int cap)
{
    unsigned sub;
    int stored = 0;

    for (sub = 0; sub < nent; ++sub) {
        uint32_t mapping;
        if (lens[sub] != 4) {
            return -1;
        }
        mapping = (uint32_t)raw[sub][0]
            | ((uint32_t)raw[sub][1] << 8)
            | ((uint32_t)raw[sub][2] << 16)
            | ((uint32_t)raw[sub][3] << 24);
        if ((mapping & 0xFFu) == 0) {
            continue;
        }
        if (stored >= cap || !lc402_mapping_entry(mapping, &out[stored])) {
            return -1;
        }
        stored++;
    }
    return stored > 0 ? stored : -1;
}

/* 1 = group stored, 0 = object absent or not a closed map, -1 = mailbox did not answer. */
static int add_group_sdo(ec_master_t *master, uint16_t slave, uint16_t index,
                         lc402_pdo_group_t *groups, uint8_t *count)
{
    uint8_t buf[8];
    uint8_t raw[LC402_MAX_ENTRIES][8];
    uint8_t lens[LC402_MAX_ENTRIES];
    uint8_t blob[LC402_MAX_ENTRIES * 8];
    lc402_entry_t parsed[LC402_MAX_ENTRIES];
    size_t got = 0;
    size_t blob_len = 0;
    uint32_t abort = 0;
    unsigned nent;
    unsigned sub;
    int parsed_n = -1;
    lc402_pdo_group_t *group;
    int ret;

    if (*count >= LC402_MAX_GROUPS) {
        return 0;
    }
    if (find_group(groups, *count, index) >= 0) {
        return 0;
    }
    ret = upload(master, slave, index, 0, buf, sizeof buf, &got, &abort);
    if (ret < 0) {
        return abort == 0 ? -1 : 0;
    }
    if (got < 1) {
        return 0;
    }
    nent = buf[0];
    if (nent == 0 || nent > LC402_MAX_ENTRIES) {
        return 0;
    }
    memset(raw, 0, sizeof raw);
    memset(lens, 0, sizeof lens);
    for (sub = 1; sub <= nent; ++sub) {
        ret = upload(master, slave, index, (uint8_t)sub, buf, sizeof buf, &got, &abort);
        if (ret < 0 || got == 0 || got > sizeof buf) {
            /* An abort means this object is not a usable map. A timeout is a dead mailbox. */
            return (ret < 0 && abort == 0) ? -1 : 0;
        }
        memcpy(raw[sub - 1], buf, got);
        lens[sub - 1] = (uint8_t)got;
        if (blob_len + got > sizeof blob) {
            return 0;
        }
        memcpy(blob + blob_len, buf, got);
        blob_len += got;
    }

    parsed_n = parse_standard(raw, lens, nent, parsed, LC402_MAX_ENTRIES);
    if (parsed_n < 0) {
        parsed_n = lc402_parse_fixed_blob(blob, blob_len, parsed, LC402_MAX_ENTRIES);
    }
    if (parsed_n <= 0) {
        return 0;
    }
    group = &groups[*count];
    memset(group, 0, sizeof(*group));
    group->index = index;
    store_entries(group, parsed, parsed_n);
    snprintf(group->name, sizeof group->name, "0x%04X", index);
    *count += 1;
    return 1;
}

static void mark_assigned(lc402_pdo_group_t *groups, int count, uint16_t index)
{
    int found = find_group(groups, count, index);
    if (found >= 0) {
        groups[found].assigned = 1;
    }
}

static int read_assign(ec_master_t *master, uint16_t slave, uint16_t index,
                       uint16_t *out, int cap, int *count_out)
{
    uint8_t buf[8];
    size_t got = 0;
    uint32_t abort = 0;
    unsigned nsub;
    unsigned sub;
    int ret;

    *count_out = 0;
    ret = upload(master, slave, index, 0, buf, sizeof buf, &got, &abort);
    if (ret < 0 || got < 1) {
        return -1;
    }
    nsub = buf[0];
    if (got >= 2) {
        unsigned wide = EC_READ_U16(buf);
        if (wide > 0 && wide <= 16) {
            nsub = wide;
        }
    }
    for (sub = 1; sub <= nsub && *count_out < cap; ++sub) {
        uint16_t pdo;
        ret = upload(master, slave, index, (uint8_t)sub, buf, sizeof buf, &got, &abort);
        if (ret < 0 || got < 2) {
            break;
        }
        pdo = EC_READ_U16(buf);
        if (pdo == 0) {
            continue;
        }
        out[(*count_out)++] = pdo;
    }
    return 0;
}

static void add_from_sync(ec_master_t *master, const ec_slave_info_t *slave, int rx,
                          lc402_pdo_group_t *groups, uint8_t *count)
{
    uint8_t sm;
    uint8_t sm_count = slave->sync_count;

    if (sm_count > EC_MAX_SYNC_MANAGERS) {
        sm_count = EC_MAX_SYNC_MANAGERS;
    }
    for (sm = 0; sm < sm_count; ++sm) {
        ec_sync_info_t sync;
        unsigned pdo_i;
        unsigned n_pdos;
        memset(&sync, 0, sizeof sync);
        if (ecrt_master_get_sync_manager(master, slave->position, sm, &sync)) {
            continue;
        }
        if (rx && sync.dir != EC_DIR_OUTPUT) {
            continue;
        }
        if (!rx && sync.dir != EC_DIR_INPUT) {
            continue;
        }
        n_pdos = sync.n_pdos;
        if (n_pdos > 16) {
            n_pdos = 16;
        }
        for (pdo_i = 0; pdo_i < n_pdos; ++pdo_i) {
            ec_pdo_info_t pdo;
            unsigned entry_i;
            unsigned n_entries;
            uint8_t stored = 0;
            lc402_pdo_group_t *group;
            int existing;
            memset(&pdo, 0, sizeof pdo);
            if (ecrt_master_get_pdo(master, slave->position, sm, (uint16_t)pdo_i, &pdo)) {
                continue;
            }
            if (pdo.index == 0) {
                continue;
            }
            existing = find_group(groups, *count, pdo.index);
            if (existing >= 0) {
                groups[existing].assigned = 1;
                continue;
            }
            if (*count >= LC402_MAX_GROUPS) {
                return;
            }
            group = &groups[*count];
            memset(group, 0, sizeof(*group));
            group->index = pdo.index;
            group->assigned = 1;
            n_entries = pdo.n_entries;
            if (n_entries > LC402_MAX_ENTRIES) {
                n_entries = LC402_MAX_ENTRIES;
            }
            for (entry_i = 0; entry_i < n_entries; ++entry_i) {
                ec_pdo_entry_info_t entry;
                memset(&entry, 0, sizeof entry);
                if (ecrt_master_get_pdo_entry(master, slave->position, sm, (uint16_t)pdo_i,
                                              (uint16_t)entry_i, &entry)) {
                    break;
                }
                if (entry.bit_length == 0) {
                    continue;
                }
                group->entries[stored].index = entry.index;
                group->entries[stored].subindex = entry.subindex;
                group->entries[stored].bit_len = entry.bit_length;
                name_entry(&group->entries[stored]);
                stored++;
            }
            if (stored == 0) {
                memset(group, 0, sizeof(*group));
                continue;
            }
            group->n_entries = stored;
            snprintf(group->name, sizeof group->name, "0x%04X", pdo.index);
            *count += 1;
        }
    }
}

static void probe_range(ec_master_t *master, uint16_t slave, uint16_t first, uint16_t last,
                        lc402_pdo_group_t *groups, uint8_t *count, int *hard_fail)
{
    uint16_t index;
    for (index = first; index <= last; ++index) {
        int ret = add_group_sdo(master, slave, index, groups, count);
        if (ret < 0) {
            *hard_fail += 1;
            if (*hard_fail >= 3) {
                return;
            }
        }
    }
}

static void copy_slave(lc402_slave_brief_t *dst, const ec_slave_info_t *src)
{
    memset(dst, 0, sizeof(*dst));
    dst->position = src->position;
    dst->alias = src->alias;
    dst->vendor_id = src->vendor_id;
    dst->product_code = src->product_code;
    dst->revision = src->revision_number;
    dst->serial = src->serial_number;
    dst->al_state = src->al_state;
    dst->error_flag = src->error_flag;
    dst->present = 1;
    snprintf(dst->name, sizeof dst->name, "%s", src->name[0] ? src->name : "从站");
}

int lc402_scan_bus(lc402_shm_t *shm, uint16_t position)
{
    ec_master_t *master;
    ec_master_info_t info;
    lc402_scan_t *scan;
    unsigned i;
    int wait;
    int slave_index = -1;
    int hard_fail = 0;
    uint16_t rx_assign[8];
    uint16_t tx_assign[8];
    int n_rx_assign = 0;
    int n_tx_assign = 0;
    int rx_assign_ok;
    int tx_assign_ok;

    if (!shm) {
        return -1;
    }
    scan = (lc402_scan_t *)calloc(1, sizeof(*scan));
    if (!scan) {
        return -1;
    }
    {
        uint32_t pid = __atomic_load_n(&shm->rt_pid, __ATOMIC_ACQUIRE);
        if (lc402_rt_is_running(pid)) {
            snprintf(scan->detail, sizeof scan->detail,
                     "周期进程 pid %u 还占着主站。先停止周期，再扫描。", pid);
            scan->error = -1;
            publish_scan(shm, scan);
            lc402_log_write(shm, LC402_LOG_ERR, LC402_LOG_RT, "%s", scan->detail);
            fprintf(stderr, "%s\n", scan->detail);
            free(scan);
            return -1;
        }
    }
    lc402_log_write(shm, LC402_LOG_INFO, LC402_LOG_RT, "开始从站 %u 读取身份和 PDO 配置组。", position);

    master = ecrt_open_master(0);
    if (!master) {
        snprintf(scan->detail, sizeof scan->detail,
                 "打不开 IgH 主站 0。确认 ec_master 已加载，且没有别的程序占着主站。");
        scan->error = -1;
        publish_scan(shm, scan);
        lc402_log_write(shm, LC402_LOG_ERR, LC402_LOG_RT, "%s", scan->detail);
        fprintf(stderr, "%s\n", scan->detail);
        free(scan);
        return -1;
    }

    memset(&info, 0, sizeof info);
    for (wait = 0; wait < 40; ++wait) {
        struct timespec pause;
        if (ecrt_master(master, &info) < 0) {
            break;
        }
        if (!info.scan_busy) {
            break;
        }
        pause.tv_sec = 0;
        pause.tv_nsec = 100000000L;
        nanosleep(&pause, NULL);
    }

    if (info.slave_count == 0) {
        snprintf(scan->detail, sizeof scan->detail,
                 "主站上没有从站。检查网线和从站供电，确认链路是 UP。");
        publish_scan(shm, scan);
        lc402_log_write(shm, LC402_LOG_WARN, LC402_LOG_RT, "%s", scan->detail);
        fprintf(stderr, "%s\n", scan->detail);
        ecrt_release_master(master);
        free(scan);
        return 0;
    }

    for (i = 0; i < info.slave_count && scan->slave_count < LC402_MAX_SLAVES; ++i) {
        ec_slave_info_t slave;
        memset(&slave, 0, sizeof slave);
        if (ecrt_master_get_slave(master, (uint16_t)i, &slave) < 0) {
            continue;
        }
        copy_slave(&scan->slaves[scan->slave_count], &slave);
        if (slave.position == position || (uint16_t)i == position) {
            slave_index = (int)scan->slave_count;
        }
        scan->slave_count++;
    }
    if (slave_index < 0 && scan->slave_count > 0) {
        slave_index = 0;
        position = scan->slaves[0].position;
    }
    scan->selected = position;

    if (slave_index >= 0) {
        ec_slave_info_t slave;
        const lc402_slave_brief_t *brief = &scan->slaves[slave_index];
        memset(&slave, 0, sizeof slave);
        if (ecrt_master_get_slave(master, brief->position, &slave) == 0) {
            probe_range(master, slave.position, 0x1600, 0x1607, scan->rx, &scan->n_rx, &hard_fail);
            if (hard_fail < 3) {
                probe_range(master, slave.position, 0x1700, 0x1707, scan->rx, &scan->n_rx, &hard_fail);
            }
            if (hard_fail < 3) {
                probe_range(master, slave.position, 0x1A00, 0x1A07, scan->tx, &scan->n_tx, &hard_fail);
            }
            if (hard_fail < 3) {
                probe_range(master, slave.position, 0x1B00, 0x1B07, scan->tx, &scan->n_tx, &hard_fail);
            }
            rx_assign_ok = hard_fail < 3
                && read_assign(master, slave.position, 0x1C12, rx_assign, 8, &n_rx_assign) == 0;
            tx_assign_ok = hard_fail < 3
                && read_assign(master, slave.position, 0x1C13, tx_assign, 8, &n_tx_assign) == 0;
            if (rx_assign_ok) {
                for (i = 0; i < (unsigned)n_rx_assign; ++i) {
                    if (find_group(scan->rx, scan->n_rx, rx_assign[i]) < 0 && hard_fail < 3) {
                        if (add_group_sdo(master, slave.position, rx_assign[i], scan->rx, &scan->n_rx) < 0) {
                            hard_fail++;
                        }
                    }
                    mark_assigned(scan->rx, scan->n_rx, rx_assign[i]);
                }
                if (n_rx_assign > 0) {
                    scan->assigned_rx = rx_assign[0];
                }
            }
            if (tx_assign_ok) {
                for (i = 0; i < (unsigned)n_tx_assign; ++i) {
                    if (find_group(scan->tx, scan->n_tx, tx_assign[i]) < 0 && hard_fail < 3) {
                        if (add_group_sdo(master, slave.position, tx_assign[i], scan->tx, &scan->n_tx) < 0) {
                            hard_fail++;
                        }
                    }
                    mark_assigned(scan->tx, scan->n_tx, tx_assign[i]);
                }
                if (n_tx_assign > 0) {
                    scan->assigned_tx = tx_assign[0];
                }
            }
            add_from_sync(master, &slave, 1, scan->rx, &scan->n_rx);
            add_from_sync(master, &slave, 0, scan->tx, &scan->n_tx);
            if (scan->assigned_rx == 0) {
                for (i = 0; i < scan->n_rx; ++i) {
                    if (scan->rx[i].assigned) {
                        scan->assigned_rx = scan->rx[i].index;
                        break;
                    }
                }
            }
            if (scan->assigned_tx == 0) {
                for (i = 0; i < scan->n_tx; ++i) {
                    if (scan->tx[i].assigned) {
                        scan->assigned_tx = scan->tx[i].index;
                        break;
                    }
                }
            }
        }
    }

    if (scan->n_rx == 0 && scan->n_tx == 0) {
        snprintf(scan->detail, sizeof scan->detail,
                 "总线上 %u 个从站，站 %u 没有读到 PDO 组。从站需在 PREOP，邮箱才能返回 0x1600/0x1A00 映射。",
                 scan->slave_count, scan->selected);
    } else if (hard_fail >= 3) {
        snprintf(scan->detail, sizeof scan->detail,
                 "站 %u：邮箱中途无应答。Rx %u 组，Tx %u 组。已改用同步管理器里的 PDO。",
                 scan->selected, scan->n_rx, scan->n_tx);
    } else {
        snprintf(scan->detail, sizeof scan->detail,
                 "站 %u：Rx %u 组，Tx %u 组。分配 Rx 0x%04X，Tx 0x%04X。未闭合的固定组已丢弃。",
                 scan->selected, scan->n_rx, scan->n_tx,
                 scan->assigned_rx, scan->assigned_tx);
    }
    publish_scan(shm, scan);
    lc402_log_write(shm, scan->n_rx && scan->n_tx ? LC402_LOG_INFO : LC402_LOG_WARN,
                    LC402_LOG_RT, "%s", scan->detail);
    fprintf(stderr, "%s\n", scan->detail);
    ecrt_release_master(master);
    free(scan);
    return 0;
}
