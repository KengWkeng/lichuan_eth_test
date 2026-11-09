#ifndef LC402_OBJECTS_H
#define LC402_OBJECTS_H

#include <stdint.h>

/* CiA 402 objects this program can show or write.
   A setpoint is sent only when the selected mode uses it and the active PDO
   group actually maps it. 0x6081 is a mailbox object, not a PDO. */

#define LC402_MAP_CONTROLWORD (1u << 0)  /* 0x6040 Rx */
#define LC402_MAP_STATUSWORD  (1u << 1)  /* 0x6041 Tx */
#define LC402_MAP_MODE        (1u << 2)  /* 0x6060 Rx */
#define LC402_MAP_MODE_DISP   (1u << 3)  /* 0x6061 Tx */
#define LC402_MAP_POS_TARGET  (1u << 4)  /* 0x607A Rx */
#define LC402_MAP_POS_ACTUAL  (1u << 5)  /* 0x6064 Tx */
#define LC402_MAP_VEL_TARGET  (1u << 6)  /* 0x60FF Rx */
#define LC402_MAP_VEL_ACTUAL  (1u << 7)  /* 0x606C Tx */
#define LC402_MAP_TRQ_TARGET  (1u << 8)  /* 0x6071 Rx */
#define LC402_MAP_TRQ_ACTUAL  (1u << 9)  /* 0x6077 Tx */
#define LC402_MAP_ERROR       (1u << 10) /* 0x603F Tx */
#define LC402_MAP_VEL_MAX     (1u << 11) /* 0x607F Rx */
#define LC402_MAP_TRQ_POS     (1u << 12) /* 0x60E0 Rx */
#define LC402_MAP_TRQ_NEG     (1u << 13) /* 0x60E1 Rx */

#define LC402_MODE_PP  1
#define LC402_MODE_CSP 8
#define LC402_MODE_CSV 9
#define LC402_MODE_CST 10

static inline int lc402_mode_ok(int mode)
{
    return mode == LC402_MODE_PP || mode == LC402_MODE_CSP
        || mode == LC402_MODE_CSV || mode == LC402_MODE_CST;
}

/* Modes that generate the position or velocity inside the master need DC. */
static inline int lc402_mode_needs_dc(int mode)
{
    return mode == LC402_MODE_CSP || mode == LC402_MODE_CSV || mode == LC402_MODE_CST;
}

/* User setpoint for this mode. 0x6081 is downloaded by SDO, not PDO. */
static inline int lc402_mode_setpoint(int mode, uint16_t index)
{
    switch (index) {
    case 0x6040:
    case 0x6060:
        return lc402_mode_ok(mode);
    case 0x607A:
    case 0x6081:
        return mode == LC402_MODE_PP || mode == LC402_MODE_CSP;
    case 0x60FF:
        return mode == LC402_MODE_CSV;
    case 0x6071:
        return mode == LC402_MODE_CST;
    case 0x607F:
        return mode == LC402_MODE_CSP;
    default:
        return 0;
    }
}

/* Spin box on the motion form. State-machine bits are buttons, not boxes. */
static inline int lc402_mode_input(int mode, uint16_t index)
{
    switch (index) {
    case 0x607A:
    case 0x6081:
        return mode == LC402_MODE_PP || mode == LC402_MODE_CSP;
    case 0x60FF:
        return mode == LC402_MODE_CSV;
    case 0x6071:
        return mode == LC402_MODE_CST;
    default:
        return 0;
    }
}

static inline uint32_t lc402_mode_required_map(int mode)
{
    uint32_t map = LC402_MAP_CONTROLWORD | LC402_MAP_STATUSWORD;
    if (mode == LC402_MODE_PP || mode == LC402_MODE_CSP) {
        map |= LC402_MAP_POS_TARGET;
    } else if (mode == LC402_MODE_CSV) {
        map |= LC402_MAP_VEL_TARGET;
    } else if (mode == LC402_MODE_CST) {
        map |= LC402_MAP_TRQ_TARGET;
    }
    return map;
}

static inline uint32_t lc402_map_bit(uint16_t index)
{
    switch (index) {
    case 0x6040: return LC402_MAP_CONTROLWORD;
    case 0x6041: return LC402_MAP_STATUSWORD;
    case 0x6060: return LC402_MAP_MODE;
    case 0x6061: return LC402_MAP_MODE_DISP;
    case 0x607A: return LC402_MAP_POS_TARGET;
    case 0x6064: return LC402_MAP_POS_ACTUAL;
    case 0x60FF: return LC402_MAP_VEL_TARGET;
    case 0x606C: return LC402_MAP_VEL_ACTUAL;
    case 0x6071: return LC402_MAP_TRQ_TARGET;
    case 0x6077: return LC402_MAP_TRQ_ACTUAL;
    case 0x603F: return LC402_MAP_ERROR;
    case 0x607F: return LC402_MAP_VEL_MAX;
    case 0x60E0: return LC402_MAP_TRQ_POS;
    case 0x60E1: return LC402_MAP_TRQ_NEG;
    default: return 0;
    }
}

static inline const char *lc402_object_name(uint16_t index)
{
    switch (index) {
    case 0x603F: return "错误码";
    case 0x6040: return "控制字";
    case 0x6041: return "状态字";
    case 0x6060: return "运行模式";
    case 0x6061: return "模式显示";
    case 0x6062: return "位置指令";
    case 0x6064: return "实际位置";
    case 0x606B: return "速度指令";
    case 0x606C: return "实际速度";
    case 0x6071: return "目标转矩";
    case 0x6077: return "实际转矩";
    case 0x607A: return "目标位置";
    case 0x607C: return "原点偏移";
    case 0x607F: return "最大轮廓速度";
    case 0x6081: return "轮廓速度";
    case 0x60B0: return "位置偏移";
    case 0x60B1: return "速度偏移";
    case 0x60B2: return "转矩偏移";
    case 0x60B8: return "探针功能";
    case 0x60B9: return "探针状态";
    case 0x60BA: return "探针位置1";
    case 0x60BC: return "探针位置2";
    case 0x60E0: return "正向转矩限制";
    case 0x60E1: return "负向转矩限制";
    case 0x60F4: return "跟随误差";
    case 0x60FD: return "数字输入";
    case 0x60FE: return "数字输出";
    case 0x60FF: return "目标速度";
    default: return 0;
    }
}

#endif
