#include "cia402.h"

void cia402_init(cia402_fsm_t *fsm)
{
    fsm->goal = CIA402_GOAL_SWITCH_ON_DISABLED;
    fsm->fault_reset_phase = 0;
    fsm->fault_reset_left_ms = 0;
    fsm->halt = 0;
    fsm->pp_new_setpoint = 0;
    fsm->pp_change_immediately = 0;
}

cia402_state_t cia402_state_from_statusword(uint16_t statusword)
{
    const uint16_t sw = (uint16_t)(statusword & 0x006Fu);
    /* Bit 5 (0x0020) is X in four states. The other four require it. */
    const uint16_t no_qs = (uint16_t)(sw & (uint16_t)~0x0020u);

    if (no_qs == 0x0000u) {
        return CIA402_NOT_READY_TO_SWITCH_ON;
    }
    if (no_qs == 0x0040u) {
        return CIA402_SWITCH_ON_DISABLED;
    }
    if (sw == 0x0021u) {
        return CIA402_READY_TO_SWITCH_ON;
    }
    if (sw == 0x0023u) {
        return CIA402_SWITCHED_ON;
    }
    if (sw == 0x0027u) {
        return CIA402_OPERATION_ENABLED;
    }
    if (sw == 0x0007u) {
        return CIA402_QUICK_STOP_ACTIVE;
    }
    if (no_qs == 0x000Fu) {
        return CIA402_FAULT_REACTION_ACTIVE;
    }
    if (no_qs == 0x0008u) {
        return CIA402_FAULT;
    }
    return CIA402_UNKNOWN;
}

const char *cia402_state_name(cia402_state_t state)
{
    switch (state) {
    case CIA402_NOT_READY_TO_SWITCH_ON: return "未就绪";
    case CIA402_SWITCH_ON_DISABLED: return "未使能";
    case CIA402_READY_TO_SWITCH_ON: return "准备接通";
    case CIA402_SWITCHED_ON: return "伺服已接通";
    case CIA402_OPERATION_ENABLED: return "运行使能";
    case CIA402_QUICK_STOP_ACTIVE: return "快速停止";
    case CIA402_FAULT_REACTION_ACTIVE: return "故障反应";
    case CIA402_FAULT: return "故障";
    default: return "未知";
    }
}

const char *cia402_goal_name(cia402_goal_t goal)
{
    switch (goal) {
    case CIA402_GOAL_SWITCH_ON_DISABLED: return "断开电压";
    case CIA402_GOAL_READY: return "准备接通";
    case CIA402_GOAL_SWITCHED_ON: return "伺服接通";
    case CIA402_GOAL_OPERATION: return "运行使能";
    case CIA402_GOAL_QUICK_STOP: return "快速停止";
    default: return "未知目标";
    }
}

int cia402_goal_reached(cia402_state_t state, cia402_goal_t goal)
{
    switch (goal) {
    case CIA402_GOAL_SWITCH_ON_DISABLED:
        return state == CIA402_SWITCH_ON_DISABLED || state == CIA402_NOT_READY_TO_SWITCH_ON;
    case CIA402_GOAL_READY:
        return state == CIA402_READY_TO_SWITCH_ON;
    case CIA402_GOAL_SWITCHED_ON:
        return state == CIA402_SWITCHED_ON;
    case CIA402_GOAL_OPERATION:
        return state == CIA402_OPERATION_ENABLED;
    case CIA402_GOAL_QUICK_STOP:
        return state == CIA402_QUICK_STOP_ACTIVE || state == CIA402_SWITCH_ON_DISABLED;
    default:
        return 0;
    }
}

void cia402_request_fault_reset(cia402_fsm_t *fsm)
{
    /* Rising edge on bit 7, then a low interval so the next reset can rise again. */
    fsm->fault_reset_phase = 1;
    fsm->fault_reset_left_ms = 10;
}

/* 按当前状态和目标给出本拍控制字。一次调用只发一条转移；故障复位脉冲优先。 */
uint16_t cia402_controlword(cia402_fsm_t *fsm, cia402_state_t state, uint32_t elapsed_ms)
{
    uint16_t word;

    if (fsm->fault_reset_phase != 0) {
        uint16_t reset_word = (fsm->fault_reset_phase == 1) ? 0x0080u : 0x0000u;
        /* A sub-millisecond cycle passes 0 and must not finish the 10 ms pulse. */
        if (elapsed_ms == 0) {
            return reset_word;
        }
        if ((uint32_t)fsm->fault_reset_left_ms <= elapsed_ms) {
            if (fsm->fault_reset_phase == 1) {
                fsm->fault_reset_phase = 2;
                fsm->fault_reset_left_ms = 10;
            } else {
                fsm->fault_reset_phase = 0;
                fsm->fault_reset_left_ms = 0;
            }
        } else {
            fsm->fault_reset_left_ms = (uint16_t)(fsm->fault_reset_left_ms - elapsed_ms);
        }
        return reset_word;
    }

    switch (state) {
    case CIA402_NOT_READY_TO_SWITCH_ON:
    case CIA402_FAULT_REACTION_ACTIVE:
    case CIA402_FAULT:
    case CIA402_UNKNOWN:
        word = 0x0000u;
        break;
    case CIA402_SWITCH_ON_DISABLED:
        /* Transition 2 only when the operator asked to move up. */
        if (fsm->goal == CIA402_GOAL_READY || fsm->goal == CIA402_GOAL_SWITCHED_ON
            || fsm->goal == CIA402_GOAL_OPERATION) {
            word = 0x0006u;
        } else {
            word = 0x0000u;
        }
        break;
    case CIA402_READY_TO_SWITCH_ON:
        if (fsm->goal == CIA402_GOAL_SWITCH_ON_DISABLED || fsm->goal == CIA402_GOAL_QUICK_STOP) {
            word = 0x0000u; /* transition 7 */
        } else if (fsm->goal == CIA402_GOAL_READY) {
            word = 0x0006u;
        } else {
            word = 0x0007u; /* transition 3 */
        }
        break;
    case CIA402_SWITCHED_ON:
        if (fsm->goal == CIA402_GOAL_SWITCH_ON_DISABLED || fsm->goal == CIA402_GOAL_QUICK_STOP) {
            word = 0x0000u; /* transition 10; do not enable just to stop */
        } else if (fsm->goal == CIA402_GOAL_READY) {
            word = 0x0006u; /* transition 6 */
        } else if (fsm->goal == CIA402_GOAL_SWITCHED_ON) {
            word = 0x0007u;
        } else {
            word = 0x000Fu; /* transition 4 */
        }
        break;
    case CIA402_OPERATION_ENABLED:
        if (fsm->goal == CIA402_GOAL_QUICK_STOP) {
            word = 0x0002u;
        } else if (fsm->goal == CIA402_GOAL_SWITCH_ON_DISABLED) {
            word = 0x0000u;
        } else if (fsm->goal == CIA402_GOAL_READY) {
            word = 0x0006u;
        } else if (fsm->goal == CIA402_GOAL_SWITCHED_ON) {
            word = 0x0007u;
        } else {
            word = 0x000Fu;
            if (fsm->halt) {
                word |= 0x0100u;
            }
            if (fsm->pp_new_setpoint) {
                word |= 0x0010u;
            }
            if (fsm->pp_change_immediately) {
                word |= 0x0020u;
            }
        }
        break;
    case CIA402_QUICK_STOP_ACTIVE:
        if (fsm->goal == CIA402_GOAL_OPERATION) {
            word = 0x000Fu; /* transition 16 */
        } else if (fsm->goal == CIA402_GOAL_QUICK_STOP) {
            word = 0x0002u;
        } else {
            word = 0x0000u; /* transition 12, then climb without enabling */
        }
        break;
    default:
        word = 0x0000u;
        break;
    }
    return word;
}
