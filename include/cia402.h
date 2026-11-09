#ifndef LC402_CIA402_H
#define LC402_CIA402_H

#include <stdint.h>

/* CiA 402 / IEC 61800-7-201 drive state machine.
   Statusword bits 0,1,2,3,5,6 (mask 0x006F). Bit 4 is outside the state.
   Bit 5 is don't-care for Not ready, Switch on disabled, Fault reaction
   and Fault. Controlword: Shutdown 0x0006, Switch on 0x0007,
   Enable operation 0x000F, Disable voltage 0x0000, Quick stop 0x0002,
   Fault reset is a rising edge on bit 7. One transition per call.
   Quick stop never issues an enable command.
   elapsed_ms is real time since the previous call. Zero does not
   advance the fault-reset timer. */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CIA402_NOT_READY_TO_SWITCH_ON = 0,
    CIA402_SWITCH_ON_DISABLED,
    CIA402_READY_TO_SWITCH_ON,
    CIA402_SWITCHED_ON,
    CIA402_OPERATION_ENABLED,
    CIA402_QUICK_STOP_ACTIVE,
    CIA402_FAULT_REACTION_ACTIVE,
    CIA402_FAULT,
    CIA402_UNKNOWN
} cia402_state_t;

typedef enum {
    CIA402_GOAL_SWITCH_ON_DISABLED = 0,
    CIA402_GOAL_READY,
    CIA402_GOAL_SWITCHED_ON,
    CIA402_GOAL_OPERATION,
    CIA402_GOAL_QUICK_STOP
} cia402_goal_t;

typedef struct {
    cia402_goal_t goal;
    uint8_t fault_reset_phase; /* 0 idle, 1 bit7 high, 2 bit7 low */
    uint16_t fault_reset_left_ms;
    uint8_t halt;
    uint8_t pp_new_setpoint; /* controlword bit 4 */
    uint8_t pp_change_immediately; /* controlword bit 5 */
} cia402_fsm_t;

void cia402_init(cia402_fsm_t *fsm);
cia402_state_t cia402_state_from_statusword(uint16_t statusword);
const char *cia402_state_name(cia402_state_t state);
const char *cia402_goal_name(cia402_goal_t goal);
int cia402_goal_reached(cia402_state_t state, cia402_goal_t goal);
void cia402_request_fault_reset(cia402_fsm_t *fsm);
uint16_t cia402_controlword(cia402_fsm_t *fsm, cia402_state_t state, uint32_t elapsed_ms);

#ifdef __cplusplus
}
#endif

#endif
