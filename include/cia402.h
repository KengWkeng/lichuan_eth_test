#ifndef LC402_CIA402_H
#define LC402_CIA402_H

#include <stdint.h>

/* CiA 402 / IEC 61800-7-201 驱动状态机，纯逻辑，不依赖 EtherCAT。
   周期进程每拍调用一次 cia402_controlword()：只看当前状态字解码出的
   状态和界面给出的目标，返回本拍要写进 0x6040 的控制字。一次调用只发
   一条转移，驱动器自己走一步，下一拍再用新的 0x6041。
   状态字取 bit 0,1,2,3,5,6（掩码 0x006F）。bit 4 不参与状态判断。
   bit 5 在「未就绪」「未使能」「故障反应」「故障」里是无关位。
   基础命令：断开电压 0x0000，快速停止 0x0002，Shutdown 0x0006，
   Switch on 0x0007，Enable operation 0x000F。故障复位是 bit 7 的上升沿
   （先输出 0x0080 约 10 ms，再输出 0x0000 约 10 ms）。
   快速停止目标在尚未使能的状态里只发 0x0000，不会为了停机先发使能。
   elapsed_ms 是距上一拍的真实时间；为 0 时不得推进故障复位定时器。 */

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
