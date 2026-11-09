#include "cia402.h"
#include "lc402_objects.h"

#include <stdio.h>
#include <string.h>

static int g_failed;

static void expect_state(uint16_t sw, cia402_state_t want)
{
    cia402_state_t got = cia402_state_from_statusword(sw);
    if (got != want) {
        printf("decode 0x%04X got %s want %s\n", sw, cia402_state_name(got), cia402_state_name(want));
        g_failed = 1;
    }
}

static void expect_word(cia402_state_t st, cia402_goal_t goal, uint16_t want)
{
    cia402_fsm_t fsm;
    uint16_t got;
    cia402_init(&fsm);
    fsm.goal = goal;
    fsm.pp_change_immediately = 0;
    got = cia402_controlword(&fsm, st, 1);
    if (got != want) {
        printf("cw state %s goal %d got 0x%04X want 0x%04X\n", cia402_state_name(st), (int)goal, got, want);
        g_failed = 1;
    }
}

int main(void)
{
    cia402_fsm_t fsm;
    int i;

    expect_state(0x0000, CIA402_NOT_READY_TO_SWITCH_ON);
    expect_state(0x0040, CIA402_SWITCH_ON_DISABLED);
    expect_state(0x0021, CIA402_READY_TO_SWITCH_ON);
    expect_state(0x0023, CIA402_SWITCHED_ON);
    expect_state(0x0027, CIA402_OPERATION_ENABLED);
    expect_state(0x0627, CIA402_OPERATION_ENABLED); /* target reached, remote */
    expect_state(0x0007, CIA402_QUICK_STOP_ACTIVE);
    expect_state(0x000F, CIA402_FAULT_REACTION_ACTIVE);
    expect_state(0x0008, CIA402_FAULT);
    expect_state(0x0010, CIA402_NOT_READY_TO_SWITCH_ON); /* bit 4 is outside 0x006F */
    expect_state(0x0020, CIA402_NOT_READY_TO_SWITCH_ON); /* bit 5 is X */
    expect_state(0x0060, CIA402_SWITCH_ON_DISABLED);
    expect_state(0x0650, CIA402_SWITCH_ON_DISABLED);
    expect_state(0x0028, CIA402_FAULT);
    expect_state(0x002F, CIA402_FAULT_REACTION_ACTIVE);
    expect_state(0x0068, CIA402_UNKNOWN);

    expect_word(CIA402_SWITCH_ON_DISABLED, CIA402_GOAL_OPERATION, 0x0006);
    expect_word(CIA402_SWITCH_ON_DISABLED, CIA402_GOAL_SWITCH_ON_DISABLED, 0x0000);
    expect_word(CIA402_READY_TO_SWITCH_ON, CIA402_GOAL_OPERATION, 0x0007);
    expect_word(CIA402_READY_TO_SWITCH_ON, CIA402_GOAL_READY, 0x0006);
    expect_word(CIA402_READY_TO_SWITCH_ON, CIA402_GOAL_SWITCH_ON_DISABLED, 0x0000);
    expect_word(CIA402_SWITCHED_ON, CIA402_GOAL_OPERATION, 0x000F);
    expect_word(CIA402_SWITCHED_ON, CIA402_GOAL_SWITCHED_ON, 0x0007);
    expect_word(CIA402_SWITCHED_ON, CIA402_GOAL_READY, 0x0006);
    expect_word(CIA402_SWITCHED_ON, CIA402_GOAL_SWITCH_ON_DISABLED, 0x0000);
    expect_word(CIA402_OPERATION_ENABLED, CIA402_GOAL_OPERATION, 0x000F);
    expect_word(CIA402_OPERATION_ENABLED, CIA402_GOAL_SWITCHED_ON, 0x0007);
    expect_word(CIA402_OPERATION_ENABLED, CIA402_GOAL_READY, 0x0006);
    expect_word(CIA402_OPERATION_ENABLED, CIA402_GOAL_SWITCH_ON_DISABLED, 0x0000);
    expect_word(CIA402_OPERATION_ENABLED, CIA402_GOAL_QUICK_STOP, 0x0002);
    expect_word(CIA402_QUICK_STOP_ACTIVE, CIA402_GOAL_OPERATION, 0x000F);
    expect_word(CIA402_QUICK_STOP_ACTIVE, CIA402_GOAL_QUICK_STOP, 0x0002);
    expect_word(CIA402_QUICK_STOP_ACTIVE, CIA402_GOAL_SWITCH_ON_DISABLED, 0x0000);
    expect_word(CIA402_QUICK_STOP_ACTIVE, CIA402_GOAL_READY, 0x0000);
    expect_word(CIA402_QUICK_STOP_ACTIVE, CIA402_GOAL_SWITCHED_ON, 0x0000);
    expect_word(CIA402_SWITCH_ON_DISABLED, CIA402_GOAL_QUICK_STOP, 0x0000);
    expect_word(CIA402_READY_TO_SWITCH_ON, CIA402_GOAL_QUICK_STOP, 0x0000);
    expect_word(CIA402_SWITCHED_ON, CIA402_GOAL_QUICK_STOP, 0x0000);
    expect_word(CIA402_FAULT, CIA402_GOAL_OPERATION, 0x0000);
    expect_word(CIA402_FAULT_REACTION_ACTIVE, CIA402_GOAL_OPERATION, 0x0000);
    expect_word(CIA402_NOT_READY_TO_SWITCH_ON, CIA402_GOAL_OPERATION, 0x0000);

    cia402_init(&fsm);
    fsm.goal = CIA402_GOAL_OPERATION;
    fsm.halt = 1;
    fsm.pp_new_setpoint = 1;
    fsm.pp_change_immediately = 1;
    if (cia402_controlword(&fsm, CIA402_OPERATION_ENABLED, 1) != 0x013Fu) {
        printf("pp/halt bits mismatch\n");
        g_failed = 1;
    }

    cia402_init(&fsm);
    cia402_request_fault_reset(&fsm);
    for (i = 0; i < 10; ++i) {
        if (cia402_controlword(&fsm, CIA402_FAULT, 1) != 0x0080u) {
            printf("fault reset high failed at %d\n", i);
            g_failed = 1;
            break;
        }
    }
    for (i = 0; i < 10; ++i) {
        if (cia402_controlword(&fsm, CIA402_FAULT, 1) != 0x0000u) {
            printf("fault reset low failed at %d\n", i);
            g_failed = 1;
            break;
        }
    }
    if (cia402_controlword(&fsm, CIA402_SWITCH_ON_DISABLED, 1) != 0x0000u) {
        printf("fault reset did not return to idle command\n");
        g_failed = 1;
    }

    cia402_init(&fsm);
    cia402_request_fault_reset(&fsm);
    if (cia402_controlword(&fsm, CIA402_FAULT, 0) != 0x0080u
        || fsm.fault_reset_phase != 1 || fsm.fault_reset_left_ms != 10) {
        printf("zero elapsed advanced fault reset\n");
        g_failed = 1;
    }
    cia402_init(&fsm);
    cia402_request_fault_reset(&fsm);
    if (cia402_controlword(&fsm, CIA402_FAULT, 10) != 0x0080u || fsm.fault_reset_phase != 2) {
        printf("10 ms elapsed did not finish the high pulse\n");
        g_failed = 1;
    }

    if (!cia402_goal_reached(CIA402_OPERATION_ENABLED, CIA402_GOAL_OPERATION)) {
        printf("goal reached failed\n");
        g_failed = 1;
    }
    if (strcmp(cia402_goal_name(CIA402_GOAL_OPERATION), "运行使能") != 0
        || strcmp(cia402_goal_name(CIA402_GOAL_QUICK_STOP), "快速停止") != 0) {
        printf("goal name failed\n");
        g_failed = 1;
    }
    if (lc402_mode_input(LC402_MODE_CSV, 0x607A) || !lc402_mode_input(LC402_MODE_CSV, 0x60FF)) {
        printf("csv inputs failed\n");
        g_failed = 1;
    }
    if (lc402_mode_input(LC402_MODE_CST, 0x607A) || lc402_mode_input(LC402_MODE_CST, 0x60FF)
        || !lc402_mode_input(LC402_MODE_CST, 0x6071)) {
        printf("cst inputs failed\n");
        g_failed = 1;
    }
    if (lc402_mode_setpoint(LC402_MODE_CSP, 0x60FF) || !lc402_mode_setpoint(LC402_MODE_CSP, 0x607A)
        || !lc402_mode_setpoint(LC402_MODE_CSP, 0x6081)) {
        printf("csp setpoints failed\n");
        g_failed = 1;
    }
    if (lc402_mode_setpoint(LC402_MODE_PP, 0x6071) || !lc402_mode_setpoint(LC402_MODE_PP, 0x607A)) {
        printf("pp setpoints failed\n");
        g_failed = 1;
    }
    if (!lc402_mode_needs_dc(LC402_MODE_CSV) || lc402_mode_needs_dc(LC402_MODE_PP)) {
        printf("dc requirement failed\n");
        g_failed = 1;
    }
    if ((lc402_mode_required_map(LC402_MODE_CSV) & LC402_MAP_VEL_TARGET) == 0
        || (lc402_mode_required_map(LC402_MODE_CSV) & LC402_MAP_POS_TARGET) != 0
        || (lc402_mode_required_map(LC402_MODE_CSP) & LC402_MAP_POS_TARGET) == 0) {
        printf("required map failed\n");
        g_failed = 1;
    }
    if (g_failed) {
        printf("cia402 tests failed\n");
        return 1;
    }
    printf("cia402 tests passed\n");
    return 0;
}
