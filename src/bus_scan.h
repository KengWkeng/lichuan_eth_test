#ifndef LC402_BUS_SCAN_H
#define LC402_BUS_SCAN_H

#include "lc402_ipc.h"

/* Read slave identity and PDO mapping groups from the motor.
   position selects which slave's PDO groups are uploaded.
   Returns 0 when the master answered, including an empty bus.
   Returns -1 when the master cannot be opened. */
int lc402_scan_bus(lc402_shm_t *shm, uint16_t position);

#endif
