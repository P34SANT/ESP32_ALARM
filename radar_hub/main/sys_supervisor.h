#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SUP_RADAR = 0,
    SUP_FSM   = 1,
    SUP_MODEM = 2,
    SUP_MAIN  = 3,
    SUP_COUNT = 4,
} sup_slot_t;

void sys_supervisor_init(void);
void sup_kick(sup_slot_t slot);
bool sup_all_healthy(void);
uint32_t sup_get_cam_recoveries(void);
bool sup_is_ld_fault(void);
