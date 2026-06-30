#ifndef CONTROL_TICK_H
#define CONTROL_TICK_H

#include "zf_common_typedef.h"

extern volatile uint8 control_2ms_flag;
extern volatile uint32 control_2ms_tick_count;
extern volatile uint32 control_10ms_tick_count;
extern volatile uint32 control_debug_print_count;

void control_tick_init(void);
void control_tick_2ms_isr_hook(void);
void control_2ms_task(void);

#endif
