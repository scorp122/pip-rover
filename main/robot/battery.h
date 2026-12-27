/**
 * battery -- voltage of the cell on the board's BAT input (1S Li-ion),
 * read through the on-board 200k/100k divider on GPIO5.
 */
#pragma once
#include <stdbool.h>

struct BatteryInfo {
    bool  ok;        /* ADC working */
    bool  present;   /* a cell seems connected (otherwise USB only) */
    float volts;     /* filtered */
    int   percent;   /* rough state of charge from the resting-voltage curve */
    bool  low;       /* below BATTERY_WARN_V */
    bool  critical;  /* below BATTERY_STOP_V */
};

void battery_init(void);
void battery_sample(void);              /* call a few times per second */
void battery_get(BatteryInfo *out);
int  battery_percent_from_volts(float v);
