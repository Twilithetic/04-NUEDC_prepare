#include "DRV8313.h"

DRV8313_Data_typedef DRV8313_Data; 

void DRV8313_Init(void)
{
    DRV8313_EN1_Set();
    DRV8313_EN2_Set();
    DRV8313_EN3_Set();
    DRV8313_Data.VM_OUT1 = VM_MAX / 2;
    DRV8313_Data.VM_OUT2 = VM_MAX / 2;
    DRV8313_Data.VM_OUT3 = VM_MAX / 2;
    _DRV8313_Pull_Data();

}


void _DRV8313_Pull_Data(){

    uint16_t Period_timebase = EPWM_getTimeBasePeriod(DRV8313_IN1_EPWM_BASE);
    EPWM_setCounterCompareValue(DRV8313_IN1_EPWM_BASE, EPWM_COUNTER_COMPARE_A, Period_timebase * (DRV8313_Data.VM_OUT1 / VM_MAX));
    Period_timebase = EPWM_getTimeBasePeriod(DRV8313_IN2_EPWM_BASE);
    EPWM_setCounterCompareValue(DRV8313_IN2_EPWM_BASE, EPWM_COUNTER_COMPARE_A, Period_timebase * (DRV8313_Data.VM_OUT2 / VM_MAX));
    Period_timebase = EPWM_getTimeBasePeriod(DRV8313_IN3_EPWM_BASE);
    EPWM_setCounterCompareValue(DRV8313_IN3_EPWM_BASE, EPWM_COUNTER_COMPARE_A, Period_timebase * (DRV8313_Data.VM_OUT3 / VM_MAX));
}


