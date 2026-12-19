#ifndef EEZ_LVGL_UI_VARS_H
#define EEZ_LVGL_UI_VARS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// enum declarations

// Flow global variables

enum FlowGlobalVariables {
    FLOW_GLOBAL_VARIABLE_FAN_STATE = 0,
    FLOW_GLOBAL_VARIABLE_HW_STATE = 1,
    FLOW_GLOBAL_VARIABLE_TEMP_VAL = 2,
    FLOW_GLOBAL_VARIABLE_MAG_MAGNETOMETER = 3
};

// Native global variables

#ifdef __cplusplus
}
#endif

#endif /*EEZ_LVGL_UI_VARS_H*/