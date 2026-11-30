/*
 * File: VFMode.h
 *
 * Code generated for Simulink model 'VFMode'.
 *
 * Model version                  : 1.4
 * Simulink Coder version         : 9.5 (R2021a) 14-Nov-2020
 * C/C++ source code generated on : Tue Nov 10 17:25:12 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives:
 *    1. Execution efficiency
 *    2. RAM efficiency
 * Validation result: Not run
 */

#ifndef RTW_HEADER_VFMode_h_
#define RTW_HEADER_VFMode_h_
#include <math.h>
#ifndef VFMode_COMMON_INCLUDES_
#define VFMode_COMMON_INCLUDES_
#include "rtwtypes.h"
#endif                                 /* VFMode_COMMON_INCLUDES_ */

/* Model Code Variants */

/* Macros for accessing real-time model data structure */

/* Block signals and states (default storage) for system '<Root>' */
typedef struct {
  real_T UnitDelay_DSTATE;             /* '<S3>/Unit Delay' */
} DW;

/* External inputs (root inport signals with default storage) */
typedef struct {
  real_T ud;                           /* '<Root>/ud' */
  real_T uq;                           /* '<Root>/uq' */
  real_T Freq;                         /* '<Root>/Freq' */
  real32_T vbus;                       /* '<Root>/vbus' */
} ExtU;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  real_T tABC[3];                      /* '<Root>/tABC' */
} ExtY;

/* Block signals and states (default storage) */
extern DW rtDW;

/* External inputs (root inport signals with default storage) */
extern ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY rtY;

/* Model entry point functions */
extern void VFMode_initialize(void);
extern void VFMode_step(void);

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Note that this particular code originates from a subsystem build,
 * and has its own system numbers different from the parent model.
 * Refer to the system hierarchy for this subsystem below, and use the
 * MATLAB hilite_system command to trace the generated code back
 * to the parent model.  For example,
 *
 * hilite_system('FOCMODE/VFMode')    - opens subsystem FOCMODE/VFMode
 * hilite_system('FOCMODE/VFMode/Kp') - opens and selects block Kp
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'FOCMODE'
 * '<S1>'   : 'FOCMODE/VFMode'
 * '<S2>'   : 'FOCMODE/VFMode/AntiPark1'
 * '<S3>'   : 'FOCMODE/VFMode/FrepGenerator1'
 * '<S4>'   : 'FOCMODE/VFMode/SVPWM1'
 * '<S5>'   : 'FOCMODE/VFMode/FrepGenerator1/RangeLimit1'
 * '<S6>'   : 'FOCMODE/VFMode/FrepGenerator1/RangeLimit1/If Action Subsystem'
 * '<S7>'   : 'FOCMODE/VFMode/FrepGenerator1/RangeLimit1/If Action Subsystem1'
 * '<S8>'   : 'FOCMODE/VFMode/FrepGenerator1/RangeLimit1/If Action Subsystem2'
 * '<S9>'   : 'FOCMODE/VFMode/SVPWM1/AntiClark1'
 * '<S10>'  : 'FOCMODE/VFMode/SVPWM1/ei_t1'
 */
#endif                                 /* RTW_HEADER_VFMode_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
