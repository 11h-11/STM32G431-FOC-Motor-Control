/*
 * File: FOC_Mode.h
 *
 * Code generated for Simulink model 'FOC_Mode'.
 *
 * Model version                  : 1.50
 * Simulink Coder version         : 9.5 (R2021a) 14-Nov-2020
 * C/C++ source code generated on : Sun Nov 15 20:06:17 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives:
 *    1. Execution efficiency
 *    2. RAM efficiency
 * Validation result: Not run
 */

#ifndef RTW_HEADER_FOC_Mode_h_
#define RTW_HEADER_FOC_Mode_h_
#include <stddef.h>
#include <float.h>
#include <math.h>
#ifndef FOC_Mode_COMMON_INCLUDES_
#define FOC_Mode_COMMON_INCLUDES_
#include "rtwtypes.h"
#endif                                 /* FOC_Mode_COMMON_INCLUDES_ */

/* Model Code Variants */

/* Macros for accessing real-time model data structure */

/* Forward declaration for rtModel */
typedef struct tag_RTM RT_MODEL;

/* Block signals and states (default storage) for system '<Root>' */
typedef struct {
  real_T Motor_state;                  /* '<S2>/Chart' */
  real_T RestsSingal;                  /* '<S2>/Chart' */
  real_T ZReset;                       /* '<S2>/Chart' */
  real_T cnt;                          /* '<S2>/Chart' */
  real32_T Saturation;                 /* '<S269>/Saturation' */
  real32_T Merge1;                     /* '<S2>/Merge1' */
  real32_T Merge;                      /* '<S2>/Merge' */
  real32_T UnitDelay1_DSTATE;          /* '<S1>/Unit Delay1' */
  real32_T Integrator_DSTATE;          /* '<S262>/Integrator' */
  real32_T UnitDelay_DSTATE_p;         /* '<S2>/Unit Delay' */
  real32_T Integrator_DSTATE_c;        /* '<S105>/Integrator' */
  real32_T Integrator_DSTATE_m;        /* '<S155>/Integrator' */
  real32_T UnitDelay_DSTATE_m;         /* '<S18>/Unit Delay' */
  real32_T UnitDelay1_DSTATE_b;        /* '<S18>/Unit Delay1' */
  real32_T DiscreteTimeIntegrator_DSTATE;/* '<S17>/Discrete-Time Integrator' */
  real32_T Integrator_DSTATE_cv;       /* '<S53>/Integrator' */
  real32_T Delay_DSTATE;               /* '<S16>/Delay' */
  real32_T DiscreteTimeIntegrator_DSTATE_c;/* '<S14>/Discrete-Time Integrator' */
  real32_T DiscreteTimeIntegrator1_DSTATE;/* '<S14>/Discrete-Time Integrator1' */
  real32_T Integrator_PREV_U;          /* '<S262>/Integrator' */
  real32_T Integrator_PREV_U_f;        /* '<S105>/Integrator' */
  real32_T Integrator_PREV_U_h;        /* '<S155>/Integrator' */
  real32_T DiscreteTimeIntegrator_PREV_U;/* '<S17>/Discrete-Time Integrator' */
  real32_T Integrator_PREV_U_n;        /* '<S53>/Integrator' */
  real32_T DiscreteTimeIntegrator_PREV_U_p;/* '<S14>/Discrete-Time Integrator' */
  real32_T DiscreteTimeIntegrator1_PREV_U;/* '<S14>/Discrete-Time Integrator1' */
  uint32_T Speedloop_PREV_T;           /* '<S1>/Speedloop' */
  uint32_T Currloop_PREV_T;            /* '<S1>/Currloop' */
  uint32_T SwitchCaseActionSubsystem2_PREV;
                                      /* '<S2>/Switch Case Action Subsystem2' */
  uint16_T temporalCounter_i1;         /* '<S2>/Chart' */
  int8_T Integrator_PrevResetState;    /* '<S262>/Integrator' */
  int8_T SwitchCase_ActiveSubsystem;   /* '<S2>/Switch Case' */
  int8_T DiscreteTimeIntegrator_PrevRese;/* '<S14>/Discrete-Time Integrator' */
  int8_T DiscreteTimeIntegrator1_PrevRes;/* '<S14>/Discrete-Time Integrator1' */
  uint8_T Integrator_SYSTEM_ENABLE;    /* '<S262>/Integrator' */
  uint8_T Integrator_SYSTEM_ENABLE_g;  /* '<S105>/Integrator' */
  uint8_T Integrator_SYSTEM_ENABLE_gq; /* '<S155>/Integrator' */
  uint8_T DiscreteTimeIntegrator_SYSTEM_E;/* '<S17>/Discrete-Time Integrator' */
  uint8_T Integrator_SYSTEM_ENABLE_i;  /* '<S53>/Integrator' */
  uint8_T DiscreteTimeIntegrator_SYSTEM_n;/* '<S14>/Discrete-Time Integrator' */
  uint8_T DiscreteTimeIntegrator1_SYSTEM_;/* '<S14>/Discrete-Time Integrator1' */
  uint8_T is_active_c3_FOC_Mode;       /* '<S2>/Chart' */
  uint8_T is_c3_FOC_Mode;              /* '<S2>/Chart' */
  boolean_T Speedloop_RESET_ELAPS_T;   /* '<S1>/Speedloop' */
  boolean_T Currloop_RESET_ELAPS_T;    /* '<S1>/Currloop' */
  boolean_T SwitchCaseActionSubsystem2_RESE;
                                      /* '<S2>/Switch Case Action Subsystem2' */
} DW;

/* External inputs (root inport signals with default storage) */
typedef struct {
  real32_T ia;                         /* '<Root>/ia' */
  real32_T ib;                         /* '<Root>/ib' */
  real32_T ic;                         /* '<Root>/ic' */
  real32_T vbus;                       /* '<Root>/vbus' */
  real32_T SpeedRef;                   /* '<Root>/SpeedRef' */
  real32_T HALLTheat;                  /* '<Root>/HALLTheat' */
  real32_T HALLSpeed;                  /* '<Root>/HALLSpeed' */
} ExtU;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  real32_T tABC[3];                    /* '<Root>/tABC' */
} ExtY;

/* Type definition for custom storage class: Struct */
typedef struct CurrPID_tag {
  real32_T CurrKi;                     /* Referenced by:
                                        * '<S8>/Constant6'
                                        * '<S8>/Constant8'
                                        */
  real32_T CurrKp;                     /* Referenced by:
                                        * '<S8>/Constant7'
                                        * '<S8>/Constant9'
                                        */
} CurrPID_type;

typedef struct Motor_tag {
  real32_T L;                          /* Referenced by:
                                        * '<S18>/Gain1'
                                        * '<S18>/Gain3'
                                        * '<S18>/Gain7'
                                        * '<S18>/Gain9'
                                        */
  real32_T Pn;                         /* Referenced by:
                                        * '<S7>/Gain2'
                                        * '<S14>/Gain1'
                                        */
  real32_T Rs;                         /* Referenced by:
                                        * '<S18>/Gain'
                                        * '<S18>/Gain2'
                                        */
  real32_T flux;                       /* Referenced by:
                                        * '<S18>/Constant'
                                        * '<S18>/Gain10'
                                        * '<S18>/Gain8'
                                        */
} Motor_type;

typedef struct rt_Simulink_Struct_tag {
  real32_T Gamma;                      /* Referenced by:
                                        * '<S18>/Constant1'
                                        * '<S18>/Constant2'
                                        */
  real32_T LPFFilter;                  /* Referenced by: '<S16>/Constant2' */
  real32_T PLLKi;                     /* Referenced by: '<S50>/Integral Gain' */
  real32_T PLLKp;                 /* Referenced by: '<S58>/Proportional Gain' */
  real32_T Ts;                         /* Referenced by:
                                        * '<S18>/Gain4'
                                        * '<S18>/Gain5'
                                        */
} rt_Simulink_Struct_type;

/* Real-time Model Data Structure */
struct tag_RTM {
  /*
   * Timing:
   * The following substructure contains information regarding
   * the timing information for the model.
   */
  struct {
    uint32_T clockTick0;
    uint32_T clockTick1;
    struct {
      uint8_T TID[2];
    } TaskCounters;
  } Timing;
};

/* Block signals and states (default storage) */
extern DW rtDW;

/* External inputs (root inport signals with default storage) */
extern ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY rtY;

/*
 * Exported Global Parameters
 *
 * Note: Exported global parameters are tunable parameters with an exported
 * global storage class designation.  Code generation will declare the memory for
 * these parameters and exports their symbols.
 *
 */
extern uint8_T HallState;              /* Variable: HallState
                                        * Referenced by:
                                        *   '<S1>/Constant1'
                                        *   '<S2>/Constant1'
                                        */

/* Model entry point functions */
extern void FOC_Mode_initialize(void);
extern void FOC_Mode_step(void);

/* Exported data declaration */

/* Declaration for custom storage class: Struct */
extern CurrPID_type CurrPID;
extern Motor_type Motor;
extern rt_Simulink_Struct_type rt_Simulink_Struct;

/* Real-time Model object */
extern RT_MODEL *const rtM;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S10>/Delay' : Unused code path elimination
 * Block '<S10>/Gain2' : Unused code path elimination
 * Block '<S10>/Gain3' : Unused code path elimination
 * Block '<S172>/Add1' : Unused code path elimination
 * Block '<S172>/Add2' : Unused code path elimination
 * Block '<S172>/Constant2' : Unused code path elimination
 * Block '<S172>/Delay' : Unused code path elimination
 * Block '<S172>/Product2' : Unused code path elimination
 * Block '<S173>/Add' : Unused code path elimination
 * Block '<S173>/Constant1' : Unused code path elimination
 * Block '<S173>/Discrete-Time Integrator' : Unused code path elimination
 * Block '<S173>/Mod1' : Unused code path elimination
 * Block '<S200>/AND3' : Unused code path elimination
 * Block '<S200>/Constant1' : Unused code path elimination
 * Block '<S200>/DataTypeConv1' : Unused code path elimination
 * Block '<S200>/DataTypeConv2' : Unused code path elimination
 * Block '<S202>/DeadZone' : Unused code path elimination
 * Block '<S200>/Equal1' : Unused code path elimination
 * Block '<S200>/NotEqual' : Unused code path elimination
 * Block '<S200>/SignPreIntegrator' : Unused code path elimination
 * Block '<S200>/SignPreSat' : Unused code path elimination
 * Block '<S200>/Switch' : Unused code path elimination
 * Block '<S200>/ZeroGain' : Unused code path elimination
 * Block '<S206>/Integral Gain' : Unused code path elimination
 * Block '<S209>/Integrator' : Unused code path elimination
 * Block '<S214>/Proportional Gain' : Unused code path elimination
 * Block '<S216>/Saturation' : Unused code path elimination
 * Block '<S218>/Sum' : Unused code path elimination
 * Block '<S173>/Product' : Unused code path elimination
 * Block '<S173>/Product1' : Unused code path elimination
 * Block '<S173>/Scope7' : Unused code path elimination
 * Block '<S173>/Sin' : Unused code path elimination
 * Block '<S173>/Sin1' : Unused code path elimination
 * Block '<S10>/Scope7' : Unused code path elimination
 * Block '<S10>/Scope8' : Unused code path elimination
 * Block '<S10>/Scope9' : Unused code path elimination
 * Block '<S174>/Add' : Unused code path elimination
 * Block '<S174>/Add1' : Unused code path elimination
 * Block '<S174>/Add2' : Unused code path elimination
 * Block '<S174>/Add3' : Unused code path elimination
 * Block '<S174>/Add4' : Unused code path elimination
 * Block '<S174>/Add5' : Unused code path elimination
 * Block '<S174>/Gain10' : Unused code path elimination
 * Block '<S174>/Gain11' : Unused code path elimination
 * Block '<S174>/Gain12' : Unused code path elimination
 * Block '<S174>/Gain13' : Unused code path elimination
 * Block '<S174>/Gain2' : Unused code path elimination
 * Block '<S174>/Gain3' : Unused code path elimination
 * Block '<S174>/Gain4' : Unused code path elimination
 * Block '<S174>/Gain5' : Unused code path elimination
 * Block '<S174>/Gain6' : Unused code path elimination
 * Block '<S174>/Gain7' : Unused code path elimination
 * Block '<S174>/Gain8' : Unused code path elimination
 * Block '<S174>/Gain9' : Unused code path elimination
 * Block '<S174>/Product' : Unused code path elimination
 * Block '<S174>/Product1' : Unused code path elimination
 * Block '<S174>/Sign' : Unused code path elimination
 * Block '<S174>/Sign1' : Unused code path elimination
 * Block '<S174>/Unit Delay' : Unused code path elimination
 * Block '<S174>/Unit Delay1' : Unused code path elimination
 * Block '<S174>/Unit Delay2' : Unused code path elimination
 * Block '<S174>/Unit Delay3' : Unused code path elimination
 * Block '<S174>/Unit Delay4' : Unused code path elimination
 * Block '<S174>/Unit Delay5' : Unused code path elimination
 * Block '<S2>/Scope' : Unused code path elimination
 * Block '<S2>/Scope1' : Unused code path elimination
 * Block '<S2>/Scope7' : Unused code path elimination
 * Block '<S14>/Scope' : Unused code path elimination
 * Block '<S14>/Scope1' : Unused code path elimination
 * Block '<S2>/Data Type Conversion' : Eliminate redundant data type conversion
 * Block '<S2>/Data Type Conversion1' : Eliminate redundant data type conversion
 * Block '<S1>/Data Type Conversion' : Eliminate redundant data type conversion
 * Block '<S1>/Rate Transition' : Eliminated since input and output rates are identical
 * Block '<S1>/Rate Transition1' : Eliminated since input and output rates are identical
 * Block '<S1>/Rate Transition2' : Eliminated since input and output rates are identical
 * Block '<S1>/Rate Transition3' : Eliminated since input and output rates are identical
 */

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
 * hilite_system('FOCMODE/FOC_Mode')    - opens subsystem FOCMODE/FOC_Mode
 * hilite_system('FOCMODE/FOC_Mode/Kp') - opens and selects block Kp
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'FOCMODE'
 * '<S1>'   : 'FOCMODE/FOC_Mode'
 * '<S2>'   : 'FOCMODE/FOC_Mode/Currloop'
 * '<S3>'   : 'FOCMODE/FOC_Mode/Speedloop'
 * '<S4>'   : 'FOCMODE/FOC_Mode/Currloop/AntiPark'
 * '<S5>'   : 'FOCMODE/FOC_Mode/Currloop/Chart'
 * '<S6>'   : 'FOCMODE/FOC_Mode/Currloop/Clark'
 * '<S7>'   : 'FOCMODE/FOC_Mode/Currloop/FluxObserver'
 * '<S8>'   : 'FOCMODE/FOC_Mode/Currloop/PI_Controller'
 * '<S9>'   : 'FOCMODE/FOC_Mode/Currloop/Park'
 * '<S10>'  : 'FOCMODE/FOC_Mode/Currloop/SMO1'
 * '<S11>'  : 'FOCMODE/FOC_Mode/Currloop/SVPWM'
 * '<S12>'  : 'FOCMODE/FOC_Mode/Currloop/Switch Case Action Subsystem'
 * '<S13>'  : 'FOCMODE/FOC_Mode/Currloop/Switch Case Action Subsystem1'
 * '<S14>'  : 'FOCMODE/FOC_Mode/Currloop/Switch Case Action Subsystem2'
 * '<S15>'  : 'FOCMODE/FOC_Mode/Currloop/Switch Case Action Subsystem3'
 * '<S16>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/LPF'
 * '<S17>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL'
 * '<S18>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/Subsystem'
 * '<S19>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller'
 * '<S20>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Anti-windup'
 * '<S21>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/D Gain'
 * '<S22>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Filter'
 * '<S23>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Filter ICs'
 * '<S24>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/I Gain'
 * '<S25>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Ideal P Gain'
 * '<S26>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Ideal P Gain Fdbk'
 * '<S27>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Integrator'
 * '<S28>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Integrator ICs'
 * '<S29>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/N Copy'
 * '<S30>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/N Gain'
 * '<S31>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/P Copy'
 * '<S32>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Parallel P Gain'
 * '<S33>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Reset Signal'
 * '<S34>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Saturation'
 * '<S35>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Saturation Fdbk'
 * '<S36>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Sum'
 * '<S37>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Sum Fdbk'
 * '<S38>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tracking Mode'
 * '<S39>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tracking Mode Sum'
 * '<S40>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tsamp - Integral'
 * '<S41>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tsamp - Ngain'
 * '<S42>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/postSat Signal'
 * '<S43>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/preSat Signal'
 * '<S44>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Anti-windup/Disc. Clamping Parallel'
 * '<S45>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S46>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S47>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/D Gain/Disabled'
 * '<S48>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Filter/Disabled'
 * '<S49>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Filter ICs/Disabled'
 * '<S50>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/I Gain/Internal Parameters'
 * '<S51>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Ideal P Gain/Passthrough'
 * '<S52>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Ideal P Gain Fdbk/Disabled'
 * '<S53>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Integrator/Discrete'
 * '<S54>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Integrator ICs/Internal IC'
 * '<S55>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/N Copy/Disabled wSignal Specification'
 * '<S56>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/N Gain/Disabled'
 * '<S57>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/P Copy/Disabled'
 * '<S58>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Parallel P Gain/Internal Parameters'
 * '<S59>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Reset Signal/Disabled'
 * '<S60>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Saturation/Enabled'
 * '<S61>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Saturation Fdbk/Disabled'
 * '<S62>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Sum/Sum_PI'
 * '<S63>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Sum Fdbk/Disabled'
 * '<S64>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tracking Mode/Disabled'
 * '<S65>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tracking Mode Sum/Passthrough'
 * '<S66>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tsamp - Integral/Passthrough'
 * '<S67>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/Tsamp - Ngain/Passthrough'
 * '<S68>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/postSat Signal/Forward_Path'
 * '<S69>'  : 'FOCMODE/FOC_Mode/Currloop/FluxObserver/PLL/PID Controller/preSat Signal/Forward_Path'
 * '<S70>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller'
 * '<S71>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1'
 * '<S72>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Anti-windup'
 * '<S73>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/D Gain'
 * '<S74>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Filter'
 * '<S75>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Filter ICs'
 * '<S76>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/I Gain'
 * '<S77>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Ideal P Gain'
 * '<S78>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Ideal P Gain Fdbk'
 * '<S79>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Integrator'
 * '<S80>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Integrator ICs'
 * '<S81>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/N Copy'
 * '<S82>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/N Gain'
 * '<S83>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/P Copy'
 * '<S84>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Parallel P Gain'
 * '<S85>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Reset Signal'
 * '<S86>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Saturation'
 * '<S87>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Saturation Fdbk'
 * '<S88>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Sum'
 * '<S89>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Sum Fdbk'
 * '<S90>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tracking Mode'
 * '<S91>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tracking Mode Sum'
 * '<S92>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tsamp - Integral'
 * '<S93>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tsamp - Ngain'
 * '<S94>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/postSat Signal'
 * '<S95>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/preSat Signal'
 * '<S96>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Anti-windup/Disc. Clamping Parallel'
 * '<S97>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S98>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S99>'  : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/D Gain/Disabled'
 * '<S100>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Filter/Disabled'
 * '<S101>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Filter ICs/Disabled'
 * '<S102>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/I Gain/External Parameters'
 * '<S103>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Ideal P Gain/Passthrough'
 * '<S104>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Ideal P Gain Fdbk/Disabled'
 * '<S105>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Integrator/Discrete'
 * '<S106>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Integrator ICs/Internal IC'
 * '<S107>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/N Copy/Disabled wSignal Specification'
 * '<S108>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/N Gain/Disabled'
 * '<S109>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/P Copy/Disabled'
 * '<S110>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Parallel P Gain/External Parameters'
 * '<S111>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Reset Signal/Disabled'
 * '<S112>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Saturation/Enabled'
 * '<S113>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Saturation Fdbk/Disabled'
 * '<S114>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Sum/Sum_PI'
 * '<S115>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Sum Fdbk/Disabled'
 * '<S116>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tracking Mode/Disabled'
 * '<S117>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tracking Mode Sum/Passthrough'
 * '<S118>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tsamp - Integral/Passthrough'
 * '<S119>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/Tsamp - Ngain/Passthrough'
 * '<S120>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/postSat Signal/Forward_Path'
 * '<S121>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller/preSat Signal/Forward_Path'
 * '<S122>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Anti-windup'
 * '<S123>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/D Gain'
 * '<S124>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Filter'
 * '<S125>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Filter ICs'
 * '<S126>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/I Gain'
 * '<S127>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Ideal P Gain'
 * '<S128>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Ideal P Gain Fdbk'
 * '<S129>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Integrator'
 * '<S130>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Integrator ICs'
 * '<S131>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/N Copy'
 * '<S132>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/N Gain'
 * '<S133>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/P Copy'
 * '<S134>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Parallel P Gain'
 * '<S135>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Reset Signal'
 * '<S136>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Saturation'
 * '<S137>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Saturation Fdbk'
 * '<S138>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Sum'
 * '<S139>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Sum Fdbk'
 * '<S140>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tracking Mode'
 * '<S141>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tracking Mode Sum'
 * '<S142>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tsamp - Integral'
 * '<S143>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tsamp - Ngain'
 * '<S144>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/postSat Signal'
 * '<S145>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/preSat Signal'
 * '<S146>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Anti-windup/Disc. Clamping Parallel'
 * '<S147>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S148>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S149>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/D Gain/Disabled'
 * '<S150>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Filter/Disabled'
 * '<S151>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Filter ICs/Disabled'
 * '<S152>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/I Gain/External Parameters'
 * '<S153>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Ideal P Gain/Passthrough'
 * '<S154>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Ideal P Gain Fdbk/Disabled'
 * '<S155>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Integrator/Discrete'
 * '<S156>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Integrator ICs/Internal IC'
 * '<S157>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/N Copy/Disabled wSignal Specification'
 * '<S158>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/N Gain/Disabled'
 * '<S159>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/P Copy/Disabled'
 * '<S160>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Parallel P Gain/External Parameters'
 * '<S161>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Reset Signal/Disabled'
 * '<S162>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Saturation/Enabled'
 * '<S163>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Saturation Fdbk/Disabled'
 * '<S164>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Sum/Sum_PI'
 * '<S165>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Sum Fdbk/Disabled'
 * '<S166>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tracking Mode/Disabled'
 * '<S167>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tracking Mode Sum/Passthrough'
 * '<S168>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tsamp - Integral/Passthrough'
 * '<S169>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/Tsamp - Ngain/Passthrough'
 * '<S170>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/postSat Signal/Forward_Path'
 * '<S171>' : 'FOCMODE/FOC_Mode/Currloop/PI_Controller/PID Controller1/preSat Signal/Forward_Path'
 * '<S172>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/LPF'
 * '<S173>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL'
 * '<S174>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/discreet smo'
 * '<S175>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller'
 * '<S176>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Anti-windup'
 * '<S177>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/D Gain'
 * '<S178>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Filter'
 * '<S179>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Filter ICs'
 * '<S180>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/I Gain'
 * '<S181>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Ideal P Gain'
 * '<S182>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Ideal P Gain Fdbk'
 * '<S183>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Integrator'
 * '<S184>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Integrator ICs'
 * '<S185>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/N Copy'
 * '<S186>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/N Gain'
 * '<S187>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/P Copy'
 * '<S188>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Parallel P Gain'
 * '<S189>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Reset Signal'
 * '<S190>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Saturation'
 * '<S191>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Saturation Fdbk'
 * '<S192>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Sum'
 * '<S193>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Sum Fdbk'
 * '<S194>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tracking Mode'
 * '<S195>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tracking Mode Sum'
 * '<S196>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tsamp - Integral'
 * '<S197>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tsamp - Ngain'
 * '<S198>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/postSat Signal'
 * '<S199>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/preSat Signal'
 * '<S200>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Anti-windup/Disc. Clamping Parallel'
 * '<S201>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S202>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S203>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/D Gain/Disabled'
 * '<S204>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Filter/Disabled'
 * '<S205>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Filter ICs/Disabled'
 * '<S206>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/I Gain/Internal Parameters'
 * '<S207>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Ideal P Gain/Passthrough'
 * '<S208>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Ideal P Gain Fdbk/Disabled'
 * '<S209>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Integrator/Discrete'
 * '<S210>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Integrator ICs/Internal IC'
 * '<S211>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/N Copy/Disabled wSignal Specification'
 * '<S212>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/N Gain/Disabled'
 * '<S213>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/P Copy/Disabled'
 * '<S214>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Parallel P Gain/Internal Parameters'
 * '<S215>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Reset Signal/Disabled'
 * '<S216>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Saturation/Enabled'
 * '<S217>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Saturation Fdbk/Disabled'
 * '<S218>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Sum/Sum_PI'
 * '<S219>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Sum Fdbk/Disabled'
 * '<S220>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tracking Mode/Disabled'
 * '<S221>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tracking Mode Sum/Passthrough'
 * '<S222>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tsamp - Integral/Passthrough'
 * '<S223>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/Tsamp - Ngain/Passthrough'
 * '<S224>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/postSat Signal/Forward_Path'
 * '<S225>' : 'FOCMODE/FOC_Mode/Currloop/SMO1/PLL/PID Controller/preSat Signal/Forward_Path'
 * '<S226>' : 'FOCMODE/FOC_Mode/Currloop/SVPWM/AntiClark'
 * '<S227>' : 'FOCMODE/FOC_Mode/Currloop/SVPWM/ei_t'
 * '<S228>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller'
 * '<S229>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Anti-windup'
 * '<S230>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/D Gain'
 * '<S231>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Filter'
 * '<S232>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Filter ICs'
 * '<S233>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/I Gain'
 * '<S234>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Ideal P Gain'
 * '<S235>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Ideal P Gain Fdbk'
 * '<S236>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Integrator'
 * '<S237>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Integrator ICs'
 * '<S238>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/N Copy'
 * '<S239>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/N Gain'
 * '<S240>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/P Copy'
 * '<S241>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Parallel P Gain'
 * '<S242>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Reset Signal'
 * '<S243>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Saturation'
 * '<S244>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Saturation Fdbk'
 * '<S245>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Sum'
 * '<S246>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Sum Fdbk'
 * '<S247>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tracking Mode'
 * '<S248>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tracking Mode Sum'
 * '<S249>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tsamp - Integral'
 * '<S250>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tsamp - Ngain'
 * '<S251>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/postSat Signal'
 * '<S252>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/preSat Signal'
 * '<S253>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Anti-windup/Disc. Clamping Parallel'
 * '<S254>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone'
 * '<S255>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Anti-windup/Disc. Clamping Parallel/Dead Zone/Enabled'
 * '<S256>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/D Gain/Disabled'
 * '<S257>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Filter/Disabled'
 * '<S258>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Filter ICs/Disabled'
 * '<S259>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/I Gain/Internal Parameters'
 * '<S260>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Ideal P Gain/Passthrough'
 * '<S261>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Ideal P Gain Fdbk/Disabled'
 * '<S262>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Integrator/Discrete'
 * '<S263>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Integrator ICs/Internal IC'
 * '<S264>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/N Copy/Disabled wSignal Specification'
 * '<S265>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/N Gain/Disabled'
 * '<S266>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/P Copy/Disabled'
 * '<S267>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Parallel P Gain/Internal Parameters'
 * '<S268>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Reset Signal/External Reset'
 * '<S269>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Saturation/Enabled'
 * '<S270>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Saturation Fdbk/Disabled'
 * '<S271>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Sum/Sum_PI'
 * '<S272>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Sum Fdbk/Disabled'
 * '<S273>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tracking Mode/Disabled'
 * '<S274>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tracking Mode Sum/Passthrough'
 * '<S275>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tsamp - Integral/Passthrough'
 * '<S276>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/Tsamp - Ngain/Passthrough'
 * '<S277>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/postSat Signal/Forward_Path'
 * '<S278>' : 'FOCMODE/FOC_Mode/Speedloop/PID Controller/preSat Signal/Forward_Path'
 */
#endif                                 /* RTW_HEADER_FOC_Mode_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
