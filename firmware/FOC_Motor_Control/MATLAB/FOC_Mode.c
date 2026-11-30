/*
 * File: FOC_Mode.c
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

#include "FOC_Mode.h"

/* Named constants for Chart: '<S2>/Chart' */
#define IN_AlignStage                  ((uint8_T)1U)
#define IN_IDLE                        ((uint8_T)2U)
#define IN_OpenStage                   ((uint8_T)3U)
#define IN_RunStage                    ((uint8_T)4U)
#define NumBitsPerChar                 8U

/* Exported block parameters */
uint8_T HallState = 0U;                /* Variable: HallState
                                        * Referenced by:
                                        *   '<S1>/Constant1'
                                        *   '<S2>/Constant1'
                                        */

/* Exported data definition */

/* Definition for custom storage class: Struct */
CurrPID_type CurrPID = {
  /* CurrKi */
  35.0F,

  /* CurrKp */
  0.17F
};

Motor_type Motor = {
  /* L */
  0.00535F,

  /* Pn */
  2.0F,

  /* Rs */
  6.97F,

  /* flux */
  0.016884F
};

rt_Simulink_Struct_type rt_Simulink_Struct = {
  /* Gamma */
  100000.0F,

  /* LPFFilter */
  0.3F,

  /* PLLKi */
  640000.0F,

  /* PLLKp */
  1131.2F,

  /* Ts */
  0.0001F
};

/* Block signals and states (default storage) */
DW rtDW;

/* External inputs (root inport signals with default storage) */
ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
ExtY rtY;

/* Real-time model */
static RT_MODEL rtM_;
RT_MODEL *const rtM = &rtM_;
extern real32_T rt_modf_snf(real32_T u0, real32_T u1);
static void rate_scheduler(void);
static real_T rtGetNaN(void);
static real32_T rtGetNaNF(void);
extern real_T rtInf;
extern real_T rtMinusInf;
extern real_T rtNaN;
extern real32_T rtInfF;
extern real32_T rtMinusInfF;
extern real32_T rtNaNF;
static void rt_InitInfAndNaN(size_t realSize);
static boolean_T rtIsInf(real_T value);
static boolean_T rtIsInfF(real32_T value);
static boolean_T rtIsNaN(real_T value);
static boolean_T rtIsNaNF(real32_T value);
typedef struct {
  struct {
    uint32_T wordH;
    uint32_T wordL;
  } words;
} BigEndianIEEEDouble;

typedef struct {
  struct {
    uint32_T wordL;
    uint32_T wordH;
  } words;
} LittleEndianIEEEDouble;

typedef struct {
  union {
    real32_T wordLreal;
    uint32_T wordLuint;
  } wordL;
} IEEESingle;

real_T rtInf;
real_T rtMinusInf;
real_T rtNaN;
real32_T rtInfF;
real32_T rtMinusInfF;
real32_T rtNaNF;
static real_T rtGetInf(void);
static real32_T rtGetInfF(void);
static real_T rtGetMinusInf(void);
static real32_T rtGetMinusInfF(void);

/*
 * Initialize rtNaN needed by the generated code.
 * NaN is initialized as non-signaling. Assumes IEEE.
 */
static real_T rtGetNaN(void)
{
  size_t bitsPerReal = sizeof(real_T) * (NumBitsPerChar);
  real_T nan = 0.0;
  if (bitsPerReal == 32U) {
    nan = rtGetNaNF();
  } else {
    union {
      LittleEndianIEEEDouble bitVal;
      real_T fltVal;
    } tmpVal;

    tmpVal.bitVal.words.wordH = 0xFFF80000U;
    tmpVal.bitVal.words.wordL = 0x00000000U;
    nan = tmpVal.fltVal;
  }

  return nan;
}

/*
 * Initialize rtNaNF needed by the generated code.
 * NaN is initialized as non-signaling. Assumes IEEE.
 */
static real32_T rtGetNaNF(void)
{
  IEEESingle nanF = { { 0.0F } };

  nanF.wordL.wordLuint = 0xFFC00000U;
  return nanF.wordL.wordLreal;
}

/*
 * Initialize the rtInf, rtMinusInf, and rtNaN needed by the
 * generated code. NaN is initialized as non-signaling. Assumes IEEE.
 */
static void rt_InitInfAndNaN(size_t realSize)
{
  (void) (realSize);
  rtNaN = rtGetNaN();
  rtNaNF = rtGetNaNF();
  rtInf = rtGetInf();
  rtInfF = rtGetInfF();
  rtMinusInf = rtGetMinusInf();
  rtMinusInfF = rtGetMinusInfF();
}

/* Test if value is infinite */
static boolean_T rtIsInf(real_T value)
{
  return (boolean_T)((value==rtInf || value==rtMinusInf) ? 1U : 0U);
}

/* Test if single-precision value is infinite */
static boolean_T rtIsInfF(real32_T value)
{
  return (boolean_T)(((value)==rtInfF || (value)==rtMinusInfF) ? 1U : 0U);
}

/* Test if value is not a number */
static boolean_T rtIsNaN(real_T value)
{
  boolean_T result = (boolean_T) 0;
  size_t bitsPerReal = sizeof(real_T) * (NumBitsPerChar);
  if (bitsPerReal == 32U) {
    result = rtIsNaNF((real32_T)value);
  } else {
    union {
      LittleEndianIEEEDouble bitVal;
      real_T fltVal;
    } tmpVal;

    tmpVal.fltVal = value;
    result = (boolean_T)((tmpVal.bitVal.words.wordH & 0x7FF00000) == 0x7FF00000 &&
                         ( (tmpVal.bitVal.words.wordH & 0x000FFFFF) != 0 ||
                          (tmpVal.bitVal.words.wordL != 0) ));
  }

  return result;
}

/* Test if single-precision value is not a number */
static boolean_T rtIsNaNF(real32_T value)
{
  IEEESingle tmp;
  tmp.wordL.wordLreal = value;
  return (boolean_T)( (tmp.wordL.wordLuint & 0x7F800000) == 0x7F800000 &&
                     (tmp.wordL.wordLuint & 0x007FFFFF) != 0 );
}

/*
 * Initialize rtInf needed by the generated code.
 * Inf is initialized as non-signaling. Assumes IEEE.
 */
static real_T rtGetInf(void)
{
  size_t bitsPerReal = sizeof(real_T) * (NumBitsPerChar);
  real_T inf = 0.0;
  if (bitsPerReal == 32U) {
    inf = rtGetInfF();
  } else {
    union {
      LittleEndianIEEEDouble bitVal;
      real_T fltVal;
    } tmpVal;

    tmpVal.bitVal.words.wordH = 0x7FF00000U;
    tmpVal.bitVal.words.wordL = 0x00000000U;
    inf = tmpVal.fltVal;
  }

  return inf;
}

/*
 * Initialize rtInfF needed by the generated code.
 * Inf is initialized as non-signaling. Assumes IEEE.
 */
static real32_T rtGetInfF(void)
{
  IEEESingle infF;
  infF.wordL.wordLuint = 0x7F800000U;
  return infF.wordL.wordLreal;
}

/*
 * Initialize rtMinusInf needed by the generated code.
 * Inf is initialized as non-signaling. Assumes IEEE.
 */
static real_T rtGetMinusInf(void)
{
  size_t bitsPerReal = sizeof(real_T) * (NumBitsPerChar);
  real_T minf = 0.0;
  if (bitsPerReal == 32U) {
    minf = rtGetMinusInfF();
  } else {
    union {
      LittleEndianIEEEDouble bitVal;
      real_T fltVal;
    } tmpVal;

    tmpVal.bitVal.words.wordH = 0xFFF00000U;
    tmpVal.bitVal.words.wordL = 0x00000000U;
    minf = tmpVal.fltVal;
  }

  return minf;
}

/*
 * Initialize rtMinusInfF needed by the generated code.
 * Inf is initialized as non-signaling. Assumes IEEE.
 */
static real32_T rtGetMinusInfF(void)
{
  IEEESingle minfF;
  minfF.wordL.wordLuint = 0xFF800000U;
  return minfF.wordL.wordLreal;
}

/*
 *   This function updates active task flag for each subrate.
 * The function is called at model base rate, hence the
 * generated code self-manages all its subrates.
 */
static void rate_scheduler(void)
{
  /* Compute which subrates run during the next base time step.  Subrates
   * are an integer multiple of the base rate counter.  Therefore, the subtask
   * counter is reset when it reaches its limit (zero means run).
   */
  (rtM->Timing.TaskCounters.TID[1])++;
  if ((rtM->Timing.TaskCounters.TID[1]) > 9) {/* Sample time: [0.001s, 0.0s] */
    rtM->Timing.TaskCounters.TID[1] = 0;
  }
}

real32_T rt_modf_snf(real32_T u0, real32_T u1)
{
  real32_T q;
  real32_T y;
  boolean_T yEq;
  y = u0;
  if (u1 == 0.0F) {
    if (u0 == 0.0F) {
      y = u1;
    }
  } else if (rtIsNaNF(u0) || rtIsNaNF(u1) || rtIsInfF(u0)) {
    y = (rtNaNF);
  } else if (u0 == 0.0F) {
    y = 0.0F / u1;
  } else if (rtIsInfF(u1)) {
    if ((u1 < 0.0F) != (u0 < 0.0F)) {
      y = u1;
    }
  } else {
    y = fmodf(u0, u1);
    yEq = (y == 0.0F);
    if ((!yEq) && (u1 > floorf(u1))) {
      q = fabsf(u0 / u1);
      yEq = !(fabsf(q - floorf(q + 0.5F)) > FLT_EPSILON * q);
    }

    if (yEq) {
      y = u1 * 0.0F;
    } else if ((u0 < 0.0F) != (u1 < 0.0F)) {
      y += u1;
    }
  }

  return y;
}

/* Model step function */
void FOC_Mode_step(void)
{
  real32_T DiscreteTimeIntegrator;
  real32_T Integrator;
  real32_T Integrator_f;
  real32_T rtb_Add1_d;
  real32_T rtb_Add1_l;
  real32_T rtb_Add1_n;
  real32_T rtb_Add5;
  real32_T rtb_Add8;
  real32_T rtb_Add_c;
  real32_T rtb_Add_do;
  real32_T rtb_Add_fl;
  real32_T rtb_Delay;
  real32_T rtb_Gain1_l;
  real32_T rtb_Gain_g;
  real32_T rtb_Max;
  real32_T rtb_Mod1;
  real32_T rtb_SignPreIntegrator;
  real32_T rtb_Sum;
  real32_T rtb_Switch;
  real32_T rtb_ZeroGain_ep;
  real32_T rtb_ZeroGain_j;
  real32_T rtb_ZeroGain_m;
  uint32_T Currloop_PREV_T_tmp;
  uint32_T Speedloop_ELAPS_T;
  uint32_T SwitchCaseActionSubsystem2_ELAP;
  int8_T rtAction;
  int8_T rtPrevAction;

  /* Outputs for Atomic SubSystem: '<Root>/FOC_Mode' */
  if (rtM->Timing.TaskCounters.TID[1] == 0) {
    /* Switch: '<S1>/Switch' incorporates:
     *  Constant: '<S1>/Constant1'
     *  Inport: '<Root>/HALLSpeed'
     *  UnitDelay: '<S1>/Unit Delay1'
     */
    if (HallState != 0) {
      rtb_Switch = rtDW.UnitDelay1_DSTATE;
    } else {
      rtb_Switch = rtU.HALLSpeed;
    }

    /* End of Switch: '<S1>/Switch' */

    /* S-Function (fcgen): '<S1>/Function-Call Generator1' incorporates:
     *  SubSystem: '<S1>/Speedloop'
     */
    if (rtDW.Speedloop_RESET_ELAPS_T) {
      Speedloop_ELAPS_T = 0U;
    } else {
      Speedloop_ELAPS_T = rtM->Timing.clockTick1 - rtDW.Speedloop_PREV_T;
    }

    rtDW.Speedloop_PREV_T = rtM->Timing.clockTick1;
    rtDW.Speedloop_RESET_ELAPS_T = false;

    /* Sum: '<S3>/Add' incorporates:
     *  Inport: '<Root>/SpeedRef'
     */
    rtb_Switch = rtU.SpeedRef - rtb_Switch;

    /* DiscreteIntegrator: '<S262>/Integrator' incorporates:
     *  UnitDelay: '<S1>/Unit Delay'
     */
    if (rtDW.Integrator_SYSTEM_ENABLE != 0) {
      /* DiscreteIntegrator: '<S262>/Integrator' */
      Integrator = rtDW.Integrator_DSTATE;
    } else if ((rtDW.RestsSingal != 0.0) || (rtDW.Integrator_PrevResetState != 0))
    {
      rtDW.Integrator_DSTATE = 0.0F;

      /* DiscreteIntegrator: '<S262>/Integrator' */
      Integrator = rtDW.Integrator_DSTATE;
    } else {
      /* DiscreteIntegrator: '<S262>/Integrator' */
      Integrator = 0.001F * (real32_T)Speedloop_ELAPS_T * rtDW.Integrator_PREV_U
        + rtDW.Integrator_DSTATE;
    }

    /* End of DiscreteIntegrator: '<S262>/Integrator' */

    /* Sum: '<S271>/Sum' incorporates:
     *  Gain: '<S267>/Proportional Gain'
     */
    rtb_Sum = 0.003389F * rtb_Switch + Integrator;

    /* DeadZone: '<S255>/DeadZone' incorporates:
     *  Saturate: '<S269>/Saturation'
     */
    if (rtb_Sum > 3.0F) {
      rtb_SignPreIntegrator = rtb_Sum - 3.0F;

      /* Saturate: '<S269>/Saturation' */
      rtDW.Saturation = 3.0F;
    } else {
      if (rtb_Sum >= -3.0F) {
        rtb_SignPreIntegrator = 0.0F;
      } else {
        rtb_SignPreIntegrator = rtb_Sum - -3.0F;
      }

      if (rtb_Sum < -3.0F) {
        /* Saturate: '<S269>/Saturation' */
        rtDW.Saturation = -3.0F;
      } else {
        /* Saturate: '<S269>/Saturation' */
        rtDW.Saturation = rtb_Sum;
      }
    }

    /* End of DeadZone: '<S255>/DeadZone' */

    /* Gain: '<S259>/Integral Gain' */
    rtb_Switch *= 0.000144F;

    /* Update for DiscreteIntegrator: '<S262>/Integrator' incorporates:
     *  UnitDelay: '<S1>/Unit Delay'
     */
    rtDW.Integrator_SYSTEM_ENABLE = 0U;
    rtDW.Integrator_DSTATE = Integrator;
    if (rtDW.RestsSingal > 0.0) {
      rtDW.Integrator_PrevResetState = 1;
    } else if (rtDW.RestsSingal < 0.0) {
      rtDW.Integrator_PrevResetState = -1;
    } else if (rtDW.RestsSingal == 0.0) {
      rtDW.Integrator_PrevResetState = 0;
    } else {
      rtDW.Integrator_PrevResetState = 2;
    }

    /* Signum: '<S253>/SignPreSat' */
    if (rtb_SignPreIntegrator < 0.0F) {
      rtb_Add_do = -1.0F;
    } else if (rtb_SignPreIntegrator > 0.0F) {
      rtb_Add_do = 1.0F;
    } else if (rtb_SignPreIntegrator == 0.0F) {
      rtb_Add_do = 0.0F;
    } else {
      rtb_Add_do = (rtNaNF);
    }

    /* End of Signum: '<S253>/SignPreSat' */

    /* Signum: '<S253>/SignPreIntegrator' */
    if (rtb_Switch < 0.0F) {
      Integrator = -1.0F;
    } else if (rtb_Switch > 0.0F) {
      Integrator = 1.0F;
    } else if (rtb_Switch == 0.0F) {
      Integrator = 0.0F;
    } else {
      Integrator = (rtNaNF);
    }

    /* End of Signum: '<S253>/SignPreIntegrator' */

    /* Switch: '<S253>/Switch' incorporates:
     *  DataTypeConversion: '<S253>/DataTypeConv1'
     *  DataTypeConversion: '<S253>/DataTypeConv2'
     *  Gain: '<S253>/ZeroGain'
     *  Logic: '<S253>/AND3'
     *  RelationalOperator: '<S253>/Equal1'
     *  RelationalOperator: '<S253>/NotEqual'
     */
    if ((0.0F * rtb_Sum != rtb_SignPreIntegrator) && ((int8_T)rtb_Add_do ==
         (int8_T)Integrator)) {
      /* Update for DiscreteIntegrator: '<S262>/Integrator' incorporates:
       *  Constant: '<S253>/Constant1'
       */
      rtDW.Integrator_PREV_U = 0.0F;
    } else {
      /* Update for DiscreteIntegrator: '<S262>/Integrator' */
      rtDW.Integrator_PREV_U = rtb_Switch;
    }

    /* End of Switch: '<S253>/Switch' */
    /* End of Outputs for S-Function (fcgen): '<S1>/Function-Call Generator1' */
  }

  /* S-Function (fcgen): '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/Currloop'
   */
  if (rtDW.Currloop_RESET_ELAPS_T) {
    Speedloop_ELAPS_T = 0U;
  } else {
    Speedloop_ELAPS_T = rtM->Timing.clockTick0 - rtDW.Currloop_PREV_T;
  }

  /* Update for IfAction SubSystem: '<S2>/Switch Case Action Subsystem2' incorporates:
   *  ActionPort: '<S14>/Action Port'
   */
  /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem2' incorporates:
   *  ActionPort: '<S14>/Action Port'
   */
  /* SwitchCase: '<S2>/Switch Case' */
  Currloop_PREV_T_tmp = rtM->Timing.clockTick0;

  /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem2' */
  /* End of Update for SubSystem: '<S2>/Switch Case Action Subsystem2' */
  rtDW.Currloop_PREV_T = Currloop_PREV_T_tmp;
  rtDW.Currloop_RESET_ELAPS_T = false;

  /* Sum: '<S6>/Add1' incorporates:
   *  Gain: '<S6>/Gain'
   *  Gain: '<S6>/Gain2'
   *  Inport: '<Root>/ia'
   *  Inport: '<Root>/ib'
   *  Inport: '<Root>/ic'
   *  Sum: '<S6>/Add'
   */
  rtb_Add1_d = 0.666666687F * rtU.ia - (rtU.ib + rtU.ic) * 0.333333343F;

  /* Chart: '<S2>/Chart' */
  if (rtDW.temporalCounter_i1 < 32767U) {
    rtDW.temporalCounter_i1++;
  }

  if (rtDW.is_active_c3_FOC_Mode == 0U) {
    rtDW.is_active_c3_FOC_Mode = 1U;
    rtDW.is_c3_FOC_Mode = IN_IDLE;
  } else {
    switch (rtDW.is_c3_FOC_Mode) {
     case IN_AlignStage:
      if (rtDW.temporalCounter_i1 >= 1000) {
        rtDW.is_c3_FOC_Mode = IN_OpenStage;
        rtDW.temporalCounter_i1 = 0U;
        rtDW.cnt = 0.0;
        rtDW.ZReset = 0.0;
      } else {
        rtDW.Motor_state = 2.0;
        rtDW.RestsSingal = 0.0;
      }
      break;

     case IN_IDLE:
      rtDW.is_c3_FOC_Mode = IN_AlignStage;
      rtDW.temporalCounter_i1 = 0U;
      break;

     case IN_OpenStage:
      if (rtDW.temporalCounter_i1 >= 30000) {
        rtDW.is_c3_FOC_Mode = IN_RunStage;
      } else {
        if (rtDW.cnt <= 1.0) {
          rtDW.ZReset = 1.0;
        }

        rtDW.cnt = 1.0;
        rtDW.Motor_state = 3.0;
        rtDW.RestsSingal = 0.0;
      }
      break;

     default:
      /* case IN_RunStage: */
      rtDW.Motor_state = 4.0;
      rtDW.RestsSingal = 1.0;
      break;
    }
  }

  /* End of Chart: '<S2>/Chart' */

  /* SwitchCase: '<S2>/Switch Case' */
  rtPrevAction = rtDW.SwitchCase_ActiveSubsystem;
  rtAction = -1;
  switch ((int32_T)rtDW.Motor_state) {
   case 1:
    rtAction = 0;
    break;

   case 2:
    rtAction = 1;
    break;

   case 3:
    rtAction = 2;
    break;

   case 4:
    rtAction = 3;
    break;
  }

  rtDW.SwitchCase_ActiveSubsystem = rtAction;
  switch (rtAction) {
   case 0:
    /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem' incorporates:
     *  ActionPort: '<S12>/Action Port'
     */
    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S12>/Constant'
     *  SignalConversion generated from: '<S12>/theta_fd'
     */
    rtDW.Merge1 = 0.0F;

    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S12>/Constant1'
     *  SignalConversion generated from: '<S12>/iq_ref'
     */
    rtDW.Merge = 0.0F;

    /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem' */
    break;

   case 1:
    /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem1' incorporates:
     *  ActionPort: '<S13>/Action Port'
     */
    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S13>/Constant1'
     *  SignalConversion generated from: '<S13>/theta_fd'
     */
    rtDW.Merge1 = 0.0F;

    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S13>/Constant'
     *  SignalConversion generated from: '<S13>/iq_ref'
     */
    rtDW.Merge = 1.0F;

    /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem1' */
    break;

   case 2:
    if (rtAction != rtPrevAction) {
      rtDW.SwitchCaseActionSubsystem2_RESE = true;

      /* Enable for IfAction SubSystem: '<S2>/Switch Case Action Subsystem2' incorporates:
       *  ActionPort: '<S14>/Action Port'
       */
      /* Enable for SwitchCase: '<S2>/Switch Case' incorporates:
       *  DiscreteIntegrator: '<S14>/Discrete-Time Integrator'
       *  DiscreteIntegrator: '<S14>/Discrete-Time Integrator1'
       */
      rtDW.DiscreteTimeIntegrator_SYSTEM_n = 1U;
      rtDW.DiscreteTimeIntegrator1_SYSTEM_ = 1U;

      /* End of Enable for SubSystem: '<S2>/Switch Case Action Subsystem2' */
    }

    /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem2' incorporates:
     *  ActionPort: '<S14>/Action Port'
     */
    if (rtDW.SwitchCaseActionSubsystem2_RESE) {
      SwitchCaseActionSubsystem2_ELAP = 0U;
    } else {
      SwitchCaseActionSubsystem2_ELAP = Currloop_PREV_T_tmp -
        rtDW.SwitchCaseActionSubsystem2_PREV;
    }

    rtDW.SwitchCaseActionSubsystem2_PREV = Currloop_PREV_T_tmp;
    rtDW.SwitchCaseActionSubsystem2_RESE = false;

    /* Merge: '<S2>/Merge' incorporates:
     *  Constant: '<S14>/Constant'
     *  SignalConversion generated from: '<S14>/iq_ref'
     */
    rtDW.Merge = 1.0F;

    /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */
    if (rtDW.DiscreteTimeIntegrator_SYSTEM_n != 0) {
      /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */
      rtb_Switch = rtDW.DiscreteTimeIntegrator_DSTATE_c;
    } else if ((rtDW.ZReset > 0.0) && (rtDW.DiscreteTimeIntegrator_PrevRese <= 0))
    {
      rtDW.DiscreteTimeIntegrator_DSTATE_c = 0.0F;

      /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */
      rtb_Switch = rtDW.DiscreteTimeIntegrator_DSTATE_c;
    } else {
      /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */
      rtb_Switch = 0.0001F * (real32_T)SwitchCaseActionSubsystem2_ELAP *
        rtDW.DiscreteTimeIntegrator_PREV_U_p +
        rtDW.DiscreteTimeIntegrator_DSTATE_c;
    }

    /* End of DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */

    /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
    if (rtDW.DiscreteTimeIntegrator1_SYSTEM_ != 0) {
      /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
      Integrator = rtDW.DiscreteTimeIntegrator1_DSTATE;
    } else if ((rtDW.ZReset > 0.0) && (rtDW.DiscreteTimeIntegrator1_PrevRes <= 0))
    {
      rtDW.DiscreteTimeIntegrator1_DSTATE = 0.0F;

      /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
      Integrator = rtDW.DiscreteTimeIntegrator1_DSTATE;
    } else {
      /* DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
      Integrator = 0.0001F * (real32_T)SwitchCaseActionSubsystem2_ELAP *
        rtDW.DiscreteTimeIntegrator1_PREV_U +
        rtDW.DiscreteTimeIntegrator1_DSTATE;
    }

    /* End of DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */

    /* Merge: '<S2>/Merge1' incorporates:
     *  Constant: '<S14>/Constant3'
     *  Math: '<S14>/Math Function'
     */
    rtDW.Merge1 = rt_modf_snf(Integrator, 6.28318548F);

    /* Update for DiscreteIntegrator: '<S14>/Discrete-Time Integrator' incorporates:
     *  Gain: '<S14>/Gain1'
     *  Product: '<S14>/Product'
     */
    rtDW.DiscreteTimeIntegrator_SYSTEM_n = 0U;
    rtDW.DiscreteTimeIntegrator_DSTATE_c = rtb_Switch;
    if (rtDW.ZReset > 0.0) {
      rtDW.DiscreteTimeIntegrator_PrevRese = 1;
    } else if (rtDW.ZReset < 0.0) {
      rtDW.DiscreteTimeIntegrator_PrevRese = -1;
    } else if (rtDW.ZReset == 0.0) {
      rtDW.DiscreteTimeIntegrator_PrevRese = 0;
    } else {
      rtDW.DiscreteTimeIntegrator_PrevRese = 2;
    }

    rtDW.DiscreteTimeIntegrator_PREV_U_p = Motor.Pn * 62.8318558F * 0.333333343F;

    /* End of Update for DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */

    /* Update for DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
    rtDW.DiscreteTimeIntegrator1_SYSTEM_ = 0U;
    rtDW.DiscreteTimeIntegrator1_DSTATE = Integrator;
    if (rtDW.ZReset > 0.0) {
      rtDW.DiscreteTimeIntegrator1_PrevRes = 1;
    } else if (rtDW.ZReset < 0.0) {
      rtDW.DiscreteTimeIntegrator1_PrevRes = -1;
    } else if (rtDW.ZReset == 0.0) {
      rtDW.DiscreteTimeIntegrator1_PrevRes = 0;
    } else {
      rtDW.DiscreteTimeIntegrator1_PrevRes = 2;
    }

    rtDW.DiscreteTimeIntegrator1_PREV_U = rtb_Switch;

    /* End of Update for DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
    /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem2' */
    break;

   case 3:
    /* Switch: '<S2>/Switch' incorporates:
     *  Constant: '<S2>/Constant1'
     */
    if (HallState != 0) {
      /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem3' incorporates:
       *  ActionPort: '<S15>/Action Port'
       */
      /* Merge: '<S2>/Merge1' incorporates:
       *  Inport: '<S15>/theta_Close'
       *  UnitDelay: '<S2>/Unit Delay'
       */
      rtDW.Merge1 = rtDW.UnitDelay_DSTATE_p;

      /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem3' */
    } else {
      /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem3' incorporates:
       *  ActionPort: '<S15>/Action Port'
       */
      /* Merge: '<S2>/Merge1' incorporates:
       *  Inport: '<Root>/HALLTheat'
       *  Inport: '<S15>/theta_Close'
       */
      rtDW.Merge1 = rtU.HALLTheat;

      /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem3' */
    }

    /* End of Switch: '<S2>/Switch' */

    /* Outputs for IfAction SubSystem: '<S2>/Switch Case Action Subsystem3' incorporates:
     *  ActionPort: '<S15>/Action Port'
     */
    /* Merge: '<S2>/Merge' incorporates:
     *  Inport: '<S15>/iq_CloseRef'
     */
    rtDW.Merge = rtDW.Saturation;

    /* End of Outputs for SubSystem: '<S2>/Switch Case Action Subsystem3' */
    break;
  }

  /* Trigonometry: '<S2>/Cos' */
  rtb_Add5 = cosf(rtDW.Merge1);

  /* Gain: '<S6>/Gain1' incorporates:
   *  Inport: '<Root>/ib'
   *  Inport: '<Root>/ic'
   *  Sum: '<S6>/Add2'
   */
  rtb_Gain1_l = (rtU.ib - rtU.ic) * 0.577350259F;

  /* Trigonometry: '<S2>/Sin' */
  rtb_Switch = sinf(rtDW.Merge1);

  /* Sum: '<S8>/Add1' incorporates:
   *  Constant: '<S8>/Constant5'
   *  Product: '<S9>/Product'
   *  Product: '<S9>/Product1'
   *  Sum: '<S9>/Add'
   */
  Integrator = 0.0F - (rtb_Add1_d * rtb_Add5 + rtb_Gain1_l * rtb_Switch);

  /* DiscreteIntegrator: '<S105>/Integrator' */
  if (rtDW.Integrator_SYSTEM_ENABLE_g != 0) {
    /* DiscreteIntegrator: '<S105>/Integrator' */
    rtb_Sum = rtDW.Integrator_DSTATE_c;
  } else {
    /* DiscreteIntegrator: '<S105>/Integrator' */
    rtb_Sum = 0.0001F * (real32_T)Speedloop_ELAPS_T * rtDW.Integrator_PREV_U_f +
      rtDW.Integrator_DSTATE_c;
  }

  /* End of DiscreteIntegrator: '<S105>/Integrator' */

  /* Sum: '<S114>/Sum' incorporates:
   *  Constant: '<S8>/Constant7'
   *  Product: '<S110>/PProd Out'
   */
  rtb_SignPreIntegrator = Integrator * CurrPID.CurrKp + rtb_Sum;

  /* Saturate: '<S112>/Saturation' */
  if (rtb_SignPreIntegrator > 12.4707661F) {
    rtb_Max = 12.4707661F;
  } else if (rtb_SignPreIntegrator < -12.4707661F) {
    rtb_Max = -12.4707661F;
  } else {
    rtb_Max = rtb_SignPreIntegrator;
  }

  /* End of Saturate: '<S112>/Saturation' */

  /* Sum: '<S8>/Add' incorporates:
   *  Product: '<S9>/Product2'
   *  Product: '<S9>/Product3'
   *  Sum: '<S9>/Add1'
   */
  rtb_Add_do = rtDW.Merge - (rtb_Gain1_l * rtb_Add5 - rtb_Add1_d * rtb_Switch);

  /* DiscreteIntegrator: '<S155>/Integrator' */
  if (rtDW.Integrator_SYSTEM_ENABLE_gq != 0) {
    /* DiscreteIntegrator: '<S155>/Integrator' */
    Integrator_f = rtDW.Integrator_DSTATE_m;
  } else {
    /* DiscreteIntegrator: '<S155>/Integrator' */
    Integrator_f = 0.0001F * (real32_T)Speedloop_ELAPS_T
      * rtDW.Integrator_PREV_U_h + rtDW.Integrator_DSTATE_m;
  }

  /* End of DiscreteIntegrator: '<S155>/Integrator' */

  /* Sum: '<S164>/Sum' incorporates:
   *  Constant: '<S8>/Constant9'
   *  Product: '<S160>/PProd Out'
   */
  rtb_Add1_n = rtb_Add_do * CurrPID.CurrKp + Integrator_f;

  /* Saturate: '<S162>/Saturation' */
  if (rtb_Add1_n > 12.4707661F) {
    rtb_Gain_g = 12.4707661F;
  } else if (rtb_Add1_n < -12.4707661F) {
    rtb_Gain_g = -12.4707661F;
  } else {
    rtb_Gain_g = rtb_Add1_n;
  }

  /* End of Saturate: '<S162>/Saturation' */

  /* Sum: '<S4>/Add' incorporates:
   *  Product: '<S4>/Product'
   *  Product: '<S4>/Product1'
   */
  rtb_Add_fl = rtb_Max * rtb_Add5 - rtb_Gain_g * rtb_Switch;

  /* Sum: '<S4>/Add1' incorporates:
   *  Product: '<S4>/Product2'
   *  Product: '<S4>/Product3'
   */
  rtb_Gain_g = rtb_Max * rtb_Switch + rtb_Gain_g * rtb_Add5;

  /* Gain: '<S18>/Gain1' incorporates:
   *  Gain: '<S18>/Gain7'
   */
  rtb_Delay = Motor.L * rtb_Add1_d;

  /* Sum: '<S18>/Add1' incorporates:
   *  Gain: '<S18>/Gain1'
   *  UnitDelay: '<S18>/Unit Delay'
   */
  rtb_Max = rtDW.UnitDelay_DSTATE_m - rtb_Delay;

  /* Gain: '<S18>/Gain3' incorporates:
   *  Gain: '<S18>/Gain9'
   */
  rtb_ZeroGain_ep = Motor.L * rtb_Gain1_l;

  /* Sum: '<S18>/Add3' incorporates:
   *  Gain: '<S18>/Gain3'
   *  UnitDelay: '<S18>/Unit Delay1'
   */
  rtb_Switch = rtDW.UnitDelay1_DSTATE_b - rtb_ZeroGain_ep;

  /* Sum: '<S18>/Add5' incorporates:
   *  Constant: '<S18>/Constant'
   *  Math: '<S18>/Math Function'
   *  Math: '<S18>/Math Function1'
   *  Math: '<S18>/Math Function2'
   *  Sum: '<S18>/Add4'
   *
   * About '<S18>/Math Function':
   *  Operator: magnitude^2
   *
   * About '<S18>/Math Function1':
   *  Operator: magnitude^2
   *
   * About '<S18>/Math Function2':
   *  Operator: magnitude^2
   */
  rtb_Add5 = Motor.flux * Motor.flux - (rtb_Max * rtb_Max + rtb_Switch *
    rtb_Switch);

  /* Sum: '<S18>/Add8' incorporates:
   *  Constant: '<S18>/Constant1'
   *  Gain: '<S18>/Gain'
   *  Gain: '<S18>/Gain4'
   *  Product: '<S18>/Product1'
   *  Sum: '<S18>/Add'
   *  Sum: '<S18>/Add6'
   *  UnitDelay: '<S18>/Unit Delay'
   */
  rtb_Add8 = ((rtb_Add_fl - Motor.Rs * rtb_Add1_d) + rt_Simulink_Struct.Gamma *
              rtb_Max * rtb_Add5) * rt_Simulink_Struct.Ts +
    rtDW.UnitDelay_DSTATE_m;

  /* DiscreteIntegrator: '<S17>/Discrete-Time Integrator' */
  if (rtDW.DiscreteTimeIntegrator_SYSTEM_E != 0) {
    /* DiscreteIntegrator: '<S17>/Discrete-Time Integrator' */
    DiscreteTimeIntegrator = rtDW.DiscreteTimeIntegrator_DSTATE;
  } else {
    /* DiscreteIntegrator: '<S17>/Discrete-Time Integrator' */
    DiscreteTimeIntegrator = 0.0001F * (real32_T)Speedloop_ELAPS_T
      * rtDW.DiscreteTimeIntegrator_PREV_U + rtDW.DiscreteTimeIntegrator_DSTATE;
  }

  /* End of DiscreteIntegrator: '<S17>/Discrete-Time Integrator' */

  /* Math: '<S17>/Mod1' incorporates:
   *  Constant: '<S17>/Constant1'
   */
  rtb_Mod1 = rt_modf_snf(DiscreteTimeIntegrator, 6.28318548F);

  /* Sum: '<S18>/Add9' incorporates:
   *  Constant: '<S18>/Constant2'
   *  Gain: '<S18>/Gain2'
   *  Gain: '<S18>/Gain5'
   *  Product: '<S18>/Product2'
   *  Sum: '<S18>/Add2'
   *  Sum: '<S18>/Add7'
   *  UnitDelay: '<S18>/Unit Delay1'
   */
  rtb_Add5 = (rtb_Add5 * rtb_Switch * rt_Simulink_Struct.Gamma + (rtb_Gain_g -
    Motor.Rs * rtb_Gain1_l)) * rt_Simulink_Struct.Ts + rtDW.UnitDelay1_DSTATE_b;

  /* Sum: '<S17>/Add' incorporates:
   *  Gain: '<S18>/Gain10'
   *  Gain: '<S18>/Gain8'
   *  Product: '<S17>/Product'
   *  Product: '<S17>/Product1'
   *  Sum: '<S18>/Add10'
   *  Sum: '<S18>/Add11'
   *  Trigonometry: '<S17>/Sin'
   *  Trigonometry: '<S17>/Sin1'
   */
  rtb_Max = (rtb_Add5 - rtb_ZeroGain_ep) * (1.0F / Motor.flux) * cosf(rtb_Mod1)
    - (rtb_Add8 - rtb_Delay) * (1.0F / Motor.flux) * sinf(rtb_Mod1);

  /* DiscreteIntegrator: '<S53>/Integrator' */
  if (rtDW.Integrator_SYSTEM_ENABLE_i != 0) {
    /* DiscreteIntegrator: '<S53>/Integrator' */
    rtb_Add1_d = rtDW.Integrator_DSTATE_cv;
  } else {
    /* DiscreteIntegrator: '<S53>/Integrator' */
    rtb_Add1_d = 0.0001F * (real32_T)Speedloop_ELAPS_T
      * rtDW.Integrator_PREV_U_n + rtDW.Integrator_DSTATE_cv;
  }

  /* End of DiscreteIntegrator: '<S53>/Integrator' */

  /* Sum: '<S62>/Sum' incorporates:
   *  Gain: '<S58>/Proportional Gain'
   */
  rtb_Switch = rt_Simulink_Struct.PLLKp * rtb_Max + rtb_Add1_d;

  /* Saturate: '<S60>/Saturation' */
  if (rtb_Switch > 15707.9629F) {
    rtb_Gain1_l = 15707.9629F;
  } else if (rtb_Switch < -15707.9629F) {
    rtb_Gain1_l = -15707.9629F;
  } else {
    rtb_Gain1_l = rtb_Switch;
  }

  /* End of Saturate: '<S60>/Saturation' */

  /* Delay: '<S16>/Delay' */
  rtb_Delay = rtDW.Delay_DSTATE;

  /* Sum: '<S16>/Add2' incorporates:
   *  Constant: '<S16>/Constant2'
   *  Gain: '<S7>/Gain2'
   *  Gain: '<S7>/Gain3'
   *  Product: '<S16>/Product2'
   *  Sum: '<S16>/Add1'
   */
  rtb_Delay += (1.0F / Motor.Pn * rtb_Gain1_l * 9.54929638F - rtb_Delay) *
    rt_Simulink_Struct.LPFFilter;

  /* Gain: '<S44>/ZeroGain' */
  rtb_ZeroGain_ep = 0.0F * rtb_Switch;

  /* DeadZone: '<S46>/DeadZone' */
  if (rtb_Switch > 15707.9629F) {
    rtb_Switch -= 15707.9629F;
  } else if (rtb_Switch >= -15707.9629F) {
    rtb_Switch = 0.0F;
  } else {
    rtb_Switch -= -15707.9629F;
  }

  /* End of DeadZone: '<S46>/DeadZone' */

  /* Gain: '<S50>/Integral Gain' */
  rtb_Max *= rt_Simulink_Struct.PLLKi;

  /* Gain: '<S96>/ZeroGain' */
  rtb_ZeroGain_j = 0.0F * rtb_SignPreIntegrator;

  /* DeadZone: '<S98>/DeadZone' */
  if (rtb_SignPreIntegrator > 12.4707661F) {
    rtb_SignPreIntegrator -= 12.4707661F;
  } else if (rtb_SignPreIntegrator >= -12.4707661F) {
    rtb_SignPreIntegrator = 0.0F;
  } else {
    rtb_SignPreIntegrator -= -12.4707661F;
  }

  /* End of DeadZone: '<S98>/DeadZone' */

  /* Product: '<S102>/IProd Out' incorporates:
   *  Constant: '<S8>/Constant6'
   */
  Integrator *= CurrPID.CurrKi;

  /* Gain: '<S146>/ZeroGain' */
  rtb_ZeroGain_m = 0.0F * rtb_Add1_n;

  /* DeadZone: '<S148>/DeadZone' */
  if (rtb_Add1_n > 12.4707661F) {
    rtb_Add1_n -= 12.4707661F;
  } else if (rtb_Add1_n >= -12.4707661F) {
    rtb_Add1_n = 0.0F;
  } else {
    rtb_Add1_n -= -12.4707661F;
  }

  /* End of DeadZone: '<S148>/DeadZone' */

  /* Product: '<S152>/IProd Out' incorporates:
   *  Constant: '<S8>/Constant8'
   */
  rtb_Add_do *= CurrPID.CurrKi;

  /* Signum: '<S146>/SignPreSat' */
  if (rtb_Add1_n < 0.0F) {
    rtb_Add1_l = -1.0F;
  } else if (rtb_Add1_n > 0.0F) {
    rtb_Add1_l = 1.0F;
  } else if (rtb_Add1_n == 0.0F) {
    rtb_Add1_l = 0.0F;
  } else {
    rtb_Add1_l = (rtNaNF);
  }

  /* End of Signum: '<S146>/SignPreSat' */

  /* Signum: '<S146>/SignPreIntegrator' */
  if (rtb_Add_do < 0.0F) {
    rtb_Add_c = -1.0F;
  } else if (rtb_Add_do > 0.0F) {
    rtb_Add_c = 1.0F;
  } else if (rtb_Add_do == 0.0F) {
    rtb_Add_c = 0.0F;
  } else {
    rtb_Add_c = (rtNaNF);
  }

  /* End of Signum: '<S146>/SignPreIntegrator' */

  /* Switch: '<S146>/Switch' incorporates:
   *  DataTypeConversion: '<S146>/DataTypeConv1'
   *  DataTypeConversion: '<S146>/DataTypeConv2'
   *  Logic: '<S146>/AND3'
   *  RelationalOperator: '<S146>/Equal1'
   *  RelationalOperator: '<S146>/NotEqual'
   */
  if ((rtb_ZeroGain_m != rtb_Add1_n) && ((int8_T)rtb_Add1_l == (int8_T)rtb_Add_c))
  {
    /* Update for DiscreteIntegrator: '<S155>/Integrator' incorporates:
     *  Constant: '<S146>/Constant1'
     */
    rtDW.Integrator_PREV_U_h = 0.0F;
  } else {
    /* Update for DiscreteIntegrator: '<S155>/Integrator' */
    rtDW.Integrator_PREV_U_h = rtb_Add_do;
  }

  /* End of Switch: '<S146>/Switch' */

  /* Gain: '<S226>/Gain' */
  rtb_Add1_n = -0.5F * rtb_Add_fl;

  /* Gain: '<S226>/Gain1' */
  rtb_Gain_g *= 0.866025388F;

  /* Sum: '<S226>/Add' */
  rtb_Add_do = rtb_Add1_n + rtb_Gain_g;

  /* Sum: '<S226>/Add1' */
  rtb_Add1_n -= rtb_Gain_g;

  /* Gain: '<S227>/Gain' incorporates:
   *  MinMax: '<S227>/Max'
   *  MinMax: '<S227>/Min'
   *  Sum: '<S227>/Add'
   */
  rtb_Gain_g = (fminf(fminf(rtb_Add_fl, rtb_Add_do), rtb_Add1_n) + fmaxf(fmaxf
    (rtb_Add_fl, rtb_Add_do), rtb_Add1_n)) * -0.5F;

  /* Outport: '<Root>/tABC' incorporates:
   *  Constant: '<S11>/Constant'
   *  Gain: '<S11>/Gain'
   *  Gain: '<S11>/Gain1'
   *  Inport: '<Root>/vbus'
   *  Product: '<S11>/Divide'
   *  Sum: '<S11>/Add'
   *  Sum: '<S11>/Add1'
   */
  rtY.tABC[0] = (-(rtb_Gain_g + rtb_Add_fl) / rtU.vbus + 0.5F) * 8000.0F;
  rtY.tABC[1] = (-(rtb_Gain_g + rtb_Add_do) / rtU.vbus + 0.5F) * 8000.0F;
  rtY.tABC[2] = (-(rtb_Gain_g + rtb_Add1_n) / rtU.vbus + 0.5F) * 8000.0F;

  /* Update for UnitDelay: '<S2>/Unit Delay' */
  rtDW.UnitDelay_DSTATE_p = rtb_Mod1;

  /* Update for SwitchCase: '<S2>/Switch Case' */
  if (rtDW.SwitchCase_ActiveSubsystem == 2) {
    /* Update for IfAction SubSystem: '<S2>/Switch Case Action Subsystem2' incorporates:
     *  ActionPort: '<S14>/Action Port'
     */
    rtDW.SwitchCaseActionSubsystem2_PREV = Currloop_PREV_T_tmp;
    rtDW.SwitchCaseActionSubsystem2_RESE = false;

    /* End of Update for SubSystem: '<S2>/Switch Case Action Subsystem2' */
  }

  /* Update for DiscreteIntegrator: '<S105>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE_g = 0U;
  rtDW.Integrator_DSTATE_c = rtb_Sum;

  /* Signum: '<S96>/SignPreSat' */
  if (rtb_SignPreIntegrator < 0.0F) {
    rtb_Add_do = -1.0F;
  } else if (rtb_SignPreIntegrator > 0.0F) {
    rtb_Add_do = 1.0F;
  } else if (rtb_SignPreIntegrator == 0.0F) {
    rtb_Add_do = 0.0F;
  } else {
    rtb_Add_do = (rtNaNF);
  }

  /* End of Signum: '<S96>/SignPreSat' */

  /* Signum: '<S96>/SignPreIntegrator' */
  if (Integrator < 0.0F) {
    rtb_Sum = -1.0F;
  } else if (Integrator > 0.0F) {
    rtb_Sum = 1.0F;
  } else if (Integrator == 0.0F) {
    rtb_Sum = 0.0F;
  } else {
    rtb_Sum = (rtNaNF);
  }

  /* End of Signum: '<S96>/SignPreIntegrator' */

  /* Switch: '<S96>/Switch' incorporates:
   *  DataTypeConversion: '<S96>/DataTypeConv1'
   *  DataTypeConversion: '<S96>/DataTypeConv2'
   *  Logic: '<S96>/AND3'
   *  RelationalOperator: '<S96>/Equal1'
   *  RelationalOperator: '<S96>/NotEqual'
   */
  if ((rtb_ZeroGain_j != rtb_SignPreIntegrator) && ((int8_T)rtb_Add_do ==
       (int8_T)rtb_Sum)) {
    /* Update for DiscreteIntegrator: '<S105>/Integrator' incorporates:
     *  Constant: '<S96>/Constant1'
     */
    rtDW.Integrator_PREV_U_f = 0.0F;
  } else {
    /* Update for DiscreteIntegrator: '<S105>/Integrator' */
    rtDW.Integrator_PREV_U_f = Integrator;
  }

  /* End of Switch: '<S96>/Switch' */

  /* Update for DiscreteIntegrator: '<S155>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE_gq = 0U;
  rtDW.Integrator_DSTATE_m = Integrator_f;

  /* Update for UnitDelay: '<S18>/Unit Delay' */
  rtDW.UnitDelay_DSTATE_m = rtb_Add8;

  /* Update for UnitDelay: '<S18>/Unit Delay1' */
  rtDW.UnitDelay1_DSTATE_b = rtb_Add5;

  /* Update for DiscreteIntegrator: '<S17>/Discrete-Time Integrator' */
  rtDW.DiscreteTimeIntegrator_SYSTEM_E = 0U;
  rtDW.DiscreteTimeIntegrator_DSTATE = DiscreteTimeIntegrator;
  rtDW.DiscreteTimeIntegrator_PREV_U = rtb_Gain1_l;

  /* Update for DiscreteIntegrator: '<S53>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE_i = 0U;
  rtDW.Integrator_DSTATE_cv = rtb_Add1_d;

  /* Signum: '<S44>/SignPreSat' */
  if (rtb_Switch < 0.0F) {
    Integrator = -1.0F;
  } else if (rtb_Switch > 0.0F) {
    Integrator = 1.0F;
  } else if (rtb_Switch == 0.0F) {
    Integrator = 0.0F;
  } else {
    Integrator = (rtNaNF);
  }

  /* End of Signum: '<S44>/SignPreSat' */

  /* Signum: '<S44>/SignPreIntegrator' */
  if (rtb_Max < 0.0F) {
    rtb_SignPreIntegrator = -1.0F;
  } else if (rtb_Max > 0.0F) {
    rtb_SignPreIntegrator = 1.0F;
  } else if (rtb_Max == 0.0F) {
    rtb_SignPreIntegrator = 0.0F;
  } else {
    rtb_SignPreIntegrator = (rtNaNF);
  }

  /* End of Signum: '<S44>/SignPreIntegrator' */

  /* Switch: '<S44>/Switch' incorporates:
   *  DataTypeConversion: '<S44>/DataTypeConv1'
   *  DataTypeConversion: '<S44>/DataTypeConv2'
   *  Logic: '<S44>/AND3'
   *  RelationalOperator: '<S44>/Equal1'
   *  RelationalOperator: '<S44>/NotEqual'
   */
  if ((rtb_ZeroGain_ep != rtb_Switch) && ((int8_T)Integrator == (int8_T)
       rtb_SignPreIntegrator)) {
    /* Update for DiscreteIntegrator: '<S53>/Integrator' incorporates:
     *  Constant: '<S44>/Constant1'
     */
    rtDW.Integrator_PREV_U_n = 0.0F;
  } else {
    /* Update for DiscreteIntegrator: '<S53>/Integrator' */
    rtDW.Integrator_PREV_U_n = rtb_Max;
  }

  /* End of Switch: '<S44>/Switch' */

  /* Update for Delay: '<S16>/Delay' */
  rtDW.Delay_DSTATE = rtb_Delay;

  /* End of Outputs for S-Function (fcgen): '<S1>/Function-Call Generator' */

  /* Update for UnitDelay: '<S1>/Unit Delay1' */
  rtDW.UnitDelay1_DSTATE = rtb_Delay;

  /* End of Outputs for SubSystem: '<Root>/FOC_Mode' */

  /* Update absolute time for base rate */
  /* The "clockTick0" counts the number of times the code of this task has
   * been executed. The resolution of this integer timer is 0.0001, which is the step size
   * of the task. Size of "clockTick0" ensures timer will not overflow during the
   * application lifespan selected.
   */
  rtM->Timing.clockTick0++;
  if (rtM->Timing.TaskCounters.TID[1] == 0) {
    /* Update absolute timer for sample time: [0.001s, 0.0s] */
    /* The "clockTick1" counts the number of times the code of this task has
     * been executed. The resolution of this integer timer is 0.001, which is the step size
     * of the task. Size of "clockTick1" ensures timer will not overflow during the
     * application lifespan selected.
     */
    rtM->Timing.clockTick1++;
  }

  rate_scheduler();
}

/* Model initialize function */
void FOC_Mode_initialize(void)
{
  /* Registration code */

  /* initialize non-finites */
  rt_InitInfAndNaN(sizeof(real_T));

  /* SystemInitialize for Atomic SubSystem: '<Root>/FOC_Mode' */
  /* SystemInitialize for S-Function (fcgen): '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/Currloop'
   */
  /* Start for SwitchCase: '<S2>/Switch Case' */
  rtDW.SwitchCase_ActiveSubsystem = -1;

  /* SystemInitialize for IfAction SubSystem: '<S2>/Switch Case Action Subsystem2' */
  /* InitializeConditions for DiscreteIntegrator: '<S14>/Discrete-Time Integrator' */
  rtDW.DiscreteTimeIntegrator_PrevRese = 2;

  /* InitializeConditions for DiscreteIntegrator: '<S14>/Discrete-Time Integrator1' */
  rtDW.DiscreteTimeIntegrator1_PrevRes = 2;

  /* End of SystemInitialize for SubSystem: '<S2>/Switch Case Action Subsystem2' */
  /* End of SystemInitialize for S-Function (fcgen): '<S1>/Function-Call Generator' */
  /* End of SystemInitialize for SubSystem: '<Root>/FOC_Mode' */

  /* Enable for Atomic SubSystem: '<Root>/FOC_Mode' */
  /* Enable for S-Function (fcgen): '<S1>/Function-Call Generator1' incorporates:
   *  SubSystem: '<S1>/Speedloop'
   */
  rtDW.Speedloop_RESET_ELAPS_T = true;

  /* Enable for DiscreteIntegrator: '<S262>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE = 1U;

  /* End of Enable for S-Function (fcgen): '<S1>/Function-Call Generator1' */

  /* Enable for S-Function (fcgen): '<S1>/Function-Call Generator' incorporates:
   *  SubSystem: '<S1>/Currloop'
   */
  rtDW.Currloop_RESET_ELAPS_T = true;

  /* Enable for DiscreteIntegrator: '<S105>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE_g = 1U;

  /* Enable for DiscreteIntegrator: '<S155>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE_gq = 1U;

  /* Enable for DiscreteIntegrator: '<S17>/Discrete-Time Integrator' */
  rtDW.DiscreteTimeIntegrator_SYSTEM_E = 1U;

  /* Enable for DiscreteIntegrator: '<S53>/Integrator' */
  rtDW.Integrator_SYSTEM_ENABLE_i = 1U;

  /* End of Enable for S-Function (fcgen): '<S1>/Function-Call Generator' */
  /* End of Enable for SubSystem: '<Root>/FOC_Mode' */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
