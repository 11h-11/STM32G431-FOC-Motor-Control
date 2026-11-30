/*
 * File: VFMode.c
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

#include "VFMode.h"

/* Block signals and states (default storage) */
DW rtDW;

/* External inputs (root inport signals with default storage) */
ExtU rtU;

/* External outputs (root outports fed by signals with default storage) */
ExtY rtY;

/* Model step function */
void VFMode_step(void)
{
  real_T rtb_Add;
  real_T rtb_Add1_n;
  real_T rtb_Add_b;
  real_T rtb_Add_d;
  real_T rtb_Min;
  real32_T rtb_TrigonometricFunction;
  real32_T rtb_TrigonometricFunction1;

  /* Outputs for Atomic SubSystem: '<Root>/VFMode' */
  /* Sum: '<S3>/Add' incorporates:
   *  Gain: '<S3>/Gain'
   *  Inport: '<Root>/Freq'
   *  UnitDelay: '<S3>/Unit Delay'
   */
  rtb_Add = 0.00062831853071795862 * rtU.Freq + rtDW.UnitDelay_DSTATE;

  /* If: '<S5>/If' incorporates:
   *  Constant: '<S5>/Constant'
   *  Constant: '<S5>/Constant1'
   *  RelationalOperator: '<S5>/Relational Operator'
   *  RelationalOperator: '<S5>/Relational Operator1'
   */
  if (rtb_Add > 6.2831853071795862) {
    /* Outputs for IfAction SubSystem: '<S5>/If Action Subsystem1' incorporates:
     *  ActionPort: '<S7>/Action Port'
     */
    /* Sum: '<S7>/Add' incorporates:
     *  Constant: '<S7>/Constant'
     */
    rtb_Add -= 6.2831853071795862;

    /* End of Outputs for SubSystem: '<S5>/If Action Subsystem1' */
  } else if (rtb_Add < 0.0) {
    /* Outputs for IfAction SubSystem: '<S5>/If Action Subsystem2' incorporates:
     *  ActionPort: '<S8>/Action Port'
     */
    /* Sum: '<S8>/Add' incorporates:
     *  Constant: '<S8>/Constant'
     */
    rtb_Add += 6.2831853071795862;

    /* End of Outputs for SubSystem: '<S5>/If Action Subsystem2' */
  }

  /* End of If: '<S5>/If' */

  /* Trigonometry: '<S1>/Trigonometric Function1' incorporates:
   *  DataTypeConversion: '<S1>/Data Type Conversion1'
   */
  rtb_TrigonometricFunction1 = cosf((real32_T)rtb_Add);

  /* Trigonometry: '<S1>/Trigonometric Function' incorporates:
   *  DataTypeConversion: '<S1>/Data Type Conversion'
   */
  rtb_TrigonometricFunction = sinf((real32_T)rtb_Add);

  /* Sum: '<S2>/Add' incorporates:
   *  Inport: '<Root>/ud'
   *  Inport: '<Root>/uq'
   *  Product: '<S2>/Product'
   *  Product: '<S2>/Product1'
   */
  rtb_Add_d = rtU.ud * rtb_TrigonometricFunction1 - rtU.uq *
    rtb_TrigonometricFunction;

  /* Gain: '<S9>/Gain' */
  rtb_Add1_n = -0.5 * rtb_Add_d;

  /* Gain: '<S9>/Gain1' incorporates:
   *  Inport: '<Root>/ud'
   *  Inport: '<Root>/uq'
   *  Product: '<S2>/Product2'
   *  Product: '<S2>/Product3'
   *  Sum: '<S2>/Add1'
   */
  rtb_Min = (rtU.ud * rtb_TrigonometricFunction + rtU.uq *
             rtb_TrigonometricFunction1) * 0.8660254037844386;

  /* Sum: '<S9>/Add' */
  rtb_Add_b = rtb_Add1_n + rtb_Min;

  /* Sum: '<S9>/Add1' */
  rtb_Add1_n -= rtb_Min;

  /* Gain: '<S10>/Gain' incorporates:
   *  MinMax: '<S10>/Max'
   *  MinMax: '<S10>/Min'
   *  Sum: '<S10>/Add'
   */
  rtb_Min = (fmin(fmin(rtb_Add_d, rtb_Add_b), rtb_Add1_n) + fmax(fmax(rtb_Add_d,
    rtb_Add_b), rtb_Add1_n)) * -0.5;

  /* Update for UnitDelay: '<S3>/Unit Delay' */
  rtDW.UnitDelay_DSTATE = rtb_Add;

  /* Outport: '<Root>/tABC' incorporates:
   *  Constant: '<S4>/Constant'
   *  Gain: '<S4>/Gain'
   *  Gain: '<S4>/Gain1'
   *  Inport: '<Root>/vbus'
   *  Product: '<S4>/Divide'
   *  Sum: '<S4>/Add'
   *  Sum: '<S4>/Add1'
   */
  rtY.tABC[0] = (-(rtb_Min + rtb_Add_d) / rtU.vbus + 0.5) * 8000.0;
  rtY.tABC[1] = (-(rtb_Min + rtb_Add_b) / rtU.vbus + 0.5) * 8000.0;
  rtY.tABC[2] = (-(rtb_Min + rtb_Add1_n) / rtU.vbus + 0.5) * 8000.0;

  /* End of Outputs for SubSystem: '<Root>/VFMode' */
}

/* Model initialize function */
void VFMode_initialize(void)
{
  /* (no initialization code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
