/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 信盈达 FOC 无刷电机驱动器 (STM32G431CBT6) —— 单文件全自动闭环驱动
  *
  * 运行流程(上电全自动, 不用按任何键):
  *   0.00s  三相 50%(线电压 0), 采 200 次 ADC 求三路电流零点
  *   0.50s  等 24V 稳定
  *   0.50s  定位 600ms: 电角度 0 度加 3V -> 转到 90 度加 3V -> 回 0 度
  *          前两段各测一次稳态电流矢量, 用来标定三相电流采样
  *   1.10s  开环 V/f 3.5s: 2Hz/1.5V 爬到 10Hz/3.5V, 终点约 86rpm
  *          最后 1s 做开环锁相, 标定霍尔偏置和方向
  *   4.60s  双闭环: 速度环 1kHz(外) + 电流环 10kHz(内), 目标 300rpm
  *   故障   停机 + LED 按码闪 + 状态码 100+n, 3s 后自动重试
  *
  * 定时要点:
  *   TIM1 中央对齐模式1, ARR=7999 -> 160MHz/(2*8000) = 10kHz, 一拍 100us
  *   三相下桥同时导通只发生在计数波峰(零矢量), 那一刻下桥采样电阻上才有
  *   相电流, 所以 CH4 必须配成 PWM 模式2(CCR4=7998), 让比较事件落在波峰去
  *   触发 ADC 注入组。
  *
  * 按键 PC13: 短按一次切换正反转(目标转速取反, 由斜坡限速, 不会硬冲)
  *
  * VOFA+ JustFloat / 921600 / 每 2ms 一帧 / 10 通道
  *   ch0 ia   ch1 ib   ch2 ic   ch3 转速反馈 
  +- ch4 转速给定
  *   ch5 iq   ch6 iq_ref  ch7 id   ch8 母线(V)  ch9 状态码
  *   状态码 1=零点标定 10=定位 11=开环 12=闭环 100+n=故障n
  *   故障n  1过流 2过压 3欠压 4超速 5堵转 6霍尔 7电流采样 8方向反
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <string.h>
#include "FOC_Mode.h"

/* 闭环模式选择:
 *   0 = 走手写双闭环(默认推荐, 已校正占空比极性 D = 0.5 + V/Vbus)
 *   1 = 走 Simulink 生成的 FOC_Mode_step() (内部用 8000 - rtY.tABC[i] 翻转极性) */
#define USE_FOC_MODE        1

/* 7.1 电位器调速开关: 1=开启板上电位器(ADC1_IN11)调速与换向, 0=关闭(仅按键/串口调速) */
#define USE_POT_SPEED       1

/* 7.2 CAN 通信调速开关: 1=开启 FDCAN1 接收控制(收到有效 CAN 帧后自动接管转速与启停), 0=关闭 */
#define USE_CAN_CONTROL     1
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* PI 调节器 */
typedef struct
{
    float kp, ki;              /* 比例 / 积分增益 */
    float ts;                  /* 采样周期(s) */
    float out_min, out_max;    /* 输出限幅 */
    float integ;               /* 积分累加值(已含 ki*ts) */
} PI_t;

/* 霍尔 */
typedef struct
{
    uint8_t  valid;            /* 收到过有效跳变 */
    uint8_t  lost;             /* 三线全 0 或全 1(没供电 / 没接) */
    uint8_t  sector;           /* 角度扇区 0~5 */
    uint8_t  raw;              /* 原始 3bit */
    int8_t   dir;              /* +1 正转 -1 反转 */
    int8_t   step;             /* 本次跳过几个扇区 */
    uint32_t edge_cyc;         /* 上次跳变时刻(DWT 计数) */
    float    omega_e;          /* 电角速度 rad/s */
    float    speed_rpm;        /* 机械转速 */
    float    speed_abs;
    float    theta;            /* 当前电角度(已外推) */
    float    theta_edge;       /* 边界电角度 */
} Hall_t;

/* 整机 */
typedef struct
{
    uint8_t  state;
    uint8_t  fault;
    uint8_t  offset_ok;        /* 零点标定完成 */
    uint8_t  retry;            /* 已重试次数 */
    uint32_t tick;             /* 10kHz 计数(自由跑) */
    uint32_t tick_in_state;    /* 当前状态内计数 */
    uint32_t boot_tick;        /* 上电后计数 */

    float vbus;
    float ia, ib, ic;          /* 瞬时电流 */
    float ia_f, ib_f, ic_f;    /* 滤波后(参与控制) */
    float ialpha, ibeta, id, iq;
    float id_ref, iq_ref, vd, vq, theta;
    float rpm_ref, rpm_fbk;    /* 转速给定(斜坡后) / 反馈 */
    float ol_theta;
    float off_cnt[3];          /* 电流零点(ADC counts, 约 2048) */
} Foc_t;

/* 运行时调参: 在 Keil 的 Watch 窗口里直接改这些成员, 立即生效 */
typedef struct
{
    float rpm_cmd;             /* 目标转速(带符号), 按键取反 */
    float speed_kp, speed_ki;  /* 速度环 */
    float curr_kp, curr_ki;    /* 电流环 */
    float iq_limit;            /* 速度环输出限幅(A) = 最大力矩电流 */
    float align_v;             /* 定位电压(V) */
    float open_v0, open_v1;    /* 开环起止电压(V) */
    float open_f0, open_f1;    /* 开环起止电频率(Hz) */
    uint8_t enable;            /* 0 = 强制停机(调试用) */
} Tune_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- 1.1 节拍 / PWM ------------------------------------------------------*/
#define FOC_TS              0.0001f     /* 控制周期 100us */
#define FOC_HZ              10000u      /* 控制频率, 与 FOC_TS 对应 */
#define PWM_FULL            8000.0f     /* CCR 满量程 = ARR + 1 */
#define CCR_NEUTRAL         4000u       /* 三相 50% -> 线电压 0 */
#define CCR_MIN             300.0f      /* 下限: 给下桥留导通时间, 否则采不到电流 */
#define CCR_MAX             7700.0f      /* 上限: 防止上下桥直通 */
#define SPEED_DIV           10u         /* 速度环分频: 10kHz / 10 = 1kHz */
#define CORE_MHZ            160u        /* 主频, 霍尔时基用 */

/* ---- 1.2 电机 / 采样标定 -------------------------------------------------*/
#define MOTOR_POLE_PAIRS    2.0f        /* 极对数: 手转一圈霍尔跳变数 / 6 */
#define CURR_A_PER_LSB      0.02197265625f  /* 3.3/4096/0.005/(R56/R59) */
#define VBUS_V_PER_LSB      0.020947f       /* 3.3/4096*(R45+R46)/R46 */
#define CURR_LPF_A          0.35f       /* 电流一阶低通, 约 550Hz 截止 */
#define ZERO_SAMPLE_CNT     200u        /* 零点采样次数, 200*100us = 20ms */
#define SPEED_MAX_RPM       3000.0f     /* 转速上限/超速判据基准 */
#define VBUS_DEFAULT        24.0f
#define VBUS_LO             10.0f       /* 欠压阈值 */
#define VBUS_HI             30.0f       /* 过压阈值 */

/* ---- 1.3 上电流程 --------------------------------------------------------*/
#define AUTOSTART           1           /* 1=上电自动跑 0=等串口命令 */
#define BOOT_DELAY_MS       500u        /* 上电后等 24V 稳定 */
#define FAULT_RETRY_MS      3000u       /* 故障后多久自动重试 */
#define FAULT_RETRY_MAX      200u       /* 最多重试次数 */

/* ---- 1.4 定位 ALIGN ------------------------------------------------------*/
#define ALIGN_MS            600u        /* 定位总时长 */
#define ALIGN_RAMP_FRAC     0.2f        /* 前 20% 时间把电压升到位 */
#define ALIGN_I0_END        2500u       /* 0.25s 起转到 90 度 */
#define ALIGN_I1_END        5000u       /* 0.50s 起转回 0 度 */
#define ALIGN_IA_T0         1400u       /* 第一段采样窗 140~250ms */
#define ALIGN_IA_T1         2500u
#define ALIGN_IB_T0         3900u       /* 第二段采样窗 390~500ms */
#define ALIGN_IB_T1         5000u

/* ---- 1.5 开环 V/f --------------------------------------------------------*/
#define OPEN_FREQ_RAMP_S    3.0f        /* 频率斜坡时间 */
#define OPEN_VOLT_RAMP_S    2.0f        /* 电压斜坡时间 */
#define OPEN_HOLD_S         0.5f        /* 到最高频后再稳 0.5s 才切闭环 */

/* ---- 1.6 霍尔 ------------------------------------------------------------*/
#define HALL_SHIFT_DEG      218.0f
#define HALL_ORDER_REVERSE  0
#define HALL_STOP_CYC       (CORE_MHZ * 500000u)  /* 0.5s 不跳变视为停转 */
#define HALL_MIN_PERIOD_CYC 3200u       /* 间隔 <20us 判为噪声 */

/* ---- 1.7 保护 ------------------------------------------------------------*/
#define OC_TRIP_A           4.0f        /* 过流阈值(相电流峰值) */
#define OC_CONFIRM_CNT      3u          /* 连续 3 次(300us)确认 */
#define SPEED_FAULT_MS      200u        /* 过压/欠压/超速持续多久才停 */
#define STALL_IQ_A          0.6f        /* 堵转判据: 电流大于这个 */
#define STALL_RPM           15.0f       /* 堵转判据: 转速低于这个 */
#define STALL_MS            2000u
#define STALL_ARM_MS        1500u       /* 闭环多久后才开始判堵转 */

/* ---- 1.8 状态码 / 故障码 -------------------------------------------------*/
#define FAULT_NONE          0u
#define FAULT_OC            1u          /* 过流 */
#define FAULT_OV            2u          /* 过压 */
#define FAULT_UV            3u          /* 欠压 */
#define FAULT_OS            4u          /* 超速 */
#define FAULT_STALL         5u          /* 堵转 */
#define FAULT_NOHALL        6u          /* 霍尔没信号 */
#define FAULT_CURR          7u          /* 电流采样异常 */
#define FAULT_POLAR         8u          /* 闭环后力矩方向反(兜底) */

#define ST_IDLE             0u
#define ST_ALIGN            1u
#define ST_OPEN             2u
#define ST_CLOSED           3u
#define ST_FAULT            4u

#define CODE_CAL            1.0f
#define CODE_ALIGN          10.0f
#define CODE_OPEN           11.0f
#define CODE_CLOSED         12.0f
#define CODE_FAULT_BASE     100.0f

/* ---- 1.9 上报 / 按键 / LED -----------------------------------------------*/
#define VOFA_CH_NUM         10u
#define VOFA_PERIOD_MS      2u
#define VOFA_TX_TIMEOUT_MS  20u

#define KEY_ACT_LVL         1u          /* 按下时的电平: 1=高有效 */
#define KEY_DEBOUNCE_MS     30u         /* 比 RC 的 10ms 再留裕量 */

#define LED_ON              GPIO_PIN_RESET
#define LED_OFF             GPIO_PIN_SET

#ifndef KEY_GPIO_Port
#define KEY_GPIO_Port       GPIOC
#define KEY_Pin             GPIO_PIN_13
#endif
#ifndef LED2_GPIO_Port
#define LED2_GPIO_Port      GPIOC
#define LED2_Pin            GPIO_PIN_14
#endif
#ifndef LED3_GPIO_Port
#define LED3_GPIO_Port      GPIOC
#define LED3_Pin            GPIO_PIN_15
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
FDCAN_HandleTypeDef hfdcan1;
OPAMP_HandleTypeDef hopamp1;
OPAMP_HandleTypeDef hopamp2;
OPAMP_HandleTypeDef hopamp3;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN PV */
static PI_t   s_pi_d, s_pi_q, s_pi_spd;
static Hall_t g_hall;
static Foc_t  g_foc;

Tune_t g_tune =
{
#if (USE_FOC_MODE == 1)
    600.0f,        /* rpm_cmd (无感模式默认 600rpm) */
#else
    300.0f,        /* rpm_cmd   */
#endif
    0.0008f,       /* speed_kp  */
    0.0022f,       /* speed_ki  */
    2.0f,          /* curr_kp   */
    2000.0f,       /* curr_ki   */
    1.2f,          /* iq_limit  */
    3.0f,          /* align_v   */
    1.5f,          /* open_v0   */
    3.5f,          /* open_v1   */
    2.0f,          /* open_f0   */
    10.0f,         /* open_f1   */
    1u             /* enable    */
};

/* 调试观察量(Keil Watch 窗口可直接查看/修改):
   g_dir_cmd : 转向控制量 (1=正转, 0=反转, Watch 修改后 1ms 内生效)
   g_dir     : 当前实际转向 (1=正转, 0=反转)
   g_key_lvl : 按键引脚原始电平 (1=按下, 0=松开)
   g_key_cnt : 累计按下次数 */
volatile uint8_t  g_dir_cmd = 1u;
volatile uint8_t  g_dir     = 1u;
volatile uint8_t  g_key_lvl = 0u;
volatile uint32_t g_key_cnt;
static   uint8_t  s_dir_shadow = 1u;

static float    s_vbus_hi = VBUS_HI;
static float    s_vbus_lo = VBUS_LO;
static uint8_t  s_can_active;   /* 收到过有效 CAN 指令后置 1, 自动接管电位器 */
static float    s_ramp_rpm;     /* 转速斜坡当前值 */
static uint16_t s_oc_cnt;       /* 过流连续计数 */
static uint16_t s_slow_ms;      /* 过压/欠压/超速累计 */
static uint16_t s_stall_ms;
static uint16_t s_cfb_ms;       /* 电流反馈异常累计 */
static uint32_t s_cal_sum[3];

/* 霍尔方向 / 偏置: 上电由开环锁相自动校准 */
static uint8_t  s_hall_mirror;
static float    s_shift_rad;
static float    s_phs_c, s_phs_s;   /* 同向锁相: sum exp(j*(ol - hall)) */
static float    s_mir_c, s_mir_s;   /* 反向锁相: sum exp(j*(ol + hall)) */
static uint32_t s_phs_n;
static uint8_t  s_hall_cal_done;    /* 0=没算 1=成功 2=失败 */

/* 电流采样校正矩阵: 把三相采样映射回真实 alpha/beta, 默认单位阵 */
static float    s_cc0 = 1.0f, s_cc1 = 0.0f, s_cc2 = 0.0f, s_cc3 = 1.0f;
static float    s_ic1x, s_ic1y, s_ic2x, s_ic2y;   /* 两段实测电流矢量 */
static uint32_t s_ic1n, s_ic2n;
static float    s_cl_v0;                          /* 切闭环瞬间转速 */
static uint16_t s_rev_cnt;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_OPAMP1_Init(void);
static void MX_OPAMP2_Init(void);
static void MX_OPAMP3_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM4_Init(void);

/* USER CODE BEGIN PFP */
static void foc_start(void);
static void foc_stop(void);
static void flash_param_load(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*==============================================================================
 * 3. 数学
 *============================================================================*/
#define FOC_PI_F      3.14159265358979f
#define FOC_TWO_PI_F  6.28318530717959f
#define FOC_PI_3      1.04719755119660f   /* 60 度 */
#define FOC_PI_6      0.52359877559830f   /* 30 度 */
#define FOC_1_SQRT3   0.57735026918963f
#define FOC_SQRT3_2   0.86602540378444f

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float wrap2pi(float a)
{
    while (a >= FOC_TWO_PI_F) a -= FOC_TWO_PI_F;
    while (a <  0.0f)         a += FOC_TWO_PI_F;
    return a;
}

/* 三相 -> 两相静止(等幅值) */
static void clarke_raw(float ia, float ib, float ic, float *x, float *y)
{
    *x = (2.0f / 3.0f) * ia - (1.0f / 3.0f) * (ib + ic);
    *y = (ib - ic) * FOC_1_SQRT3;
}

/* 三相 -> alpha/beta, 再乘标定出来的校正矩阵 */
static void clarke(float ia, float ib, float ic, float *ialpha, float *ibeta)
{
    float x, y;

    clarke_raw(ia, ib, ic, &x, &y);

    *ialpha = s_cc0 * x + s_cc1 * y;
    *ibeta  = s_cc2 * x + s_cc3 * y;
}

/* 两相静止 -> 两相旋转 */
static void park(float ialpha, float ibeta, float s, float c, float *id, float *iq)
{
    *id =  ialpha * c + ibeta * s;
    *iq = -ialpha * s + ibeta * c;
}

/* 两相旋转 -> 两相静止 */
static void inv_park(float vd, float vq, float s, float c,
                     float *valpha, float *vbeta)
{
    *valpha = vd * c - vq * s;
    *vbeta  = vd * s + vq * c;
}

/* (vd,vq) + 母线电压 -> 三相 CCR */
static void svpwm(float vd, float vq, float s, float c, float vbus,
                  uint16_t ccr[3])
{
    float valpha, vbeta, va, vb, vc;
    float vmax, vmin, vzero, inv, d;

    inv_park(vd, vq, s, c, &valpha, &vbeta);

    va = valpha;
    vb = -0.5f * valpha + FOC_SQRT3_2 * vbeta;
    vc = -0.5f * valpha - FOC_SQRT3_2 * vbeta;

    /* 零序注入 */
    vmax  = (va > vb) ? ((va > vc) ? va : vc) : ((vb > vc) ? vb : vc);
    vmin  = (va < vb) ? ((va < vc) ? va : vc) : ((vb < vc) ? vb : vc);
    vzero = -0.5f * (vmax + vmin);

    inv = (vbus > 1.0f) ? (1.0f / vbus) : (1.0f / VBUS_DEFAULT);

    d = 0.5f + (va + vzero) * inv;
    ccr[0] = (uint16_t)clampf(d * PWM_FULL, CCR_MIN, CCR_MAX);

    d = 0.5f + (vb + vzero) * inv;
    ccr[1] = (uint16_t)clampf(d * PWM_FULL, CCR_MIN, CCR_MAX);

    d = 0.5f + (vc + vzero) * inv;
    ccr[2] = (uint16_t)clampf(d * PWM_FULL, CCR_MIN, CCR_MAX);
}

/*==============================================================================
 * 4. 采样
 *============================================================================*/

/* 电流零点标定: 三相 50% 时没有电流, 采 200 次求平均, 约 20ms */
static void cal_zero_step(void)
{
    uint16_t i;

    s_cal_sum[0] += (uint32_t)ADC1->JDR1;    /* A 相 OPAMP1 */
    s_cal_sum[1] += (uint32_t)ADC2->JDR1;    /* B 相 OPAMP2 */
    s_cal_sum[2] += (uint32_t)ADC1->JDR2;    /* C 相 OPAMP3 */

    TIM1->CCR1 = CCR_NEUTRAL;
    TIM1->CCR2 = CCR_NEUTRAL;
    TIM1->CCR3 = CCR_NEUTRAL;

    g_foc.tick++;
    if (g_foc.tick >= ZERO_SAMPLE_CNT)
    {
        for (i = 0u; i < 3u; i++)
        {
            g_foc.off_cnt[i] = (float)s_cal_sum[i] / (float)ZERO_SAMPLE_CNT;
        }
        g_foc.offset_ok = 1u;
        g_foc.tick      = 0u;
    }
}

/* 母线电压, 10ms 一次。
   兼容 ADC2_IN1(PA0, 本板原理图配置) 与 ADC1_IN11: 优先读 ADC2 规则组 */
static void vbus_update(void)
{
    uint32_t raw, guard;
    float    v;

    ADC2->ISR = ADC_ISR_EOC;
    ADC2->CR |= ADC_CR_ADSTART;

    for (guard = 0u; guard < 2000u; guard++)
    {
        if ((ADC2->ISR & ADC_ISR_EOC) != 0u) break;
    }
    raw = ADC2->DR;                   /* 读 DR 自动清 EOC */

    v = (float)(raw & 0x0FFFu) * VBUS_V_PER_LSB;

    if ((v >= 0.0f) && (v < 60.0f))
    {
        g_foc.vbus = v;
    }
}

/* 7.1 电位器采样与调速, 10ms 一次(10 次滑动平均 = 100ms 刷新):
   ADC1 规则通道1 已在 MX_ADC1_Init() 配为 ADC_CHANNEL_11 (电位器)
   2048~4095 -> +600 ~ +1000 rpm;  0~2047 -> -1000 ~ -600 rpm */
static void pot_update(void)
{
    static uint32_t sum;
    static uint8_t  cnt;
    uint32_t raw, guard;
    uint16_t avg;

    ADC1->ISR = ADC_ISR_EOC;
    ADC1->CR |= ADC_CR_ADSTART;

    for (guard = 0u; guard < 2000u; guard++)
    {
        if ((ADC1->ISR & ADC_ISR_EOC) != 0u) break;
    }
    raw = ADC1->DR & 0x0FFFu;

    sum += raw;
    if (++cnt >= 10u)
    {
        avg = (uint16_t)(sum / 10u);
        sum = 0u;
        cnt = 0u;

        if (avg >= 2048u)
        {
            g_tune.rpm_cmd = 600.0f + (float)(avg - 2048u) * (1400.0f / 2047.0f);
        }
        else
        {
            g_tune.rpm_cmd = -(600.0f + (float)(2048u - avg) * (1400.0f / 2048.0f));
        }
    }
}

/* 7.2 FDCAN1 接收初始化(经典 CAN 500kbps, 接收所有标准帧到 FIFO0) */
static void fdcan_init_rx(void)
{
    FDCAN_FilterTypeDef sFilter = {0};

    sFilter.IdType       = FDCAN_STANDARD_ID;
    sFilter.FilterIndex  = 0u;
    sFilter.FilterType   = FDCAN_FILTER_MASK;
    sFilter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilter.FilterID1    = 0x000u;
    sFilter.FilterID2    = 0x000u;  /* 掩码全 0: 接收所有标准 ID */

    HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilter);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0,
                                 FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_Start(&hfdcan1);
}

/* 7.2 FDCAN1 轮询接收(1ms 一次, 无需改动 stm32g4xx_it.c):
   协议 4 字节: [0] 0x01=启动 / 其他=停机, [1] 0x01=正转 / 其他=反转, [2..3] 转速(大端 uint16) */
static void fdcan_poll_1ms(void)
{
    FDCAN_RxHeaderTypeDef rx_hdr;
    uint8_t               rx_data[8];
    uint16_t              spd;

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0u)
    {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK)
        {
            break;
        }

        s_can_active = 1u;

        if (rx_data[0] == 0x01u)
        {
            spd = (uint16_t)(((uint16_t)rx_data[2] << 8) | (uint16_t)rx_data[3]);
            g_tune.rpm_cmd = (rx_data[1] == 0x01u) ? (float)spd : -(float)spd;
            g_tune.rpm_cmd = clampf(g_tune.rpm_cmd, -SPEED_MAX_RPM, SPEED_MAX_RPM);
            g_tune.enable  = 1u;
            if (g_foc.state == ST_IDLE)
            {
                foc_start();
            }
        }
        else
        {
            g_tune.enable = 0u;
            if (g_foc.state != ST_IDLE)
            {
                foc_stop();
            }
        }
    }
}

/*==============================================================================
 * 5. 霍尔
 *============================================================================*/

static const int8_t s_sector_of_state[8] = {
    -1,   /* 000 非法 */
     5,   /* 001 */
     3,   /* 010 */
     4,   /* 011 */
     1,   /* 100 */
     0,   /* 101 */
     2,   /* 110 */
    -1    /* 111 非法 */
};

#define HALL_RAD2RPM   (60.0f / (FOC_TWO_PI_F * MOTOR_POLE_PAIRS))

/* PB6/7/8 直读寄存器 */
static uint8_t hall_read_raw(void)
{
    uint32_t idr = GPIOB->IDR;

    return (uint8_t)(((idr >> 8) & 0x01u) |
                     ((idr >> 6) & 0x02u) |
                     ((idr >> 4) & 0x04u));
}

/* 原始状态 -> 物理扇区(0~5) */
static uint8_t hall_sector_of(uint8_t raw)
{
    int8_t k = s_sector_of_state[raw & 0x07u];

    if (k < 0) return 0xFFu;

    return (uint8_t)k;
}

/* 霍尔跳变处理 */
static void hall_on_edge(uint8_t raw, uint32_t edge_cyc)
{
    uint8_t  sec = hall_sector_of(raw);
    uint8_t  kan;
    int8_t   d;
    uint32_t period;
    float    adv, base;

    if (sec > 5u) return;                                 /* 非法状态 */

    kan = (s_hall_mirror != 0u) ? (uint8_t)(5u - sec) : sec;
    if (g_hall.valid && (kan == g_hall.sector)) return;   /* 同扇区去抖 */

    period = (uint32_t)(edge_cyc - g_hall.edge_cyc);

    if (g_hall.valid == 0u)
    {
        g_hall.sector     = kan;
        g_hall.raw        = raw;
        g_hall.step       = 1;
        g_hall.dir        = 0;
        g_hall.valid      = 1u;
        g_hall.edge_cyc   = edge_cyc;
        g_hall.theta_edge = wrap2pi(s_shift_rad
                                    + (float)kan * FOC_PI_3 + FOC_PI_6);
        g_hall.theta      = g_hall.theta_edge;
        return;
    }

    d = (int8_t)(((int8_t)kan - (int8_t)g_hall.sector + 6) % 6);

    if (d == 1)          /* 正转, 走 1 个扇区, 边界在 kan 下沿 */
    {
        g_hall.dir  = 1;
        g_hall.step = 1;
        adv  =  FOC_PI_3;
        base = s_shift_rad + (float)kan * FOC_PI_3;
    }
    else if (d == 5)     /* 反转, 边界在 kan 上沿 */
    {
        g_hall.dir  = -1;
        g_hall.step = 1;
        adv  = -FOC_PI_3;
        base = s_shift_rad + (float)(kan + 1) * FOC_PI_3;
    }
    else if (d == 2)     /* 高速漏采一个状态, 按 120 度算 */
    {
        g_hall.dir  = 1;
        g_hall.step = 2;
        adv  =  2.0f * FOC_PI_3;
        base = s_shift_rad + (float)kan * FOC_PI_3;
    }
    else if (d == 4)
    {
        g_hall.dir  = -1;
        g_hall.step = 2;
        adv  = -2.0f * FOC_PI_3;
        base = s_shift_rad + (float)(kan + 2) * FOC_PI_3;
    }
    else                 /* d==3: 霍尔不会一次跳 180 度, 只记状态 */
    {
        g_hall.sector   = kan;
        g_hall.raw      = raw;
        g_hall.edge_cyc = edge_cyc;
        return;
    }

    if (period < HALL_MIN_PERIOD_CYC)
    {
        /* 20us 内的跳变当噪声: 只更新状态, 不算转速 */
        g_hall.sector     = kan;
        g_hall.raw        = raw;
        g_hall.edge_cyc   = edge_cyc;
        g_hall.theta_edge = wrap2pi(base);
        g_hall.theta      = g_hall.theta_edge;
        return;
    }

    g_hall.omega_e   = adv / ((float)period * (1.0f / 160000000.0f));
    g_hall.speed_rpm = g_hall.omega_e * HALL_RAD2RPM;
    g_hall.speed_abs = absf(g_hall.speed_rpm);

    g_hall.theta_edge = wrap2pi(base);
    g_hall.theta      = g_hall.theta_edge;
    g_hall.sector     = kan;
    g_hall.raw        = raw;
    g_hall.edge_cyc   = edge_cyc;
}

static void hall_init(uint32_t now_cyc)
{
    uint8_t raw;
    uint8_t sec;

    s_shift_rad     = HALL_SHIFT_DEG * (FOC_PI_F / 180.0f);
    s_hall_mirror   = (uint8_t)HALL_ORDER_REVERSE;
    s_phs_c         = 0.0f;
    s_phs_s         = 0.0f;
    s_mir_c         = 0.0f;
    s_mir_s         = 0.0f;
    s_phs_n         = 0u;
    s_hall_cal_done = 0u;

    raw = hall_read_raw();
    sec = hall_sector_of(raw);

    g_hall.raw        = raw;
    g_hall.sector     = (sec > 5u) ? 0u :
                        ((s_hall_mirror != 0u) ? (uint8_t)(5u - sec) : sec);
    g_hall.dir        = 0;
    g_hall.step       = 1;
    g_hall.valid      = 0u;
    g_hall.lost       = (uint8_t)((raw == 0u) || (raw == 7u));
    g_hall.edge_cyc   = now_cyc;
    g_hall.omega_e    = 0.0f;
    g_hall.speed_rpm  = 0.0f;
    g_hall.speed_abs  = 0.0f;
    g_hall.theta_edge = wrap2pi(s_shift_rad
                                + (float)g_hall.sector * FOC_PI_3 + FOC_PI_6);
    g_hall.theta      = g_hall.theta_edge;

    __HAL_TIM_SET_COUNTER(&htim4, 0);
}

/* 每 100us: 查跳变 + 外推角度 */
static void hall_poll(uint32_t now_cyc)
{
    uint8_t  raw = hall_read_raw();
    uint32_t edge, dt_cyc, sub;
    float    off, lim;

    g_hall.lost = (uint8_t)((raw == 0u) || (raw == 7u));

    if (g_hall.lost)
    {
        g_hall.omega_e   = 0.0f;
        g_hall.speed_rpm = 0.0f;
        g_hall.speed_abs = 0.0f;
        return;
    }

    if (raw != g_hall.raw)
    {
        sub  = TIM4->CNT;
        edge = (sub < 3200u) ? (now_cyc - sub * 50u) : now_cyc;

        hall_on_edge(raw, edge);
    }

    if (g_hall.valid == 0u) return;

    dt_cyc = (uint32_t)(now_cyc - g_hall.edge_cyc);

    if (dt_cyc > HALL_STOP_CYC)
    {
        g_hall.omega_e   = 0.0f;
        g_hall.speed_rpm = 0.0f;
        g_hall.speed_abs = 0.0f;
        g_hall.theta     = g_hall.theta_edge;
        return;
    }

    off = g_hall.omega_e * ((float)dt_cyc * (1.0f / 160000000.0f));
    lim = ((float)g_hall.step + 0.4f) * FOC_PI_3;
    g_hall.theta = wrap2pi(g_hall.theta_edge + clampf(off, -lim, lim));
}

/*==============================================================================
 * 6. 控制
 *============================================================================*/
#define ALIGN_TICKS   ((uint32_t)ALIGN_MS * 10u)
#define OPEN_TICKS    ((uint32_t)((OPEN_FREQ_RAMP_S + OPEN_HOLD_S) * 10000.0f))
#define BOOT_TICKS    ((uint32_t)BOOT_DELAY_MS * 10u)
#define RETRY_TICKS   ((uint32_t)FAULT_RETRY_MS * 10u)

#define ID_START_TK   (OPEN_TICKS - 10000u)
#define ID_END_TK     (OPEN_TICKS -  2000u)

/* ---- 6.1 PI --------------------------------------------------------------*/
static void pi_init(PI_t *p, float kp, float ki, float ts, float lo, float hi)
{
    p->kp      = kp;
    p->ki      = ki;
    p->ts      = ts;
    p->out_min = lo;
    p->out_max = hi;
    p->integ   = 0.0f;
}

static void pi_reset(PI_t *p, float integ)
{
    p->integ = clampf(integ, p->out_min, p->out_max);
}

static float pi_run(PI_t *p, float err)
{
    float out;

    if (!(err == err)) err = 0.0f;            /* NaN 当 0 */

    out = p->kp * err + p->integ;

    if (((out < p->out_max) && (out > p->out_min)) ||
        ((out >= p->out_max) && (err < 0.0f)) ||
        ((out <= p->out_min) && (err > 0.0f)))
    {
        p->integ = clampf(p->integ + p->ki * p->ts * err,
                          p->out_min, p->out_max);
    }

    return clampf(out, p->out_min, p->out_max);
}

/* ---- 6.2 启停 / 故障 -----------------------------------------------------*/
static void pwm_neutral(void)
{
    TIM1->CCR1 = CCR_NEUTRAL;
    TIM1->CCR2 = CCR_NEUTRAL;
    TIM1->CCR3 = CCR_NEUTRAL;
}

static void fault_set(uint8_t code)
{
    g_foc.fault         = code;
    g_foc.state         = ST_FAULT;
    g_foc.tick_in_state = 0u;
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    g_foc.id_ref = 0.0f;
    g_foc.iq_ref = 0.0f;

    pi_reset(&s_pi_d,   0.0f);
    pi_reset(&s_pi_q,   0.0f);
    pi_reset(&s_pi_spd, 0.0f);

    pwm_neutral();

    s_oc_cnt   = 0u;
    s_slow_ms  = 0u;
    s_stall_ms = 0u;
    s_cfb_ms   = 0u;
}

static void foc_start(void)
{
    pi_reset(&s_pi_d,   0.0f);
    pi_reset(&s_pi_q,   0.0f);
    pi_reset(&s_pi_spd, 0.0f);

    s_ramp_rpm  = 0.0f;
    s_oc_cnt    = 0u;
    s_slow_ms   = 0u;
    s_stall_ms  = 0u;
    s_cfb_ms    = 0u;
    s_ic1x = s_ic1y = s_ic2x = s_ic2y = 0.0f;
    s_ic1n = s_ic2n = 0u;
    s_cl_v0  = 0.0f;
    s_rev_cnt = 0u;

    g_foc.fault         = FAULT_NONE;
    g_foc.state         = ST_ALIGN;
    g_foc.tick_in_state = 0u;
    g_foc.iq_ref        = 0.0f;
}

static void foc_stop(void)
{
    g_foc.state         = ST_IDLE;
    g_foc.tick_in_state = 0u;
    g_foc.vd = 0.0f;
    g_foc.vq = 0.0f;
    g_foc.id_ref = 0.0f;
    g_foc.iq_ref = 0.0f;
    g_foc.rpm_ref = 0.0f;
    s_ramp_rpm = 0.0f;

    pi_reset(&s_pi_d,   0.0f);
    pi_reset(&s_pi_q,   0.0f);
    pi_reset(&s_pi_spd, 0.0f);

    pwm_neutral();
}

/* ---- 6.3 定位: 电压矢量固定在已知角度, 把转子拉过去 ----------------------*/
static void out_align(uint16_t ccr[3])
{
    uint32_t tk    = g_foc.tick_in_state;
    float    t     = (float)tk * FOC_TS;
    float    tramp = (float)ALIGN_MS * 0.001f * ALIGN_RAMP_FRAC;
    float    amp   = g_tune.align_v * clampf(t / tramp, 0.0f, 1.0f);
    float    th, s, c, x, y;

    th = (tk >= ALIGN_I1_END) ? 0.0f
       : ((tk >= ALIGN_I0_END) ? (0.5f * FOC_PI_F) : 0.0f);

    g_foc.theta = th;
    g_foc.vd    = amp;
    g_foc.vq    = 0.0f;

    s = sinf(th);
    c = cosf(th);

    svpwm(amp, 0.0f, s, c, g_foc.vbus, ccr);

    clarke_raw(g_foc.ia_f, g_foc.ib_f, g_foc.ic_f, &x, &y);

    if ((tk >= ALIGN_IA_T0) && (tk < ALIGN_IA_T1))
    {
        s_ic1x += x;
        s_ic1y += y;
        s_ic1n++;
    }
    else if ((tk >= ALIGN_IB_T0) && (tk < ALIGN_IB_T1))
    {
        s_ic2x += x;
        s_ic2y += y;
        s_ic2n++;
    }

    park(x, y, s, c, &g_foc.id, &g_foc.iq);
}

/* 电流采样自校准 */
static uint8_t ic_cal(void)
{
    float x1, y1, x2, y2, s1, s2, sm, det;

    if ((s_ic1n < 100u) || (s_ic2n < 100u)) return 1u;

    x1 = s_ic1x / (float)s_ic1n;
    y1 = s_ic1y / (float)s_ic1n;
    x2 = s_ic2x / (float)s_ic2n;
    y2 = s_ic2y / (float)s_ic2n;

    s1 = sqrtf(x1 * x1 + y1 * y1);
    s2 = sqrtf(x2 * x2 + y2 * y2);
    sm = 0.5f * (s1 + s2);

    if (sm < 0.03f) return 1u;

    det = (x1 * y2 - x2 * y1) / (sm * sm);
    if (absf(det) < 0.25f) return 1u;

    s_cc0 =  (y2 / sm) / det;
    s_cc1 = -(x2 / sm) / det;
    s_cc2 = -(y1 / sm) / det;
    s_cc3 =  (x1 / sm) / det;

    return 0u;
}

/* ---- 6.4 开环 V/f --------------------------------------------------------*/
static void out_open(uint16_t ccr[3])
{
    float t = (float)g_foc.tick_in_state * FOC_TS;
    float f, amp, s, c, ial, ibe;

    f   = g_tune.open_f0 + (g_tune.open_f1 - g_tune.open_f0)
                           * clampf(t / OPEN_FREQ_RAMP_S, 0.0f, 1.0f);
    amp = g_tune.open_v0 + (g_tune.open_v1 - g_tune.open_v0)
                           * clampf(t / OPEN_VOLT_RAMP_S, 0.0f, 1.0f);

    g_foc.ol_theta = wrap2pi(g_foc.ol_theta + FOC_TWO_PI_F * f * FOC_TS);
    g_foc.theta    = g_foc.ol_theta;

    if ((g_hall.valid != 0u) &&
        (g_foc.tick_in_state >= ID_START_TK) &&
        (g_foc.tick_in_state <  ID_END_TK))
    {
        float a1 = g_foc.ol_theta - g_hall.theta;
        float a2 = g_foc.ol_theta + g_hall.theta;

        s_phs_c += cosf(a1);
        s_phs_s += sinf(a1);
        s_mir_c += cosf(a2);
        s_mir_s += sinf(a2);
        s_phs_n++;
    }

    s = sinf(g_foc.theta);
    c = cosf(g_foc.theta);

    g_foc.vd = 0.0f;
    g_foc.vq = amp;

    svpwm(0.0f, amp, s, c, g_foc.vbus, ccr);

    clarke(g_foc.ia_f, g_foc.ib_f, g_foc.ic_f, &ial, &ibe);
    park(ial, ibe, s, c, &g_foc.id, &g_foc.iq);
}

/* 霍尔方向 + 偏置识别(开环锁相) */
static uint8_t hall_identify(void)
{
    float m1, m2, n, ang, s_new;

    if (s_phs_n < 500u) return 1u;

    n  = (float)s_phs_n;
    m1 = sqrtf(s_phs_c * s_phs_c + s_phs_s * s_phs_s) / n;
    m2 = sqrtf(s_mir_c * s_mir_c + s_mir_s * s_mir_s) / n;

    if ((m1 < 0.5f) && (m2 < 0.5f)) return 1u;

    if (m1 >= m2)
    {
        ang   = atan2f(s_phs_s, s_phs_c);
        s_new = s_shift_rad + ang;
    }
    else
    {
        if (g_hall.speed_rpm > 1.0f) return 1u;

        ang   = atan2f(s_mir_s, s_mir_c);
        s_new = ang - s_shift_rad;
        s_hall_mirror ^= 1u;
    }

    s_shift_rad = wrap2pi(s_new);

    g_hall.valid = 0u;
    g_hall.dir   = 0;

    return 0u;
}

/* ---- 6.5 双闭环: 霍尔角度 + 速度环 1kHz(外) + 电流环 10kHz(内) ----------*/
static void out_closed(uint16_t ccr[3])
{
    float s, c, step, tgt;

    if ((g_foc.tick % SPEED_DIV) == 0u)          /* 速度环 1kHz */
    {
        step = 400.0f * (float)SPEED_DIV * FOC_TS;   /* 400rpm/s 的斜坡 */

        s_pi_spd.kp      = g_tune.speed_kp;
        s_pi_spd.ki      = g_tune.speed_ki;
        s_pi_spd.out_min = -g_tune.iq_limit;
        s_pi_spd.out_max =  g_tune.iq_limit;

        tgt = clampf(g_tune.rpm_cmd, -SPEED_MAX_RPM, SPEED_MAX_RPM);

        if (tgt > s_ramp_rpm)
        {
            s_ramp_rpm += step;
            if (s_ramp_rpm > tgt) s_ramp_rpm = tgt;
        }
        else if (tgt < s_ramp_rpm)
        {
            s_ramp_rpm -= step;
            if (s_ramp_rpm < tgt) s_ramp_rpm = tgt;
        }

        g_foc.rpm_ref = s_ramp_rpm;
        g_foc.rpm_fbk = g_hall.speed_rpm;
        g_foc.iq_ref  = pi_run(&s_pi_spd, g_foc.rpm_ref - g_foc.rpm_fbk);
    }

#if (USE_FOC_MODE == 1)
    /* 走 6.4.3 无感 Simulink 模型(FOC_Mode.c):
       1) 先用自校准矩阵算出正序 ialpha/ibeta, 反变换成对称三相送入模型(自动修正采样相序/极性);
       2) 模型内部自带 状态机(定位->开环->无感闭环) + SMO 滑膜观测器 + 速度/电流双闭环;
       3) 模型内部 SVPWM 乘了 -1(D = 0.5 - V/Vbus), 此处用 PWM_FULL - rtY.tABC[i] 翻回正号 */
    {
        uint8_t i;

        clarke(g_foc.ia_f, g_foc.ib_f, g_foc.ic_f, &g_foc.ialpha, &g_foc.ibeta);

        rtU.ia        = g_foc.ialpha;
        rtU.ib        = -0.5f * g_foc.ialpha + FOC_SQRT3_2 * g_foc.ibeta;
        rtU.ic        = -0.5f * g_foc.ialpha - FOC_SQRT3_2 * g_foc.ibeta;
        rtU.vbus      = (g_foc.vbus > 5.0f) ? g_foc.vbus : VBUS_DEFAULT;
        rtU.SpeedRef  = clampf(g_tune.rpm_cmd, -SPEED_MAX_RPM, SPEED_MAX_RPM);
        rtU.HALLTheat = g_hall.theta;
        rtU.HALLSpeed = g_hall.speed_rpm;

        /* 视频 04:05 演示: 有感模式(HallState==0)下若拔掉霍尔编码器线(g_hall.lost), 立即封锁输出停机; 插回拨动后自动恢复 */
        if ((HallState == 0u) && (g_hall.lost != 0u) && (rtDW.Motor_state == 4.0))
        {
            rtDW.Integrator_DSTATE   = 0.0f;
            rtDW.Integrator_DSTATE_c = 0.0f;
            rtDW.Integrator_DSTATE_m = 0.0f;
            ccr[0] = CCR_NEUTRAL;
            ccr[1] = CCR_NEUTRAL;
            ccr[2] = CCR_NEUTRAL;
            return;
        }

        FOC_Mode_step();

        /* 在 Simulink 开环阶段(Motor_state==3)后半段自动标定霍尔偏置与相序, 确保切入 HallState=0 有感模式不飞车 */
        if ((rtDW.Motor_state == 3.0) && (s_hall_cal_done == 0u) &&
            (g_foc.tick_in_state >= 15000u) && (g_foc.tick_in_state < 28000u) &&
            (g_hall.valid != 0u))
        {
            float a1 = rtDW.Merge1 - g_hall.theta;
            float a2 = rtDW.Merge1 + g_hall.theta;
            s_phs_c += cosf(a1);
            s_phs_s += sinf(a1);
            s_mir_c += cosf(a2);
            s_mir_s += sinf(a2);
            s_phs_n++;
        }
        else if ((rtDW.Motor_state == 4.0) && (s_hall_cal_done == 0u))
        {
            s_hall_cal_done = (hall_identify() == 0u) ? 1u : 2u;
        }

        for (i = 0u; i < 3u; i++)
        {
            ccr[i] = (uint16_t)clampf(PWM_FULL - rtY.tABC[i], CCR_MIN, CCR_MAX);
        }

        g_foc.rpm_ref = rtU.SpeedRef;
        g_foc.rpm_fbk = (HallState != 0u) ? rtDW.UnitDelay1_DSTATE : g_hall.speed_rpm;
        g_foc.iq_ref  = rtDW.Merge;               /* 当前 q 轴给定电流 */
        g_foc.theta   = rtDW.Merge1;              /* 当前驱动电角度 */
        s = sinf(g_foc.theta);
        c = cosf(g_foc.theta);
        park(g_foc.ialpha, g_foc.ibeta, s, c, &g_foc.id, &g_foc.iq);
    }
    return;
#endif

    /* 电流环 10kHz */
    s_pi_d.kp = g_tune.curr_kp;
    s_pi_q.kp = g_tune.curr_kp;
    s_pi_d.ki = g_tune.curr_ki;
    s_pi_q.ki = g_tune.curr_ki;
    g_foc.theta = g_hall.theta;
    s = sinf(g_foc.theta);
    c = cosf(g_foc.theta);

    clarke(g_foc.ia_f, g_foc.ib_f, g_foc.ic_f, &g_foc.ialpha, &g_foc.ibeta);
    park(g_foc.ialpha, g_foc.ibeta, s, c, &g_foc.id, &g_foc.iq);

    g_foc.vd = pi_run(&s_pi_d, g_foc.id_ref - g_foc.id);
    g_foc.vq = pi_run(&s_pi_q, g_foc.iq_ref - g_foc.iq);

    svpwm(g_foc.vd, g_foc.vq, s, c, g_foc.vbus, ccr);
}

/* ---- 6.6 状态机 + 保护, 每 100us 一次 -----------------------------------*/
static uint8_t state_active(void)
{
    return (uint8_t)((g_foc.state == ST_ALIGN) ||
                     (g_foc.state == ST_OPEN)  ||
                     (g_foc.state == ST_CLOSED));
}

static void vm_step(float ipk)
{
    if (state_active())
    {
        if (ipk > OC_TRIP_A)
        {
            if (s_oc_cnt < 0xFFFFu) s_oc_cnt++;
            if (s_oc_cnt >= OC_CONFIRM_CNT)
            {
                fault_set(FAULT_OC);
                return;
            }
        }
        else
        {
            s_oc_cnt = 0u;
        }
    }

    switch (g_foc.state)
    {
    case ST_ALIGN:
        if (g_foc.tick_in_state >= ALIGN_TICKS)
        {
#if (USE_FOC_MODE == 0)
            if (g_hall.lost)
            {
                fault_set(FAULT_NOHALL);
                return;
            }
#endif

            if (ic_cal() != 0u)
            {
                fault_set(FAULT_CURR);
                return;
            }

#if (USE_FOC_MODE == 1)
            memset(&rtDW, 0, sizeof(rtDW));
            FOC_Mode_initialize();
  HallState = 1U;  /* 1=磁链无感控制, 0=霍尔有感控制 (可在 Watch 窗口实时改) */
  flash_param_load(); /* 上电自动读取 Flash 保存的参数(带有效范围保护) */
            g_foc.state         = ST_CLOSED;
            g_foc.tick_in_state = 0u;
#else
            g_foc.state         = ST_OPEN;
            g_foc.tick_in_state = 0u;
            g_foc.ol_theta      = 0.0f;
#endif
        }
        break;

    case ST_OPEN:
        if ((s_hall_cal_done == 0u) && (g_foc.tick_in_state >= ID_END_TK))
        {
            s_hall_cal_done = (hall_identify() == 0u) ? 1u : 2u;
        }

        if (g_foc.tick_in_state >= OPEN_TICKS)
        {
            float s, c, ial, ibe, iq;

            if ((s_hall_cal_done != 1u) || g_hall.lost ||
                (g_hall.valid == 0u) || (g_hall.speed_abs < 30.0f))
            {
                break;
            }

            s = sinf(g_hall.theta);
            c = cosf(g_hall.theta);
            clarke(g_foc.ia_f, g_foc.ib_f, g_foc.ic_f, &ial, &ibe);
            park(ial, ibe, s, c, &g_foc.id, &iq);

            pi_reset(&s_pi_spd, clampf(iq, -g_tune.iq_limit, g_tune.iq_limit));
            pi_reset(&s_pi_d,   0.0f);
            pi_reset(&s_pi_q,   g_foc.vq);

#if (USE_FOC_MODE == 1)
            memset(&rtDW, 0, sizeof(rtDW));
            FOC_Mode_initialize();
            rtDW.Integrator_DSTATE   = clampf(iq, -3.0f, 3.0f);
            rtDW.Saturation          = rtDW.Integrator_DSTATE;
            rtDW.Integrator_DSTATE_m = g_foc.vq;
#endif

            s_cl_v0       = g_hall.speed_rpm;
            s_ramp_rpm    = g_hall.speed_rpm;
            g_foc.rpm_ref = g_hall.speed_rpm;
            g_foc.id_ref  = 0.0f;
            g_foc.iq_ref  = iq;

            g_foc.state         = ST_CLOSED;
            g_foc.tick_in_state = 0u;
        }
        break;

    case ST_CLOSED:
#if (USE_FOC_MODE == 0)
        if ((g_foc.tick_in_state > 1500u) && (g_foc.tick_in_state < 10000u) &&
            (g_foc.rpm_ref > 20.0f) && (g_foc.rpm_fbk < (s_cl_v0 - 8.0f)))
        {
            if (s_rev_cnt < 0xFFFFu) s_rev_cnt++;
            if (s_rev_cnt >= 100u)
            {
                fault_set(FAULT_POLAR);
                return;
            }
        }
        else
        {
            s_rev_cnt = 0u;
        }

        if ((absf(g_foc.iq_ref) > 0.3f) && (absf(g_foc.iq) < 0.03f) &&
            (absf(g_foc.vq) > (0.5f * g_foc.vbus * FOC_1_SQRT3)))
        {
            if ((g_foc.tick % 100u) == 0u)
            {
                if (++s_cfb_ms >= 30u)
                {
                    s_cfb_ms = 0u;
                    fault_set(FAULT_CURR);
                    return;
                }
            }
        }
        else
        {
            s_cfb_ms = 0u;
        }

        if ((g_foc.tick_in_state > ((uint32_t)STALL_ARM_MS * 10u)) &&
            (absf(g_foc.iq_ref) > STALL_IQ_A) &&
            (g_hall.speed_abs < STALL_RPM) &&
            (absf(g_foc.rpm_ref) > (2.0f * STALL_RPM)))
        {
            if ((g_foc.tick % 100u) == 0u)
            {
                if (++s_stall_ms >= (STALL_MS / 10u))
                {
                    s_stall_ms = 0u;
                    fault_set(FAULT_STALL);
                    return;
                }
            }
        }
        else
        {
            s_stall_ms = 0u;
        }
#endif
        break;

    case ST_FAULT:
        if (g_foc.tick_in_state >= RETRY_TICKS)
        {
            if (g_foc.retry < 200u) g_foc.retry++;
            if (g_foc.retry <= FAULT_RETRY_MAX)
            {
                g_foc.fault         = FAULT_NONE;
                g_foc.state         = ST_IDLE;
                g_foc.tick_in_state = 0u;
                s_oc_cnt  = 0u;
                s_slow_ms = 0u;
                s_cfb_ms  = 0u;
            }
        }
        break;

    default:
        break;
    }

    if ((state_active()) && ((g_foc.tick % 100u) == 0u))
    {
        if ((g_foc.vbus < s_vbus_lo) || (g_foc.vbus > s_vbus_hi) ||
            (g_hall.speed_abs > (SPEED_MAX_RPM * 1.2f)))
        {
            if (++s_slow_ms >= (SPEED_FAULT_MS / 10u))
            {
                if (g_foc.vbus < s_vbus_lo)      fault_set(FAULT_UV);
                else if (g_foc.vbus > s_vbus_hi) fault_set(FAULT_OV);
                else                           fault_set(FAULT_OS);
                return;
            }
        }
        else
        {
            s_slow_ms = 0u;
        }
    }
}

/*==============================================================================
 * 7. 上报 / 按键 / 1ms 任务
 *============================================================================*/

static float state_code(void)
{
    if (g_foc.fault != FAULT_NONE)  return (CODE_FAULT_BASE + (float)g_foc.fault);
    if (g_foc.offset_ok == 0u)      return CODE_CAL;

    switch (g_foc.state)
    {
    case ST_ALIGN:  return CODE_ALIGN;
    case ST_OPEN:   return CODE_OPEN;
#if (USE_FOC_MODE == 1)
    case ST_CLOSED: return (10.0f + (float)rtDW.Motor_state);
#else
    case ST_CLOSED: return CODE_CLOSED;
#endif
    default:        return 0.0f;
    }
}

/* VOFA+ JustFloat: 10 个 float + 帧尾 {00 00 80 7F} */
static void vofa_send(void)
{
    uint8_t tx[VOFA_CH_NUM * 4u + 4u];
    float   ch[VOFA_CH_NUM];
    uint8_t tail[4] = {0x00u, 0x00u, 0x80u, 0x7Fu};
    uint8_t i;

    ch[0] = g_foc.ia_f;
    ch[1] = g_foc.ib_f;
    ch[2] = g_foc.ic_f;
    ch[3] = g_foc.rpm_fbk;
    ch[4] = g_foc.rpm_ref;
    ch[5] = g_foc.iq;
    ch[6] = g_foc.iq_ref;
    ch[7] = g_foc.id;
    ch[8] = g_foc.vbus;
    ch[9] = state_code();

    for (i = 0u; i < VOFA_CH_NUM; i++)
    {
        memcpy(&tx[i * 4u], &ch[i], 4u);
    }
    memcpy(&tx[VOFA_CH_NUM * 4u], tail, 4u);

    HAL_UART_Transmit(&huart3, tx, (uint16_t)sizeof(tx), VOFA_TX_TIMEOUT_MS);
}

/*==============================================================================
 * 7.3 信盈达串口上位机 DMA 防丢帧接收 + 内部 Flash 掉电参数保存 (Page 63: 0x0801F800)
 *============================================================================*/
#define FLASH_PARAM_ADDR    0x0801F800UL
#define FLASH_PARAM_PAGE    63U
#define FLASH_PARAM_MAGIC   0x58594446UL  /* 'XYDF' */
#define UART_DMA_BUF_SZ     256U

/* 8 字节对齐(适配 STM32G4 FLASH_TYPEPROGRAM_DOUBLEWORD 64-bit 写入) */
typedef struct __attribute__((aligned(8)))
{
    uint32_t magic;
    float    rpm_cmd;
    float    speed_kp;
    float    speed_ki;
    float    curr_kp;
    float    curr_ki;
    float    flux;
    float    rs;
    float    l;
    float    pn;
    float    open_spd;
    float    vbus_hi;
    float    vbus_lo;
    uint8_t  hall_state;
    uint8_t  rsv[3];
    uint32_t crc;
} FlashParam_t;

static float    s_open_spd = 600.0f;
static uint8_t  s_uart_dma_buf[UART_DMA_BUF_SZ];
static uint16_t s_uart_rd_idx;
static uint8_t  s_rx_byte, s_pstate, s_pcmd, s_pidx, s_pdata[4];
static volatile uint8_t s_flash_save_req;

static uint32_t param_calc_crc(const FlashParam_t *p)
{
    const uint32_t *w = (const uint32_t *)p;
    uint32_t sum = 0xA5A55A5AUL;
    uint32_t i;
    for (i = 0u; i < (sizeof(FlashParam_t) / 4u - 1u); i++)
    {
        sum = (sum << 5) + (sum >> 27) + w[i];
    }
    return sum;
}

/* 将当前电机与 PI 参数写入 STM32G431 最后一页 Flash (0x0801F800) */
static void flash_param_save(void)
{
    FlashParam_t          param;
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t              page_err = 0u;
    const uint64_t       *src64;
    uint32_t              addr, i, n_dword;
    uint8_t               was_running = (g_foc.state != ST_IDLE) ? 1u : 0u;

    /* 擦写 Flash 期间 CPU 会暂停取指, 先将 PWM 封为 50% 零线电压确保功率管绝对安全 */
    pwm_neutral();

    memset(&param, 0, sizeof(param));
    param.magic      = FLASH_PARAM_MAGIC;
    param.rpm_cmd    = g_tune.rpm_cmd;
    param.speed_kp   = g_tune.speed_kp;
    param.speed_ki   = g_tune.speed_ki;
    param.curr_kp    = CurrPID.CurrKp;
    param.curr_ki    = CurrPID.CurrKi;
    param.flux       = Motor.flux;
    param.rs         = Motor.Rs;
    param.l          = Motor.L;
    param.pn         = Motor.Pn;
    param.open_spd   = s_open_spd;
    param.vbus_hi    = s_vbus_hi;
    param.vbus_lo    = s_vbus_lo;
    param.hall_state = HallState;
    param.crc        = param_calc_crc(&param);

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks     = FLASH_BANK_1;
    erase.Page      = FLASH_PARAM_PAGE;
    erase.NbPages   = 1u;

    if (HAL_FLASHEx_Erase(&erase, &page_err) == HAL_OK)
    {
        src64   = (const uint64_t *)&param;
        addr    = FLASH_PARAM_ADDR;
        n_dword = (uint32_t)((sizeof(FlashParam_t) + 7u) / 8u);

        for (i = 0u; i < n_dword; i++)
        {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr, src64[i]) != HAL_OK)
            {
                break;
            }
            addr += 8u;
        }
    }

    HAL_FLASH_Lock();
    (void)was_running;
}

/* 上电从内部 Flash 加载已保存的参数(带魔数、CRC 与物理范围三重校验, 防止假参数导致失步) */
static void flash_param_load(void)
{
    const FlashParam_t *p = (const FlashParam_t *)FLASH_PARAM_ADDR;

    if (p->magic != FLASH_PARAM_MAGIC) return;
    if (p->crc   != param_calc_crc(p)) return;

    if ((p->rpm_cmd >= -SPEED_MAX_RPM) && (p->rpm_cmd <= SPEED_MAX_RPM) &&
        (absf(p->rpm_cmd) >= 50.0f))
    {
        g_tune.rpm_cmd = p->rpm_cmd;
    }
    if ((p->speed_kp > 0.0f) && (p->speed_kp < 10.0f))   g_tune.speed_kp = p->speed_kp;
    if ((p->speed_ki > 0.0f) && (p->speed_ki < 100.0f))  g_tune.speed_ki = p->speed_ki;
    if ((p->curr_kp  > 0.01f) && (p->curr_kp  < 20.0f))  { g_tune.curr_kp = p->curr_kp; CurrPID.CurrKp = p->curr_kp; }
    if ((p->curr_ki  > 0.1f)  && (p->curr_ki  < 5000.0f)){ g_tune.curr_ki = p->curr_ki; CurrPID.CurrKi = p->curr_ki; }
    /* 过滤上位机默认假值(如 100.0 / 50.0), 仅在物理合理范围内才覆盖模型参数 */
    if ((p->flux > 0.001f) && (p->flux < 0.5f))          Motor.flux = p->flux;
    if ((p->rs   > 0.05f)  && (p->rs   < 30.0f))         Motor.Rs   = p->rs;
    if ((p->l    > 1e-5f)  && (p->l    < 0.1f))          Motor.L    = p->l;
    if ((p->pn   >= 1.0f)  && (p->pn   <= 30.0f))        Motor.Pn   = p->pn;
    if ((p->vbus_hi > 15.0f) && (p->vbus_hi < 60.0f))    s_vbus_hi  = p->vbus_hi;
    if ((p->vbus_lo > 5.0f)  && (p->vbus_lo < s_vbus_hi))s_vbus_lo  = p->vbus_lo;
    HallState = (p->hall_state == 0u) ? 0u : 1u;
}

static void proto_dispatch(uint8_t cmd, const uint8_t *d)
{
    float    f;
    uint16_t v_hi, v_lo;

	
    s_can_active = 1u;  /* 收到上位机串口指令后自动接管电位器控制权 */

    if (cmd == 0x01u)
    {
        if (g_foc.state == ST_IDLE)
        {
            g_tune.enable = 1u;
            foc_start();
        }
        else if (g_foc.state != ST_FAULT)
        {
            g_tune.enable = 0u;
            foc_stop();
        }
        return;
    }
    else if (cmd == 0x0Eu)
    {
        s_flash_save_req = 1u;  /* 置位保存请求, 在主循环安全写入 Flash */
        return;
    }
    else if (cmd == 0x0Du)
    {
        /* 0x0D 电源电压阈值: 前两字节上限, 后两字节下限 */
        v_hi = (uint16_t)(((uint16_t)d[1] << 8) | (uint16_t)d[0]);
        v_lo = (uint16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[2]);
        if ((v_hi > 15u) && (v_hi < 60u))   s_vbus_hi = (float)v_hi;
        if ((v_lo > 5u)  && (v_lo < v_hi))  s_vbus_lo = (float)v_lo;
        return;
    }

    memcpy(&f, d, 4u);
    if (!(f == f)) return;  /* 过滤 NaN */

    switch (cmd)
    {
    case 0x02u: g_tune.rpm_cmd  = clampf(f, -SPEED_MAX_RPM, SPEED_MAX_RPM); break;
    case 0x03u: if (f > 0.0f) g_tune.speed_kp = f; break;
    case 0x04u: if (f >= 0.0f) g_tune.speed_ki = f; break;
    case 0x05u: if ((f > 0.01f) && (f < 20.0f))   { g_tune.curr_kp = f; CurrPID.CurrKp = f; } break;
    case 0x06u: if ((f > 0.1f)  && (f < 5000.0f)) { g_tune.curr_ki = f; CurrPID.CurrKi = f; } break;
    case 0x07u: if ((f > 0.001f) && (f < 0.5f))   Motor.flux = f; break;
    case 0x08u: if ((f > 0.05f)  && (f < 30.0f))  Motor.Rs   = f; break;
    case 0x09u: if ((f > 1e-5f)  && (f < 0.1f))   Motor.L    = f; break;
    case 0x0Au: if ((f >= 1.0f)  && (f <= 30.0f)) Motor.Pn   = f; break;
    case 0x0Bu: if ((f >= 100.0f)&& (f <= 1500.0f)) s_open_spd = f; break;
    case 0x0Cu: HallState = (f != 0.0f) ? 0u : 1u; break; /* 上位机勾选有感发 1.0f -> HallState=0(有感); 取消勾选发 0.0f -> HallState=1(无感) */
    default: break;
    }
}

static void proto_byte(uint8_t b)
{
    switch (s_pstate)
    {
    case 0u:
        if (b == 0xAAu) s_pstate = 1u;
        break;
    case 1u:
        if (b == 0x55u)      s_pstate = 2u;
        else if (b != 0xAAu) s_pstate = 0u;
        break;
    case 2u:
        s_pcmd   = b;
        s_pidx   = 0u;
        /* 0x01(启停) 与 0x0E(保存参数) 均为无 4 字节数据的短帧: AA 55 CMD 55 AA */
        s_pstate = ((b == 0x01u) || (b == 0x0Eu)) ? 5u : 3u;
        break;
    case 3u:
        s_pdata[s_pidx++] = b;
        if (s_pidx >= 4u) s_pstate = 5u;
        break;
    case 5u:
        s_pstate = (b == 0x55u) ? 6u : 0u;
        break;
    case 6u:
        if (b == 0xAAu) proto_dispatch(s_pcmd, s_pdata);
        s_pstate = 0u;
        break;
    default:
        s_pstate = 0u;
        break;
    }
}

/* 串口3 DMA 环形接收初始化 + 1ms 轮询解析(彻底解决 921600 波特率滑块连发丢帧问题) */
static void uart3_dma_rx_init(void)
{
    s_uart_rd_idx = 0u;
    if (HAL_UART_Receive_DMA(&huart3, s_uart_dma_buf, UART_DMA_BUF_SZ) == HAL_OK)
    {
        /* 若 DMA 正常绑定, 强制切为环形模式(Circular), 永不溢出停机 */
        if (huart3.hdmarx != NULL)
        {
            huart3.hdmarx->Instance->CCR &= ~DMA_CCR_EN;
            huart3.hdmarx->Instance->CCR |=  DMA_CCR_CIRC;
            huart3.hdmarx->Instance->CCR |=  DMA_CCR_EN;
        }
    }
    else
    {
        /* 兼容未在 msp 中关联 hdmarx 的工程: 回退到高优先级单字节中断接收 */
        HAL_NVIC_SetPriority(USART3_IRQn, 0, 0);
        HAL_NVIC_EnableIRQ(USART3_IRQn);
        HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
    }
}

static void uart3_dma_poll_1ms(void)
{
    uint16_t wr_idx;

    if (huart3.hdmarx != NULL)
    {
        /* 若发生硬件 ORE/FE/NE 错误, 立即清除标志保持 DMA 畅通 */
        if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_ORE | UART_FLAG_FE | UART_FLAG_NE))
        {
            __HAL_UART_CLEAR_OREFLAG(&huart3);
            __HAL_UART_CLEAR_FEFLAG(&huart3);
            __HAL_UART_CLEAR_NEFLAG(&huart3);
        }

        wr_idx = (uint16_t)(UART_DMA_BUF_SZ - __HAL_DMA_GET_COUNTER(huart3.hdmarx));
        if (wr_idx >= UART_DMA_BUF_SZ) wr_idx = 0u;

        while (s_uart_rd_idx != wr_idx)
        {
            proto_byte(s_uart_dma_buf[s_uart_rd_idx]);
            s_uart_rd_idx = (uint16_t)((s_uart_rd_idx + 1u) % UART_DMA_BUF_SZ);
        }
    }

    if (s_flash_save_req != 0u)
    {
        s_flash_save_req = 0u;
        flash_param_save();
    }
}

static void key_set_pull(void)
{
    GPIO_InitTypeDef gi = {0};

    gi.Pin   = KEY_Pin;
    gi.Mode  = GPIO_MODE_INPUT;
    gi.Pull  = GPIO_PULLDOWN;      /* 按键高有效: 平时必须保持低 */
    gi.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(KEY_GPIO_Port, &gi);
}

/* 按键 PC13 短按: 正反转互换 */
static void key_task(void)
{
    static uint8_t stable = (KEY_ACT_LVL != 0u) ? 0u : 1u;
    static uint8_t cnt;

    uint8_t now = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET)
                  ? 1u : 0u;

    g_key_lvl = now;

    if (now == stable)
    {
        cnt = 0u;
        return;
    }

    if (++cnt < KEY_DEBOUNCE_MS) return;

    cnt    = 0u;
    stable = now;

    if (now == KEY_ACT_LVL)                      /* 按下沿 */
    {
        g_key_cnt++;
        g_tune.rpm_cmd = -g_tune.rpm_cmd;
        if (absf(g_tune.rpm_cmd) < 1.0f)         /* 原来是 0: 给个默认正转 */
        {
#if (USE_FOC_MODE == 1)
            g_tune.rpm_cmd = 600.0f;
#else
            g_tune.rpm_cmd = 300.0f;
#endif
        }
    }
}

/* 转向控制: Watch 里把 g_dir_cmd 改成 1(正转) 或 0(反转) 即可 */
static void dir_task(void)
{
    uint8_t want = (g_dir_cmd != 0u) ? 1u : 0u;
    float   rpm;

    if (want != s_dir_shadow)        /* 调试器把它改了 -> 应用到转速给定 */
    {
        s_dir_shadow = want;

        rpm = absf(g_tune.rpm_cmd);
        if (rpm < 1.0f) rpm = 300.0f;

        g_tune.rpm_cmd = (want != 0u) ? rpm : -rpm;
    }
    else                             /* 转速给定被别处改了 -> 反向同步 */
    {
        s_dir_shadow = (g_tune.rpm_cmd >= 0.0f) ? 1u : 0u;
        g_dir_cmd    = s_dir_shadow;
    }
}

/* LED: 运行中 LED2=正转 / LED3=反转; 故障时 LED2 按码闪; 停机时 LED2 心跳 */
static void led_task(void)
{
    static uint16_t ms;
    uint8_t uv_ov;

    ms++;
    g_dir = (g_tune.rpm_cmd >= 0.0f) ? 1u : 0u;

    /* LED3(PC15): 欠压/过压保护指示灯 —— 24V 未开或超出阈值时常亮, 24V 正常时熄灭 (与演示视频 01:28 完全一致) */
    uv_ov = (uint8_t)((g_foc.vbus < s_vbus_lo) || (g_foc.vbus > s_vbus_hi) ||
                      (g_foc.fault == FAULT_UV) || (g_foc.fault == FAULT_OV));
    HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, (uv_ov != 0u) ? LED_ON : LED_OFF);

    /* LED2(PC14): 运行状态指示灯 —— 运行中常亮, 待机慢闪, 故障快闪 */
    if (g_foc.state == ST_FAULT)
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin,
                          ((ms % 200u) < 100u) ? LED_ON : LED_OFF);
    }
    else if (g_foc.state == ST_IDLE)
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin,
                          ((ms % 1000u) < 100u) ? LED_ON : LED_OFF);
    }
    else
    {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, LED_ON);
    }
}

/* 1ms 任务 */
static void task_1ms(void)
{
    static uint16_t t_vbus, t_vofa;

    uart3_dma_poll_1ms();
#if (USE_CAN_CONTROL == 1)
    fdcan_poll_1ms();
#endif
    key_task();
    dir_task();
    led_task();

    if (++t_vbus >= 10u)
    {
        t_vbus = 0u;
        vbus_update();
#if (USE_POT_SPEED == 1)
        if (s_can_active == 0u)
        {
            pot_update();
        }
#endif
    }

    if (++t_vofa >= VOFA_PERIOD_MS)
    {
        t_vofa = 0u;
        vofa_send();
    }

    if ((g_tune.enable == 0u) && (g_foc.state != ST_IDLE))
    {
        foc_stop();
    }
}

/* 上电外设启动: 运放 -> PWM -> ADC 校准 -> 霍尔 -> ADC 注入 */
static void bsp_start(void)
{
    HAL_OPAMP_Start(&hopamp1);
    HAL_OPAMP_Start(&hopamp2);
    HAL_OPAMP_Start(&hopamp3);
    HAL_Delay(2);

    HAL_TIM_Base_Start(&htim1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    pwm_neutral();                    /* 三相 50%: 线电压 0 */

    /* ADC 校准必须在 ADEN=0 时做 */
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
    __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);

    /* 霍尔引脚内部上拉 + TIM4 50分频(3.2MHz) + 滤波 */
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD6 | GPIO_PUPDR_PUPD7 | GPIO_PUPDR_PUPD8);
    GPIOB->PUPDR |=  (GPIO_PUPDR_PUPD6_0 | GPIO_PUPDR_PUPD7_0 | GPIO_PUPDR_PUPD8_0);
    TIM4->CCER &= ~TIM_CCER_CC1E;
    TIM4->CCMR1 |= (0x0Fu << 4);
    TIM4->CCER |= TIM_CCER_CC1E;
    __HAL_TIM_SET_PRESCALER(&htim4, 50u - 1u);
    TIM4->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim4, TIM_FLAG_UPDATE | TIM_FLAG_CC1);
    __HAL_TIM_SET_COUNTER(&htim4, 0u);
    HAL_NVIC_SetPriority(TIM4_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
    HAL_TIMEx_HallSensor_Start_IT(&htim4);

    /* ADC1 开中断(主控节拍), ADC2 只转换不中断 */
    HAL_ADCEx_InjectedStart_IT(&hadc1);
    HAL_ADCEx_InjectedStart(&hadc2);
}

/* 10kHz 主中断: ADC1 注入组转换完成时调用 */
static void foc_isr_10k(void)
{
    uint32_t now = DWT->CYCCNT;
    uint16_t ccr[3];
    float    ipk;

    ccr[0] = CCR_NEUTRAL;
    ccr[1] = CCR_NEUTRAL;
    ccr[2] = CCR_NEUTRAL;

    /* 1) 零点标定阶段: 只标定, 不出力 */
    if (g_foc.offset_ok == 0u)
    {
        cal_zero_step();
        return;
    }

    g_foc.tick++;
    g_foc.tick_in_state++;
    g_foc.boot_tick++;

    /* 2) 读三相电流并滤波 */
    g_foc.ia = ((float)ADC1->JDR1 - g_foc.off_cnt[0]) * CURR_A_PER_LSB;
    g_foc.ib = ((float)ADC2->JDR1 - g_foc.off_cnt[1]) * CURR_A_PER_LSB;
    g_foc.ic = ((float)ADC1->JDR2 - g_foc.off_cnt[2]) * CURR_A_PER_LSB;

    g_foc.ia_f += CURR_LPF_A * (g_foc.ia - g_foc.ia_f);
    g_foc.ib_f += CURR_LPF_A * (g_foc.ib - g_foc.ib_f);
    g_foc.ic_f += CURR_LPF_A * (g_foc.ic - g_foc.ic_f);

    ipk = absf(g_foc.ia);
    if (absf(g_foc.ib) > ipk) ipk = absf(g_foc.ib);
    if (absf(g_foc.ic) > ipk) ipk = absf(g_foc.ic);

    /* 3) 霍尔: 查跳变 + 外推角度 */
    hall_poll(now);
#if (USE_FOC_MODE == 0)
    g_foc.rpm_fbk = g_hall.speed_rpm;
#endif

    /* 4) 状态机 + 保护 */
    vm_step(ipk);

    /* 5) 自动启动: 上电等够 BOOT_DELAY 就自己跑 */
#if (AUTOSTART == 1)
    if ((g_foc.state == ST_IDLE) && (g_foc.boot_tick >= BOOT_TICKS) &&
        (g_tune.enable != 0u) && (g_foc.vbus >= s_vbus_lo))
    {
        foc_start();
    }
#endif

    /* 6) 按状态算三相占空比 */
    switch (g_foc.state)
    {
    case ST_ALIGN:  out_align(ccr);  break;
    case ST_OPEN:   out_open(ccr);   break;
    case ST_CLOSED: out_closed(ccr); break;

    default:
        g_foc.theta = g_hall.theta;
        break;
    }

    TIM1->CCR1 = ccr[0];
    TIM1->CCR2 = ccr[1];
    TIM1->CCR3 = ccr[2];
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint32_t next_tick;
  /* USER CODE END 1 */

  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_FDCAN1_Init();
  MX_OPAMP1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  /* DWT: 测速时基, 160MHz 32 位, 26.8s 才溢出 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  memset(&g_foc,  0, sizeof(g_foc));
  memset(&g_hall, 0, sizeof(g_hall));

  g_foc.state      = ST_IDLE;
  g_foc.fault      = FAULT_NONE;
  g_foc.vbus       = 0.0f;
  g_foc.off_cnt[0] = 2048.0f;
  g_foc.off_cnt[1] = 2048.0f;
  g_foc.off_cnt[2] = 2048.0f;

  FOC_Mode_initialize();

  /* 电流环输出限幅 = 母线 1/sqrt(3) 再留 5% 余量(SVPWM 线性区上限) */
  {
      float vsat = VBUS_DEFAULT * FOC_1_SQRT3 * 0.95f;

      pi_init(&s_pi_d, g_tune.curr_kp, g_tune.curr_ki, FOC_TS, -vsat, vsat);
      pi_init(&s_pi_q, g_tune.curr_kp, g_tune.curr_ki, FOC_TS, -vsat, vsat);
  }
  pi_init(&s_pi_spd, g_tune.speed_kp, g_tune.speed_ki, 0.001f,
          -g_tune.iq_limit, g_tune.iq_limit);

  /* 按键: 内部下拉(高电平有效) */
  key_set_pull();

  /* 串口3: 启动 DMA 环形接收(自动兼容中断回退), 彻底解决上位机拖动滑块丢帧 */
  uart3_dma_rx_init();

  hall_init(DWT->CYCCNT);           /* 先读一次霍尔, 角度定在扇区中间 */

#if (USE_CAN_CONTROL == 1)
  fdcan_init_rx();
#endif
  bsp_start();                      /* 开 PWM + ADC, 10kHz 中断开始跑 */

  HAL_Delay(60);                    /* 等零点标定(20ms)完成 */

  next_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    while ((int32_t)(HAL_GetTick() - next_tick) >= 0)
    {
        next_tick += 1u;
        task_1ms();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration (HSE 8MHz / 2 * 80 / 2 = 160MHz)
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
  RCC_OscInitStruct.PLL.PLLN = 80;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  HAL_ADC_Init(&hadc1);
  multimode.Mode = ADC_MODE_INDEPENDENT;
  HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode);
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  HAL_ADC_ConfigChannel(&hadc1, &sConfig);
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_6CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 2;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected);
  sConfigInjected.InjectedChannel = ADC_CHANNEL_12;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_2;
  HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected);
}

static void MX_ADC2_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  HAL_ADC_Init(&hadc2);
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  HAL_ADC_ConfigChannel(&hadc2, &sConfig);
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_6CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected);
}

static void MX_FDCAN1_Init(void)
{
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 20;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 10;
  hfdcan1.Init.NominalTimeSeg2 = 5;
  hfdcan1.Init.DataPrescaler = 20;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 10;
  hfdcan1.Init.DataTimeSeg2 = 5;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 1;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  HAL_FDCAN_Init(&hfdcan1);
}

static void MX_OPAMP1_Init(void)
{
  hopamp1.Instance = OPAMP1;
  hopamp1.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp1.Init.Mode = OPAMP_STANDALONE_MODE;
  hopamp1.Init.InvertingInput = OPAMP_INVERTINGINPUT_IO0;
  hopamp1.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp1.Init.InternalOutput = DISABLE;
  hopamp1.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp1.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  HAL_OPAMP_Init(&hopamp1);
}

static void MX_OPAMP2_Init(void)
{
  hopamp2.Instance = OPAMP2;
  hopamp2.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp2.Init.Mode = OPAMP_STANDALONE_MODE;
  hopamp2.Init.InvertingInput = OPAMP_INVERTINGINPUT_IO0;
  hopamp2.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp2.Init.InternalOutput = DISABLE;
  hopamp2.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp2.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  HAL_OPAMP_Init(&hopamp2);
}

static void MX_OPAMP3_Init(void)
{
  hopamp3.Instance = OPAMP3;
  hopamp3.Init.PowerMode = OPAMP_POWERMODE_NORMALSPEED;
  hopamp3.Init.Mode = OPAMP_STANDALONE_MODE;
  hopamp3.Init.InvertingInput = OPAMP_INVERTINGINPUT_IO0;
  hopamp3.Init.NonInvertingInput = OPAMP_NONINVERTINGINPUT_IO0;
  hopamp3.Init.InternalOutput = DISABLE;
  hopamp3.Init.TimerControlledMuxmode = OPAMP_TIMERCONTROLLEDMUXMODE_DISABLE;
  hopamp3.Init.UserTrimming = OPAMP_TRIMMING_FACTORY;
  HAL_OPAMP_Init(&hopamp3);
}

static void MX_TIM1_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 7999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_PWM_Init(&htim1);
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC4REF;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig);
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2);
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3);
  /* CH4 必须配成 PWM 模式2(CCR4=7998), 让比较事件落在计数波峰(三相下桥导通瞬间)触发 ADC */
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 7998;
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4);
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 120;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig);
  HAL_TIM_MspPostInit(&htim1);
}

static void MX_TIM4_Init(void)
{
  TIM_HallSensor_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 50 - 1;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0x0F;
  sConfig.Commutation_Delay = 0;
  HAL_TIMEx_HallSensor_Init(&htim4, &sConfig);
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC2REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig);
}

static void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 921600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  HAL_UART_Init(&huart3);
  HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8);
  HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8);
  HAL_UARTEx_DisableFifoMode(&huart3);
}

static void MX_DMA_Init(void)
{
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* ADC 注入组转换完成: 10kHz 控制节拍就在这个中断里 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;    /* ADC2 也会进这里, 只认 ADC1 */
    foc_isr_10k();
}

/* 霍尔跳变: TIM4 硬件清零计数器并进这个中断, 用 DWT 打时间戳(精度 6.25ns) */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    uint8_t raw;

    if (htim->Instance != TIM4) return;

    raw = hall_read_raw();
    g_hall.lost = (uint8_t)((raw == 0u) || (raw == 7u));

    if ((g_hall.lost == 0u) && (raw != g_hall.raw))
    {
        hall_on_edge(raw, DWT->CYCCNT);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        proto_byte(s_rx_byte);
        HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* 初始化失败: 先把三相封成 50%, 再死等, 防止上电就直通 */
  TIM1->CCR1 = CCR_NEUTRAL;
  TIM1->CCR2 = CCR_NEUTRAL;
  TIM1->CCR3 = CCR_NEUTRAL;

  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */