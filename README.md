# STM32G431 FOC 无刷电机驱动器（固件 + Simulink MBD + 五阶段控制演进）

<p align="left">
  <img src="https://img.shields.io/badge/MCU-STM32G431CBT6%20(160MHz)-0366d6?style=flat-square" alt="MCU">
  <img src="https://img.shields.io/badge/FOC-10kHz%203--Shunt%20SVPWM-2ea44f?style=flat-square" alt="FOC">
  <img src="https://img.shields.io/badge/MBD-MATLAB%20%2F%20Simulink%20R2021a-orange?style=flat-square" alt="Simulink">
  <img src="https://img.shields.io/badge/Observer-Hall%20%2B%20Flux%20Observer%20%2B%20SMO-8957e5?style=flat-square" alt="Observer">
  <img src="https://img.shields.io/badge/Bus-FDCAN%20500kbps%20%7C%20UART3%20DMA%20%7C%20VOFA%2B-informational?style=flat-square" alt="Bus">
  <img src="https://img.shields.io/badge/License-MIT-green?style=flat-square" alt="License">
</p>

基于 **STM32G431CBT6**（Cortex-M4F，160 MHz + 硬件 FPU + 3 路片内 OPAMP）与 **MATLAB/Simulink 基于模型设计（MBD）** 打造的永磁同步/无刷直流电机（PMSM/BLDC）矢量控制驱动器。项目完整覆盖 **10 kHz 下桥三电阻相电流采样、上电全自动免调试标定（零点 + $2\times 2$ 采样矩阵 + 霍尔锁相）、从开环 V/f 到非线性磁链无感及有无感在线融合的五阶段算法演进、FDCAN + 921600 DMA 串口 + VOFA+ 实时监控、8 路故障保护及内部 Flash 掉电存参**。

---

## 目录

- [系统整体架构](#系统整体架构)
- [仿真与真机实测展示](#仿真与真机实测展示)
- [核心技术亮点](#核心技术亮点)
- [上电全自动标定与运行状态机](#上电全自动标定与运行状态机)
- [五阶段控制算法演进](#五阶段控制算法演进)
- [硬件外设与引脚映射](#硬件外设与引脚映射)
- [通信协议与上位机联调指南](#通信协议与上位机联调指南)
- [保护机制与状态指示](#保护机制与状态指示)
- [内部 Flash 掉电参数存储](#内部-flash-掉电参数存储)
- [仓库目录结构与编译说明](#仓库目录结构与编译说明)
- [关联开源项目](#关联开源项目)

---

## 系统整体架构

```mermaid
flowchart LR
    PWR["24V 直流母线 & 三相逆变桥"] -->|"下桥三电阻采样"| OP["STM32G431 片内 OPAMP1/2/3"]
    OP -->|"ADC1(PA2/PB1) + ADC2(PA6)"| INJ["双 ADC 注入采样 (波峰零矢量触发)"]
    TIM1["TIM1 10kHz 中心对齐 PWM + DeadTime=120"] -->|"CH4 PWM2 CCR4=7998 TRGO"| INJ
    INJ -->|"10kHz foc_isr_10k()"| CAL["零点扣除 + LPF + 2x2 自校准 Clarke 矩阵"]
    CAL --> FOC["速度环 1kHz + 电流环 10kHz + SVPWM"]
    HALL["霍尔传感器 PB6/7/8"] -->|"TIM4 + DWT 160MHz (6.25ns)"| OBS["有感角度外推 / 非线性磁链观测器 + PLL"]
    OBS -->|"HallState 在线切换"| FOC
    FOC -->|"CCR1/2/3 互补输出 (300~7700)"| TIM1
    CAN["FDCAN1 PA11/12 (500 kbps)"] -->|"1ms 轮询自动接管"| CMD["多模态指令调度 + 400rpm/s 斜坡"]
    UART["USART3 PB10/11 (921600 DMA 环形收发)"] --> CMD
    UART -->|"JustFloat 10CH @ 500Hz"| VOFA["VOFA+ 实时波形监控"]
    POT["板上电位器 / 按键 PC13"] --> CMD
    CMD --> FOC
    CMD -->|"0x0E 保存 / 上电校验加载"| FLASH["内部 Flash Page 63 (0x0801F800)"]
```

---

## 仿真与真机实测展示

### 1. MATLAB / Simulink MBD 分层建模

| 顶层闭环仿真模型（`FOCMODE`） | 双速率控制与有无感融合调度（`FOC_Mode`） |
| :---: | :---: |
| ![Simulink 顶层闭环仿真模型](docs/images/simulink_top_focmode.png) | ![Simulink 双闭环与有无感融合架构](docs/images/simulink_foc_dual_loop.png) |
| 集成控制器 `FOC_Mode`、`Average-Value Inverter` 与 `Surface Mount PMSM` 表贴永磁同步电机完整闭环仿真 | 1 kHz 速度环 `Speedloop` + 10 kHz 电流环 `Currloop` 双速率触发，通过 `HallState` 在 `HALLSpeed` 与观测器转速间在线切换 |

![Simulink 电流环与双无感观测器内部结构](docs/images/simulink_currloop_observers.png)
*`Currloop` 核心内部结构：左上为 Stateflow 状态机 `Chart` 与多阶段切换逻辑（切入闭环后按 `HallState` 融合有感/无感电角度），左下完成 `Clark -> Park -> PI_Controller -> AntiPark -> SVPWM` 变换，右侧并行设计非线性磁链观测器 `FluxObserver` 与滑模观测器 `SMO1`。*

### 2. Simulink 闭环调速与双向阶跃仿真

![Simulink 双向阶跃调速仿真波形](docs/images/simulink_scope_speed_reverse.png)
*闭环启动与正反转动态响应仿真（`0 ~ 10 s`）：`0 ~ 3 s` 开环斜坡升速至 `600 rpm` → `3 s` 切入无感闭环并稳态跟踪 `600 rpm` → `4 s` 阶跃加速至 `1000 rpm` → `6 s` 阶跃反转至 `-600 rpm`，无明显超调且快速收敛。*

### 3. 真机 VOFA+ 实时监控与正反转闭环实测

![VOFA+ 上位机界面与起转稳态实测](docs/images/vofa_startup_dashboard.jpg)
*`VOFA+ 1.3.10` JustFloat `921600 bps` 10 通道实时监控界面（`COM7`）：完整捕获上电开环爬坡切闭环并稳定锁定 `+600 rpm` 过程（实测 `I3 = 589.15 rpm` 跟随 `I4 = 600.00 rpm`，`Id = -0.006 A`，母线电压 `I8 = 24.48 V`，状态码 `I9 = 14.0`）。*

![VOFA+ 真机正反转双向闭环实测波形](docs/images/vofa_closed_loop_bidirectional.png)
*真机连续启停与正反转切换实测：静止起转 → 稳态 `+600 rpm` → 反转 `-600 rpm` → 再次切换回 `+600 rpm`，双向换向收敛干脆，稳态跟踪精度高（`I3 = 592.05 rpm` vs `I4 = 600.00 rpm`，`Id = 0.0595 A`，`Vbus = 24.48 V`）。*

---

## 核心技术亮点

1. **10 kHz 中心对齐下桥三电阻精密采样**
   - 系统主频配至 `160 MHz`（`HSE 8 MHz / 2 × 80 / 2`），`TIM1` 工作在中央对齐模式 1（`ARR = 7999`），载波频率精确为 `160 MHz / (2 × 8000) = 10 kHz`（控制周期 `100 us`），死区 `DeadTime = 120`。
   - **关键同步时序**：三电阻下桥仅在上下桥开关“下桥三管同时导通”的计数波峰零矢量窗口存在有效相电流，因此将 `TIM1_CH4` 配为 `PWM Mode 2`（`CCR4 = 7998`），通过 `TIM_TRGO_OC4REF` 上升沿硬件同步触发 `ADC1`/`ADC2` 注入通道采样，并由 `ADC1` 注入完成中断（`HAL_ADCEx_InjectedConvCpltCallback`）驱动 `foc_isr_10k()`；三相比较值硬限幅在 `[300, 7700]`，同时保证下桥采样窗口和防直通安全裕量。
2. **上电全自动“三步自校准”，换电机/换线序免手调**
   - **电流偏置自标定**：上电封三相 50% 占空比（线电压为 0），连续采样 200 次（20 ms）自动消除 3 路 `OPAMP` 偏置零漂；
   - **电流采样 $2\times 2$ 矩阵自校准（`ic_cal()`）**：定位阶段先后在电角度 $0^\circ$ 和 $90^\circ$ 施加定子矢量并采样稳态电流 $(x_1, y_1)$、$(x_2, y_2)$，直接求逆构造 $2\times 2$ 校正矩阵 `[s_cc0, s_cc1; s_cc2, s_cc3]`，自动消除三相电流采样电阻公差、相序接反或运放反相导致的 `clarke()` 轴系畸变；
   - **开环复矢量锁相辨识霍尔（`hall_identify()`）**：开环拖动稳态阶段采样 500 点以上，分别累计同向复矢量 $\sum e^{j(\theta_{ol} - \theta_{hall})}$ 与镜像复矢量 $\sum e^{j(\theta_{ol} + \theta_{hall})}$，自动识别霍尔线序是否镜像并计算精确电角度偏置 `s_shift_rad`。
3. **高精度霍尔测速与角度外推（6.25 ns 时基）**
   - `TIM4` 启用硬件霍尔异或捕获（50 分频 `3.2 MHz` + 数字滤波 `0x0F`），结合内核 `DWT->CYCCNT` 160 MHz（`6.25 ns` 分辨率）记录精确跳变时刻；
   - 具备 `< 20 us`（3200 个时钟周期）毛刺滤除、高速漏扇区（`step = 2`，按 $120^\circ$ 步进）容错、0.5 s 超时停转清零以及每 `100 us` 的限幅电角度连续外推，同时在 `core` 层支持有感运行期拔掉霍尔线即时停机保护（插回后可安全恢复）。
4. **Simulink MBD + 手写双闭环双引擎架构**
   - 通过 `main.c` 中的编译期宏 `USE_FOC_MODE`（`0` = 手写双闭环 FOC；`1` = Simulink Embedded Coder 生成的 `FOC_Mode_step()`）实现架构对比与复用；
   - 当 `USE_FOC_MODE == 1` 时，外层先用自校准矩阵输出对称正序 $\alpha\beta$ 电流再反变换喂给模型，自动修正采样失配；同时用 `PWM_FULL - rtY.tABC[i]` 适配模型内部的占空比极性方向。
5. **非易失性参数持久化 + 全链路通信监控**
   - `USART3`（`921600 bps`）采用 `DMA1_Channel1` 硬件环形接收配合 1 ms 轮询解析，彻底解决上位机高频拖动调参滑块时的 `ORE/FE/NE` 溢出丢帧问题；
   - 同端口每 `2 ms` 向上位机推送 10 通道 VOFA+ JustFloat 实时波形；并支持通过 `FDCAN1`（500 kbps）接入整车/上位机 CAN 总线自动接管控制权。

---

## 上电全自动标定与运行状态机

固件默认配置 `AUTOSTART = 1`，上电后无需手动按键即可自主完成安全自检、标定与平滑起转：

1. **`0.00 s` | 电流零点标定（状态码 `1.0`）**：三相 50% 零矢量（`CCR = 4000`），采 200 次 ADC 注入均值写入 `g_foc.off_cnt[0..2]`；
2. **`0.02 ~ 0.50 s` | 待机稳压（`ST_IDLE`）**：等待 24 V 母线电压高于欠压阈值 `s_vbus_lo`（默认 `10.0 V`）；
3. **`0.50 ~ 1.10 s` | 两段预定位与电流矩阵自校准（`ST_ALIGN`，状态码 `10.0`）**：先拉向 $0^\circ$（`250 ms`）采样，再转至 $90^\circ$（`250 ms`）采样，最后归位 $0^\circ$（`100 ms`）后调用 `ic_cal()` 解算正交校正矩阵；
4. **`1.10 ~ 4.60 s` | V/f 开环拖动 + 霍尔锁相辨识（`ST_OPEN`，状态码 `11.0` / 模型状态 `3`）**：频率由 `2.0 Hz` 斜坡爬升至 `10.0 Hz`，电压由 `1.5 V` 升至 `3.5 V` 并稳态保持 `0.5 s`，期间自动完成 `hall_identify()`；
5. **平滑切换闭环（`ST_CLOSED`，状态码 `12.0` / 模型状态 `4` 为 `14.0`）**：将开环末态的 $i_q$、$v_q$ 无扰写入速度/电流环积分器初值，切入 **1 kHz 速度外环 + 10 kHz 电流内环**，并支持通过 `HallState` 变量在 **非线性磁链无感（`1`）** 与 **霍尔有感（`0`）** 间在线切换。

---

## 五阶段控制算法演进

项目在 [`algorithms/`](algorithms) 与 [`model/MY_FOC_Model/`](model/MY_FOC_Model) 中完整沉淀了 Simulink R2021a（`ert.tlc` 单精度浮点代码生成）从零搭建到有无感融合的全过程：

| 阶段目录 | 模型版本 | 控制策略与核心模块 | 关键实测/模型参数 |
| :--- | :---: | :--- | :--- |
| [`algorithms/01_OpenLoop_VF`](algorithms/01_OpenLoop_VF) | `v1.4` | V/f 开环压频比拖动（`VFMode_step`）：频率积分 + 反 Park + 零序注入 SVPWM | 载波 `10 kHz`、`PWM_FULL = 8000` |
| [`algorithms/02_Sensored_Hall`](algorithms/02_Sensored_Hall) | `v1.22` | 霍尔有感双闭环 FOC：外部导入精确 `theta` / `SpeedFd` + 1 kHz 速度环 + 10 kHz 电流环 | `SpeedKp=0.3389`, `SpeedKi=0.0144`, `CurrKp=0.17`, `CurrKi=35.0` |
| [`algorithms/03_Sensorless_SMO`](algorithms/03_Sensorless_SMO) | `v1.45` | Stateflow 启动状态机 + 离散滑模观测器（SMO）+ LPF + 正交锁相环（PLL）无感闭环 | `GainK=2000.0`, `GainM=50000.0`, `Rs=6.97 Ω`, `L=5.35 mH` |
| [`algorithms/04_Sensorless_FluxObserver`](algorithms/04_Sensorless_FluxObserver) | `v1.48` | 将 SMO 升级为 **Ortega 非线性磁链观测器** + 抗饱和 PLL，降低低速抖振 | `Gamma=100000.0`, `flux=0.016884 Wb`, `PLLKp=1131.2`, `PLLKi=640000.0` |
| [`algorithms/05_Hybrid_Fusion`](algorithms/05_Hybrid_Fusion) & `firmware/FOC_Motor_Control/MATLAB` | `v1.50` | **有无感在线融合架构**：暴露 `HallState` 与 `HALLTheat`/`HALLSpeed` 端口支持动态切换（主固件已针对实测 2 极对数电机更新 `Motor.Pn = 2.0F`） | `Pn=2.0`, `Rs=6.97 Ω`, `L=5.35 mH`, `flux=0.016884 Wb`, `LPFFilter=0.3`, `Ts=0.0001 s` |

> **非线性磁链观测器离散实现核心**（对应 `FOC_Mode.c`）：  
> 在静止 $\alpha\beta$ 坐标系中估计总磁链 $\hat{\boldsymbol{\psi}}_s$，扣除电感压降得转子磁链 $\hat{\boldsymbol{\psi}}_r = \hat{\boldsymbol{\psi}}_s - L\mathbf{i}_{\alpha\beta}$，利用磁链幅值误差 $e_{\psi} = \psi_f^2 - \|\hat{\boldsymbol{\psi}}_r\|^2$ 对反电势积分项注入非线性修正量 $\Gamma \hat{\boldsymbol{\psi}}_r e_{\psi}$，再经 $\hat{\psi}_{r\beta}\cos\hat{\theta} - \hat{\psi}_{r\alpha}\sin\hat{\theta}$ 鉴相输入抗饱和 PI 锁相环（PLL），输出低通滤波转速与无感电角度。

---

## 硬件外设与引脚映射

主控芯片为 **STM32G431CBT6**（LQFP48），外设配置可对照 [`FOC_Motor_Control.ioc`](firmware/FOC_Motor_Control/FOC_Motor_Control.ioc) 与 [`stm32g4xx_hal_msp.c`](firmware/FOC_Motor_Control/Core/Src/stm32g4xx_hal_msp.c)：

| 外设模块 | 引脚分配 | 硬件功能与关键参数 |
| :--- | :--- | :--- |
| **TIM1 互补 PWM** | `PA8/PA9/PA10` (`CH1/2/3`)<br>`PB13/PB14/PB15` (`CH1N/2N/3N`) | 中央对齐模式 1，`ARR=7999`（10 kHz），`DeadTime=120`；内部 `CH4`（PWM2, `CCR4=7998`）产生 `TRGO` 触发 ADC 注入 |
| **OPAMP1 / 2 / 3** | A 相：`PA1(+)/PA3(-)/PA2(OUT)`<br>B 相：`PA7(+)/PA5(-)/PA6(OUT)`<br>C 相：`PB0(+)/PB2(-)/PB1(OUT)` | 独立放大器模式，分别放大三相下桥采样电阻压降，对应 `CURR_A_PER_LSB = 0.02197265625 A/LSB` |
| **ADC1 / ADC2** | 注入：`ADC1_IN3(PA2)`、`ADC1_IN12(PB1)`、`ADC2_IN3(PA6)`<br>规则：`ADC2_IN1(PA0)`、`ADC1_IN11(PB12)` | `ADC1` 采 A/C 相注入 + `PB12` 电位器规则；`ADC2` 采 B 相注入 + `PA0` 母线电压规则（`0.020947 V/LSB`） |
| **TIM4 霍尔接口** | `PB6` (`CH1`), `PB7` (`CH2`), `PB8` (`CH3`) | 内部上拉，异或霍尔传感器模式，50 分频（`3.2 MHz`）+ `0x0F` 数字滤波，触发 `DWT->CYCCNT` 精确打标 |
| **FDCAN1** | `PA11` (`RX`), `PA12` (`TX`) | 经典 CAN `500 kbps`（`PCLK1=160MHz, Prescaler=20, Seg1=10, Seg2=5`），标准 ID 全接收至 `RX_FIFO0` |
| **USART3 + DMA** | `PB10` (`TX`), `PB11` (`RX`) | `921600 bps 8N1`；`DMA1_Channel1` 硬件切 Circular 环形接收防丢帧；`DMA1_Channel2` / 阻塞发送 VOFA+ |
| **按键 & LED** | `PC13` (按键), `PC14` (`LED2`), `PC15` (`LED3`) | `PC13` 内部下拉高有效（短按斜坡换向）；`LED2` 指示运行/待机/故障；`LED3` 指示母线欠压/过压 |

---

## 通信协议与上位机联调指南

### 1. 多模态控速优先级
系统支持 4 种控速来源（目标转速硬限幅 `±3000 rpm`，闭环外层带 `400 rpm/s` 斜坡限制）：
- **板上电位器**：`ADC1_IN11` 10 ms 采样 × 10 点滑动平均（`100 ms` 刷新），`2048~4095` 对应 `+600 ~ +2000 rpm`，`0~2047` 对应 `-2000 ~ -600 rpm`；
- **板载按键 `PC13`**：`30 ms` 消抖，短按使 `g_tune.rpm_cmd` 取反实现带斜坡平滑正反转切换；
- **FDCAN1 / USART3 接管**：一旦收到有效 CAN 指令或串口参数命令，自动置位 `s_can_active = 1`，自动屏蔽板上电位器防止电压漂移覆盖总线命令。

### 2. FDCAN1 经典 CAN 控制协议 & 第三方 USB-CAN 联调
> **关于仓库体积说明**：本开发调试过程中配套使用的第三方 USB-CAN 分析仪原厂软件/驱动与 PDF 说明书（如 CANalyst-II / USB-CAN Tool 安装包，共约 418 MB）属于第三方版权工具与二进制驱动，不直接包含在本开源代码仓内。实际联调时使用任意支持经典 CAN `500 kbps` 的 USB-CAN 分析仪，按以下 4 字节标准帧格式发送即可控制驱动器：

- **波特率**：`500 kbps`（标准数据帧，任意标准 ID，驱动端掩码 `0x000` 全接收）
- **帧格式（DLC = 4，推荐 `DLC = 4` 或 `8`）**：
  - `Byte[0]`：启停标志 —— `0x01` = 启动（自动从 `ST_IDLE` 进入全自动标定/运行），其他值 = 立即安全停机
  - `Byte[1]`：旋转方向 —— `0x01` = 正转，其他值 = 反转
  - `Byte[2..3]`：目标机械转速（大端 `uint16`，单位 `RPM`，驱动内部限幅 `±3000 rpm`）
- **USB-CAN Tool 实测发送示例**：
  - 正转 `1000 rpm`（`0x03E8`）：`01 01 03 E8`
  - 反转 `800 rpm`（`0x0320`）：`01 00 03 20`
  - 安全停机：`00 00 00 00`

### 3. USART3 上位机调参协议（`921600 bps, 8N1`）
- **定长数据帧（9 字节）**：`AA 55 CMD [4B Payload] 55 AA`（浮点型为 IEEE-754 小端 `float`）
- **短控制帧（5 字节，无 4B 数据体）**：`AA 55 CMD 55 AA`（仅 `0x01` 与 `0x0E`）

| 命令字 `CMD` | 帧长 | 数据类型与含义 | 有效物理量程校验 / 说明 |
| :---: | :---: | :--- | :--- |
| `0x01` | 5 B | 启停翻转控制 | `ST_IDLE` 时启动；非故障态下发送即停机 |
| `0x02` | 9 B | `float` 目标转速 `g_tune.rpm_cmd` | 限幅 `[-3000.0, +3000.0] rpm` |
| `0x03` | 9 B | `float` 速度环 `speed_kp` | `> 0.0` |
| `0x04` | 9 B | `float` 速度环 `speed_ki` | `>= 0.0` |
| `0x05` | 9 B | `float` 电流环 `CurrKp` | `(0.01, 20.0)`，同步写入 `CurrPID.CurrKp` |
| `0x06` | 9 B | `float` 电流环 `CurrKi` | `(0.1, 5000.0)`，同步写入 `CurrPID.CurrKi` |
| `0x07` | 9 B | `float` 电机永磁体磁链 `Motor.flux` | `(0.001, 0.5) Wb` |
| `0x08` | 9 B | `float` 电机定子相电阻 `Motor.Rs` | `(0.05, 30.0) Ω` |
| `0x09` | 9 B | `float` 电机定子相电感 `Motor.L` | `(1e-5, 0.1) H` |
| `0x0A` | 9 B | `float` 电机极对数 `Motor.Pn` | `[1.0, 30.0]` |
| `0x0B` | 9 B | `float` 开环参考转速 `s_open_spd` | `[100.0, 1500.0]` |
| `0x0C` | 9 B | `float` 有感/无感在线切换 `HallState` | 发送非 `0`（如 `1.0f`）→ 霍尔有感（`HallState=0`）；发送 `0.0f` → 磁链无感（`HallState=1`） |
| `0x0D` | 9 B | `uint16[2]`（小端）母线过欠压阈值 | 前 2 字节 `v_hi` `(15, 60)` V；后 2 字节 `v_lo` `(5, v_hi)` V |
| `0x0E` | 5 B | 写入内部 Flash 请求 | 置位 `s_flash_save_req`，在主循环安全封波后写入 Page 63 |

### 4. VOFA+ JustFloat 实时波形监控（`921600 bps`, 500 Hz / 每 2 ms）
驱动器持续通过 `USART3` 以 **JustFloat** 小端协议发送 10 个 `float32` + 帧尾 `{0x00, 0x00, 0x80, 0x7F}`：

| 通道 | `I0` | `I1` | `I2` | `I3` | `I4` | `I5` | `I6` | `I7` | `I8` | `I9` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **变量** | `ia_f` | `ib_f` | `ic_f` | `rpm_fbk` | `rpm_ref` | `iq` | `iq_ref` | `id` | `vbus` | `state_code` |
| **说明** | A相电流 | B相电流 | C相电流 | 转速反馈 | 转速给定 | q轴电流 | q轴参考 | d轴电流 | 母线电压(V) | 状态码 |

> **状态码 `I9` 含义**：`1.0` = 电流零点标定；`10.0` = 定位（`ST_ALIGN`）；`11.0` = V/f 开环（`ST_OPEN`）；`12.0` = 手写闭环（`USE_FOC_MODE=0`），`12.0 / 13.0 / 14.0` = Simulink 内部阶段（`10 + Motor_state`，分别对应定位/开环/闭环运行）；`100 + n` = 触发编号为 `n` 的保护故障。

---

## 保护机制与状态指示

| 故障码 | 宏定义 | 触发判据与防误触设计 |
| :---: | :--- | :--- |
| `101` | `FAULT_OC` | 任一相瞬时电流超过 `4.0 A` 且连续确认 3 次（`300 us`） |
| `102` | `FAULT_OV` | 母线电压高于 `s_vbus_hi`（默认 `30.0 V`）持续 `200 ms` |
| `103` | `FAULT_UV` | 母线电压低于 `s_vbus_lo`（默认 `10.0 V`）持续 `200 ms` |
| `104` | `FAULT_OS` | 转速绝对值超过 `1.2 × 3000 = 3600 rpm` 持续 `200 ms` |
| `105` | `FAULT_STALL` | 闭环运行 `1.5 s` 后，力矩电流给定 `> 0.6 A` 但反馈转速 `< 15 rpm`（且给定 `> 30 rpm`）持续 `2.0 s` |
| `106` | `FAULT_NOHALL` | 霍尔全 0 / 全 1 断线（`USE_FOC_MODE=1` 有感模式下立即封锁三相 50% 输出保安全） |
| `107` | `FAULT_CURR` | 定位阶段采样矢量幅值过小/行列式奇异，或闭环输出高压无电流反馈 |
| `108` | `FAULT_POLAR` | 切闭环过渡期速度反向掉速兜底停机保护 |

- **自恢复**：触发任意故障立即复位全部 PI 积分并输出 50% 零线电压，`3000 ms` 后自动尝试复位重启（上限 200 次）。
- **LED 指示**：`LED2 (PC14)` 运行常亮 / 待机慢闪（1 Hz）/ 故障快闪（5 Hz）；`LED3 (PC15)` 母线欠压或过压时常亮告警，24 V 正常时熄灭。

---

## 内部 Flash 掉电参数存储

- **存储地址**：`STM32G431CBT6`（128 KB Flash）最后一页 **Page 63**（`0x0801F800`）。
- **安全擦写保护**：STM32G4 为单 Bank Flash，擦写时 CPU 暂停取指。执行 `flash_param_save()` 前强制调用 `pwm_neutral()` 将三相比较器封锁为 `CCR = 4000`（50% 零矢量），再使用 8 字节对齐 `FlashParam_t` 按 64-bit 双字（`FLASH_TYPEPROGRAM_DOUBLEWORD`）编程。
- **三重上电校验**：`flash_param_load()` 依次验证魔数 `0x58594446`（`'XYDF'`）、32 位旋转累加 CRC 及每项参数物理合理域，自动拦截上位机未初始化的无效默认值，防止误改参数导致失步飞车。

---

## 仓库目录结构与编译说明

```text
STM32G431-FOC-Motor-Control/
├── firmware/
│   └── FOC_Motor_Control/
│       ├── FOC_Motor_Control.ioc          # STM32CubeMX 硬件配置工程
│       ├── Core/
│       │   ├── Inc/ (main.h, hall.h, ...)
│       │   └── Src/ (main.c, hall.c, stm32g4xx_it.c, stm32g4xx_hal_msp.c)
│       ├── MATLAB/                        # 实际链接进 Keil 的生成代码 (Pn=2.0)
│       │   ├── FOC_Mode.c / .h
│       │   ├── VFMode.c / .h
│       │   └── rtwtypes.h
│       ├── DSP_Lib/ & Middlewares/        # ARM Cortex-M4F 浮点 DSP 静态库 (arm_cortexM4lf_math.lib)
│       ├── Drivers/                       # STM32G4xx HAL 驱动 & CMSIS-Core 头文件
│       └── MDK-ARM/
│           └── FOC_Motor_Control.uvprojx  # Keil uVision5 工程文件（开箱即编译）
├── model/
│   └── MY_FOC_Model/
│       ├── FOCMODE.slx                    # Simulink R2021a 主仿真与代码生成模型
│       └── FocData.sldd                   # Simulink 数据字典 (Motor / CurrPID / Flux 变量)
├── algorithms/                            # 五阶段控制算法独立快照对比
│   ├── 01_OpenLoop_VF/
│   ├── 02_Sensored_Hall/
│   ├── 03_Sensorless_SMO/
│   ├── 04_Sensorless_FluxObserver/
│   └── 05_Hybrid_Fusion/
├── docs/
│   └── images/                            # Simulink 架构图、仿真与 VOFA+ 实测波形图
├── .gitignore
├── LICENSE
└── README.md
```

### 编译与烧录
1. **Keil MDK 编译**：使用 Keil uVision 5（ARMCC V5 / ARM Compiler 5）打开 [`firmware/FOC_Motor_Control/MDK-ARM/FOC_Motor_Control.uvprojx`](firmware/FOC_Motor_Control/MDK-ARM/FOC_Motor_Control.uvprojx)，点击 `Rebuild All` 编译生成 `.hex/.axf` 并通过 ST-Link / DAP-Link（SWD `PA13/PA14`）下载即可（工程内全部 HAL、CMSIS 与 `arm_cortexM4lf_math.lib` 依赖已精简保留且路径完整）。
2. **Keil Watch 实时在线调参**：可在仿真/Live Watch 窗口直接监控与修改全局结构体 `g_tune`、`g_foc`、`g_hall`、`g_dir_cmd` 及 `HallState`（`1` 无感 / `0` 有感）。
3. **Simulink 模型修改**：使用 MATLAB R2021a（需安装 Embedded Coder）打开 [`model/MY_FOC_Model/FOCMODE.slx`](model/MY_FOC_Model/FOCMODE.slx) 即可重新仿真或导出新版 `FOC_Mode.c/.h`。

---

## 关联开源项目

- **锂电池 BMS 全栈项目**：[11h-11/STM32-BQ76920-BMS](https://github.com/11h-11/STM32-BQ76920-BMS)（基于 `STM32F103C6T6 + BQ76920` 的 5S1P 锂电池 BMS 下位机固件 + 防变砖 RS485 IAP Bootloader + C++ Qt 6 四合一上位机），与本项目共同构成新能源“**BMS 电池管理 + FOC 电机驱动**”完整电控技术栈。
