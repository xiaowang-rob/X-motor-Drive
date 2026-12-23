# R/L 辨识模块（xmotor_calib）

`xmotor_calib.c/.h` 是从 XMotor-Sim 阶段九已验证流水线移植到固件侧的 Rs 与电感辨识算法，
原位于仓库根目录 `Firmwaresim/`，现作为 `motor_drive` 算法层的组成部分参与构建。

| MATLAB | C |
|---|---|
| `experiment_calibration_pipeline.m` | `xmotor_calib.c` 状态机 |
| `evaluate_R_validity.m` | `eval_R()` |
| `fit_Lab_matrix.m` | `eval_L()` + `solve4()` |
| `evaluate_saliency_validity.m` | `finish_L()` |

算法未改动：Rs = 低频单轴脉振 + α 锁相 + 门控；L = 750/1000 Hz 旋转 + 完整 αβ 矩阵 + 双频凸极判定。

## XDr-S 频域诊断入口

配置页的「RL频域诊断」使用 `CMD_RL_DIAGNOSTIC`。通过现有电机零点校准和
保护链路获取三相电流、母线及上一拍 CCR。采样入口使用 `xmc_sample_ab()`，
因此固件不需要再次设置 `i_lsb` 或重复标零。初次激励按电流上限的 55% 与
现有 R/L 参数估算，R 信号过弱时最多重试一次。校准电流限制激励目标，受电机额定电流约束。
反馈峰值单独记录。正式固件按电机最大电流和驱动硬件上限的较小值保护，不能用校准设定代替保护值。
固件在同一 α 方向保持励磁，先后测两个正向偏置，以实际平均电压差除以实际平均电流差。
L 的激励估算和软限流按 6 A 参考工况计算，输入低于 6 A 时使用较低的输入值。
上位机显示 Rs、L0、有效标志与 R 残差，诊断结果保留供对照，电机参数保持原值。
「RL校准」使用相同的辨识与保护流程，成功后应用 Rs、L0 和重新计算的电流环参数。
L0 写入 d/q 两轴的等效电感，结果可在上位机核对后手动保存到 Flash。

首次台架对照应记录绕组温度、四线电阻基准、两档校准电流的重复结果，
以及 20 kHz 节拍内的执行时间（含窗口结束的解矩阵）。

## 文件

```
motor/calibration/
├── xmotor_calib.h   接口、配置、结果、状态码
├── xmotor_calib.c   实现（纯 C99 + math.h，无 CMSIS 依赖）
└── ...
motor/tests/
└── test_xmotor_calib.c   闭环台架（PC 上编译运行）
```

`CMakeLists.txt` 已把 `xmotor_calib.c` 编入 `motor_drive`，并把本目录加入包含路径，
`mc_rl.h` 通过 `#include "xmotor_calib.h"` 直接使用。

## 集成步骤

### 1. 上电零点校准

所有下管导通、零电流，采 256 组三相码：

```c
uint16_t buf[256*3];
/* 采 256 次 ADC，存 buf */
xmc_calibrate_zero(&cfg, buf, 256);
```

### 2. 配置

```c
xmc_cfg_t cfg;
xmc_default_config(&cfg);
cfg.i_lsb   = 0.040283f;      /* 实测值：0.040283 或 0.080566，必须二选一 */
cfg.rs_est  = 0.1f;           /* 初步探测值 */
cfg.l_est   = 3.1e-3f;
cfg.f_r     = 2.0f;           /* = clamp(Rs_est/(2*pi*L_est)/10, 2, 15) */
cfg.n_r_cycles = 3.0f;        /* 低阻电机建议 4-6 */
cfg.f_l     = 750.0f;
cfg.f_l2    = 1000.0f;
cfg.t_l     = 0.020f;
cfg.t_settle= 0.25f;
cfg.s_min   = 0.20f;          /* 保守：低于 20% 不输出主轴方向 */
cfg.cond_max= 10.0f;
cfg.t_max   = 5.0f;           /* 按 f_r 调整：3/f_r + 2*t_settle + ... */
xmc_init(&cal, &cfg);
```

### 3. 运行

- ADC 触发中断里：

```c
xmc_isr_sample(&cal, adc_codes);        /* adc_codes = U,V,W 原始码 */
float va, vb;
xmc_get_voltage(&cal, &va, &vb);        /* 送入现有 SVPWM */
```

- 主循环：

```c
xmc_poll(&cal);
if (xmc_finished(&cal)) {
    xmc_result_t res;
    xmc_get_result(&cal, &res);
    /* res.r_valid / l0_valid / saliency_valid / axis_valid + res.status */
}
```

- 校准期间**不要**运行正常的 FOC 外环；`va,vb` 就是 PWM 的电压指令。
- 模块不检查母线/过流/过温，硬件保护仍由调用方负责。

## 参数与适用范围（阶段八/九结论）

| 电机 | Rs | L0 | Ld/Lq | 主轴 | 备注 |
|---|---|---|---|---|---|
| 4219 | <=0.2% | 0.53% | — | 抑制 | f_r=2 Hz |
| IPMSM_03 | 1.2% | 0.60% | 0.93/1.11% | 0.1° | f_r=fc/10 |
| SPMSM_01 | **拒绝** | 1.72% | — | 0 | 低阻高漂移 |

- **f_r = clamp(fc/10, 2, 15)**，fc = Rs_est/(2*pi*L_est)。阶段九显示 fc/3 会引入约 14% 交叉耦合偏差。
- **s_min = 0.20**：低凸极机（含 4219 的 6.5%）在自由转子下主轴角误差可达 12.8°，不能输出。
- **t_max >= 3/f_r + 2*t_settle + 2*t_l**，否则会 TIMEOUT。
- 0.1 A 时 ADC 只有约 2.5 LSB；必须零校 + 锁相平均。若噪声 >1 mA 或 i_lsb 取错 2 倍，先修硬件/换算。

## 与 MATLAB 版本的差异

| 项 | MATLAB | C |
|---|---|---|
| 窗口 | Hann | 矩形 + 整数周期（相位泄漏更小，实现更简单） |
| 电压相量 | 实测 Vabc | 指令 vab（已知），无 ADC 电压通道 |
| 条件数 | `cond()` | 消元主元比（proxy），阈值需按实测微调 |
| 双频 | 750/1000 一致性 | 同 |
| 残余 | lock-in 残差 | rms^2 - 2|I|^2 |

## 台架验证

在仓库根目录执行：

```bash
gcc -std=c99 -O2 -o /tmp/test_xmotor_calib \
    xdr-s/MOTOR_DRIVE/motor/tests/test_xmotor_calib.c \
    xdr-s/MOTOR_DRIVE/motor/calibration/xmotor_calib.c -lm
/tmp/test_xmotor_calib
```

预期：

- IPMSM 30°：Rs≈1.0、L0≈4.0 mH、Ld≈2.0 mH、Lq≈6.0 mH、S≈1.0、axis≈30°、status=OK。
- SPMSM：L0≈0.12 mH，saliency/axis 无效；Rs 在无机械扰动的台架里应通过。

> C 台架已通过 GCC C99 严格编译及数值断言。它覆盖量化电流的理想静止电机；真机应另验收死区、换流和机械扰动。

## 未移植

- `select_R_operating_point.m` / `select_calibration_frequency.m`（频率与工作点选择）仍在
  MATLAB 中；C 侧通过 `f_r/f_l/rs_est/l_est` 配置注入。若需要在线自动选频，下一步再移植。
- 死区/导通压降补偿：C 侧使用指令电压，不含补偿。实测死区后需在
  `xmc_get_voltage()` 输出前加 `sign(i)*Vdead` 与 `R_loop*i` 补偿。
- 开关级模型、平均逆变器模型未接入。
