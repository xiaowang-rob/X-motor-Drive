# XDr-S 全栈架构说明（Firmware · Protocol · Host）

本文档面向后续代码阅读与二次开发，梳理 **STM32G474 固件**、**单一真源协议** 与 **PyQt5 上位机** 的模块边界、实时链路与核心状态机。

---

## 1. 端到端双向架构图

```mermaid
flowchart LR
    subgraph Host["上位机 software/ (PyQt5)"]
        UI["页面层<br/>control_page / config_page / status_bar"]
        DS["DeviceService 核心门面<br/>device_service.py"]
        M1["TelemetryMixin<br/>心跳 / 波形 / 速度测试"]
        M2["ParameterMixin<br/>参数事务 / JSON预设"]
        M3["CalibrationMotionMixin<br/>校准编排 / 扫频 / 运动控制"]
        CODEC["PayloadCodec + SerialService<br/>USB Bulk / UART"]
        UI <--> DS
        DS --- M1
        DS --- M2
        DS --- M3
        DS <--> CODEC
    end

    subgraph Proto["单一真源 protocol/"]
        YAML["parameter.yaml / obsdata.yaml / cmd.yaml<br/>gen_protocol.py --check"]
    end

    subgraph FW["固件 firmware/MOTOR_DRIVE/ (STM32G474)"]
        CMD["app_cmd.c<br/>命令解析与分发（主循环）"]
        MAIN["app_main.c<br/>初始化 / 主循环 / 20kHz ISR 桥接"]
        MOTOR["mc_motor.c<br/>20kHz motor_tick + 中频槽位"]
        CTRL["control/ & sensor/<br/>FOC / 速度位置环 / HFI+SMO / 编码器"]
        CAL["calibration/ & services/<br/>RL / 观测器 / PSIF / 保护与Flash"]
        CMD <--> MAIN
        MAIN <--> MOTOR
        MOTOR <--> CTRL
        MAIN <--> CAL
    end

    CODEC <-->|"USB / UART 帧"| CMD
    YAML -.->|"生成 C / Python 协议"| CODEC
    YAML -.->|"生成 C 协议头"| CMD
```

---

## 2. 固件分层与实时边界（`firmware/MOTOR_DRIVE/`）

| 层级 | 核心文件 | 唯一职责 | 运行上下文 |
|---|---|---|---|
| **应用入口** | `app/app_main.c` | 服务装配、TIM1 谷值采样/峰值控制调度、故障日志捕获、主循环（影子无感消费、SinCos 慢速采样、通信轮询） | 主循环 + TIM1 ISR |
| **协议分发** | `app/app_cmd.c` | USB/UART 命令解包、参数暂存/应用/保存、校准启停、示波订阅与心跳发送 | 主循环 |
| **核心控制** | `motor/mc_motor.c` | `motor_tick()` 20 kHz 快环（采样 → 双模 0 拍编码器体检 → FOC → PWM 预装载）与 2 kHz 中频槽（轨迹/位置/速度/波动补偿） | TIM1 峰值 ISR（硬预算 **25 µs**） |
| **观测器** | `motor/sensor/mc_sensor.c`<br/>`motor/sensor/observer/mc_sensorless.c` | 有感角度 PLL；纯无感 8 拍插零 HFI + 16 拍对称极性 + 转速自适应 SMO（电角速度上限 6000 rad/s） | ISR / 主循环影子队列 |
| **校准链** | `motor/calibration/mc_rl.c`<br/>`services/enc_manager.c`<br/>`services/psif_service.c` | 零编码器三相 RL + 静止 HFI $L_d/L_q$；SPI/SinCos/无感自检观测器校准；有感/纯无感 PSIF 磁链校准 | ISR 采样 + 主循环求解 |
| **底层保护** | `services/gate_drv.c`<br/>`services/parameters.c`<br/>`services/fault_log.c` | 过流/过压/欠压/过温硬件保护、Flash Schema 14 参数持久化、零 `snprintf` 故障现场记录 | ISR + 主循环 |

### 双模（有感 + 无感）0 拍热切链路
1. **正常有感运行**：编码器主控，HFI 注入保持静默（无啸叫），20 kHz ISR 将 `(iα, iβ, vα, vβ, θ_enc)` 写入 16 帧无锁环，由主循环 `drain_dual_sensorless_shadow()` 驱动后台 SMO 跟踪。
2. **拔线/故障瞬间（0 拍拦截）**：`motor_tick()` 在调用 `sensor_feedback()` **之前**检查：样本无效、SPI 超时（`> 2500 µs`）、单拍机械角跳变 `> 0.15 rad`、或 SMO 锁定下偏差 `> 45°` 连续 2 拍。命中即跳过 `sensor_feedback()`，当拍置 `failover = 1`（`DATA_SL_STAGE = 4`），高速直切 `theta_smo`、低速无缝拉起 HFI。
3. **停机恢复**：本次运行单向锁存无感防接触抖动；释放电机后 `sl_reset()` 清零 `failover`，编码器信号恢复后下次使能自动回到有感主控。

---

## 3. 上位机分层（`software/app/`）

| 模块 | 文件 | 职责 |
|---|---|---|
| **核心门面** | `services/device_service.py` | `DeviceService` 生命周期、端口发现与连接管理、协议帧总分发 (`_on_frame`)、DFU 烧录、底层发送与日志 |
| **遥测与波形** | `services/telemetry_mixin.py` | 心跳解包与状态栏更新、A1/A2 定时示波订阅与降级、数据流批量消费、自动速度阶跃测试 |
| **参数与预设** | `services/parameter_mixin.py` | 参数批量写入-回读核对-应用事务（含 MIT/保护阈值预检）、位置限位采集、本地 JSON 配置存取 |
| **校准与运动** | `services/calibration_motion_mixin.py` | 上位机依赖编排（**RL → 观测器 → PSIF** 自动推进与会话记忆 `_cal_done`）、机械扫频/低速补偿试验、控制模式使能与目标下发 |
| **编解码与传输** | `services/payload_codec.py`<br/>`services/serial_service.py` | 严格依据 `protocol/` 生成表打包解包；独立线程管理 USB Bulk / UART 收发与心跳超时 |
| **界面与工具** | `control_page.py` / `config_page.py` / `calibration_card.py` / `anticog_dialog.py` | 纯视图与用户交互，全部通过 `action_requested` 信号交由 `DeviceService` 执行，不直接碰串口 |

---

## 4. 校准依赖链（固件原子化 + 上位机编排）

```mermaid
flowchart LR
    RL["1. RL 校准<br/>三相 Rs + 双频 L0 + HFI Ld/Lq<br/>自动整定电流环 PI"] --> OBS["2. 观测器校准<br/>编码器零偏/正交 或 无感 HFI/极性自检<br/>双开自动顺次执行"]
    OBS --> PSIF["3. PSIF 校准<br/>有感 / 纯无感磁链辨识<br/>自动更新 ψf 与 Kt"]
    PSIF --> CTRL["4. 控制器校准<br/>J/B 机械辨识与速度环整定"]
```

- 固件各校准命令保持**原子独立**；上位机在 `DeviceService._cal_done` 中记录本次会话已完成的步骤，按需通过 `_cal_queue` 自动补齐前置步骤，且全部严格使用用户填写的校准电流。

---

## 5. 回归与验证入口

- **协议一致性**：`python protocol/gen_protocol.py --check`
- **上位机全量单测**：`python -m unittest discover -s software -p "test_*.py"`（当前 `172/172 OK`）
- **固件 Production 构建**：`cmake --build --preset Production`（在 `firmware/` 目录下）
