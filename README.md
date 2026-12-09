# X-motor-Drive

XDr-S 电机驱动器工程，包含 STM32G474 固件、Python 上位机、共享协议和 MATLAB/Simulink 配套仿真。

## 工程入口

| 模块 | 入口 | 说明 |
|---|---|---|
| 固件 | [固件协作与构建规则](xdr-s/AGENTS.md) · [CubeMX 工程](xdr-s/XDr-S.ioc) | CMake 将板级支持、电机控制、服务和应用链接为 `XDr-S.elf` |
| 上位机 | [上位机说明](xdr-tool/README.md) | 从仓库根目录运行 `python xdr-tool/start.py` |
| 协议 | [YAML 与生成器](protocol/) · [USB Vendor Bulk 和 DFU](xdr-s/BSP/usb/README.md) | 共享元数据由生成器维护，payload 编解码在两端维护 |
| 配套仿真 | `motor-sim/XMotor-Sim/README.md` | PMSM、逆变器与采样、参数辨识和编码器标定实验，独立于固件构建 |
| 第三方库 | [TinyUSB](third_party/tinyusb/) | 固件 BSP 直接通过 CMake 引用 |

构建、回归和实板步骤见[工程验证](#工程验证)。配套仿真目录 `motor-sim/` 需单独取得，当前工作副本未包含该目录。

## Obsidian 项目知识

Vault 项目目录为 `Engineering-Knowledge/03_Projects/FOC驱动器-XDr/`。按以下文件名在 Obsidian 中定位。

| 页面 | 对照当前工程 |
|---|---|
| FOC驱动器项目主页.md | 提供项目目标、硬件选型与版本规划。页中的固件框架和上位机 MVP 待办早于当前仓库中的固件与上位机实现。SMO/HFI 源码目前保存在[参考目录](xdr-s/MOTOR_DRIVE/motor/sensor/observer/reference/README.md)，未加入现行构建 |
| 通信协议设计.md | 提供 CAN、USART 和 USB 的设计背景。当前 USB 帧、端点和升级行为以[固件 USB 文档](xdr-s/BSP/usb/README.md)和两端实现为准 |
| 上位机设计.md | 提供功能和交互设计。现行上位机使用 PyQt5，运行和测试入口见[上位机说明](xdr-tool/README.md) |
| FOC驱动器-测试记录.md | 提供板卡测试记录和模板。仓库的主机及固件基线见下文，实板结果须以具体板卡和固件的实测记录确认 |


## 当前进度

[工程进度与待优化项](PROGRESS.md)记录当前实现、实机验证结果和后续验收。

## 工程验证

现行固件构建目录为 `xdr-s/`，上位机目录为 `xdr-tool/`。以下历史结果记录于 2026-12-01。

### 固件构建

需要 CMake 3.22+、Ninja 和 Arm GNU 工具链。在仓库根目录运行：

```bash
(cd xdr-s && cmake --preset Debug && cmake --build --preset Debug)
(cd xdr-s && cmake --preset Release && cmake --build --preset Release)
```

产物位于 `xdr-s/build/Debug/XDr-S.elf` 和 `xdr-s/build/Release/XDr-S.elf`。

### 主机回归

需要 Python 3、PyYAML 和主机 GCC。由仓库根目录依次运行：

```bash
python3 -B protocol/gen_protocol.py --check
python3 -B -m unittest discover -s protocol -p 'test_*.py'
python3 -B -m unittest discover -s xdr-s/MOTOR_DRIVE/services/tests
PYTHONPATH=xdr-tool python3 -B -m unittest discover -s xdr-tool -p test_protocol.py
PYTHONPATH=xdr-tool python3 -B -m unittest discover -s xdr-tool -p test_usb_transport.py
```

USB 服务测试启用了 AddressSanitizer 和 UBSan。若运行环境限制 LeakSanitizer，
可在服务测试命令前加 `LSAN_OPTIONS=detect_leaks=0`。

电机控制主机回归使用 LIBM 后端。固件构建和此回归均需要仓库根目录下的 `Firmwaresim/xmotor_calib.c` 及配套头文件。当前工作副本缺少该目录，需补齐依赖后执行。在 Bash 中由仓库根目录运行：

```bash
(
    cd xdr-s || exit 1
    motor_test_dir=$(mktemp -d) || exit 1
    trap 'rm -rf -- "$motor_test_dir"' EXIT
    gcc -std=c11 -Wall -Wextra -Werror -DMATH_BACKEND=MATH_BACKEND_LIBM \
        -I BSP/math -I BSP/mcu -I MOTOR_DRIVE/abs -I MOTOR_DRIVE/protocol \
        -I MOTOR_DRIVE/motor -I MOTOR_DRIVE/utils -I ../Firmwaresim MOTOR_DRIVE/motor/tests/test_motor.c \
        MOTOR_DRIVE/motor/mc_motor.c MOTOR_DRIVE/motor/{calibration,command,common,control,core,sensor}/*.c \
        MOTOR_DRIVE/utils/tune_common.c ../Firmwaresim/xmotor_calib.c \
        -lm -o "$motor_test_dir/test_motor" &&
    "$motor_test_dir/test_motor"
)
```

### 真机通信验收

使用本次构建的固件和同一工作树的上位机。保持电机输出禁用，通过 USB 连接，
依次确认枚举与连接、持续心跳、参数单读、观测订阅及断开重连。记录固件构建预设、
板卡版本和实际结果。

### 2026-12-01 基线结果

- Debug 和 Release 均成功生成 ELF。链接器报告 Flash 占用分别为 99,336 B 和 41,824 B。
- 协议生成同步检查和 7 项生成器测试通过。上位机协议 8 项、USB 传输 11 项通过。
- 电机控制主机回归通过。存储和 USB 服务测试通过，存储覆盖追加、重载、旧对齐填充、
  写入失败和恢复默认值。整区擦除期间掉电恢复、任意数据末尾的 `0xFF` 与擦除态区分仍待处理。
- 上位机全量离屏回归共 59 项，49 项通过。其余 10 项集中在 UI，涉及旧枚举和升级页
  接口、波形通道索引及订阅、参数默认值和显示单位。
- 当前执行环境未暴露 USB 设备，真机通信验收待完成。

## xfoc 库化计划（历史记录）

### 旧版目标与当时状态

目标是让不同板卡复用同一套电机控制代码：优先将 `firmware/xfoc` 整理为**平台可注入的源码库**，之后再按需要拆分组件或发布预编译 `.a`。

旧版 `firmware/xfoc/CMakeLists.txt` 已通过 `add_library(xfoc STATIC ...)` 构建静态库，板级工程通过 `add_subdirectory(...)` 和 `target_link_libraries(...)` 使用它，无需重新实现静态库构建机制。

目前库内同时包含控制算法、设备抽象、参数与保护等服务、协议处理和应用启动，更接近电机控制固件框架，而非纯算法库。库化的重点是明确平台边界、公开接口和依赖契约，而不是仅生成一个 `.a` 文件。

以下内容为待实施计划，不代表已经完成。

### 当时需要解决的问题

- **板级耦合**：`ctl/core.c` 直接使用 `g_sense`、`g_gate`，`ctl/obs.c` 使用 `g_enc` 并调用 `bsp_enc_init()`；`cmd_process.c` 还直接依赖板级复位、时间与通信接口。换板时需要提供同名全局变量和 BSP 函数。
- **公开头依赖泄露**：`ctl/control.h`、`ctl/tune_alg.h`、`utils/filter.h` 通过 `bsp_math.h` 依赖 CMSIS-DSP；`filter.h` 的公开结构还直接包含 CMSIS-DSP 类型。目前仅向库内部注入 include 路径，不能完整表达消费者需要的公开依赖。
- **启动与宿主调度混合**：`xfoc_main.c` 的 `xfoc_start()` 在初始化后进入无限循环，不能作为正常返回的库初始化接口。
- **数学库依赖未由 target 完整表达**：DSP、标准数学库和 `xfoc` 分散加入最终程序的链接列表，存在静态库链接顺序问题。

### 第一阶段：整理为可复用源码库

#### 1. 明确 CMake 依赖

- [ ] 将 CMSIS-DSP 建模为独立的 imported target，配置对应平台的库文件、DSP/CMSIS include 路径及必要的编译定义。
- [ ] 让 `xfoc` 显式依赖数学库，而不是要求最终应用手工排列链接顺序。
- [ ] 当前公开头暴露 CMSIS-DSP 类型，因此数学依赖应使用 `PUBLIC`；未来消除公开类型依赖后，再评估改为 `PRIVATE`。
- [ ] 将实现侧 BSP/HAL 的编译需求通过平台接口 target 注入，不把板级实现绑定进算法库，也避免 target 循环依赖。
- [ ] 移除 CubeMX 链接列表中提前加入的重复数学库配置，统一依赖管理；注意 CubeMX 重新生成可能覆盖生成文件中的修改。

预期依赖关系：

```text
板级可执行文件
    └── xfoc
         └── CMSISDSP
              └── m
```

最终链接顺序应满足“引用者在前，提供符号的库在后”：

```text
消费者对象 → xfoc → CMSIS-DSP → m
```

`target_link_libraries` 负责传递链接依赖，不会将依赖库自动合并进 `libxfoc.a`。

#### 2. 明确公开 API

- [ ] 区分对外头文件与内部实现头文件，不再默认将全部内部头目录作为公开 API。
- [ ] 逐步形成稳定的 `include/xfoc/` 公开头目录。
- [ ] 将数学适配契约从板级 `bsp_math.h` 中分离；按需要隐藏滤波器实现结构，减少公开 API 对 CMSIS-DSP 的绑定。

建议逐步演进的目录布局：

```text
firmware/xfoc/
├── include/xfoc/   # 对外 API
├── ctl/            # 内部控制实现
├── abs/            # 设备抽象
├── srv/            # 服务
└── CMakeLists.txt
```

#### 3. 注入平台设备与回调

- [ ] 沿用现有 `abs` 层的 `ops + void *dev` 设计，通过初始化配置或上下文传入编码器、采样、PWM 等设备。
- [ ] 通过明确的平台契约提供时间、设备初始化等必要回调，逐步替代库内对 `bsp_cfg.h` 和板级 `g_*` 的直接访问。
- [ ] 板级仍可保留自己的设备全局变量，但由板级装配并传给库，而不是由库自行获取。
- [ ] 区分板级设备全局与库自身的运行状态，不将所有全局变量一概当作板级依赖处理。

#### 4. 分离初始化与宿主调度

- [ ] 让库初始化完成后返回，并报告初始化结果。
- [ ] 将无限循环留在板级 `main()` 或 RTOS 任务中。
- [ ] 定义清晰的周期执行入口，由宿主负责主循环、任务和中断调度。

本阶段完成后，换板应主要涉及平台适配与设备装配，不需要修改控制算法内部实现。

### 第二阶段：按需要拆分组件

先明确内部边界，再决定是否拆为多个 target，不要求第一阶段一次性重构全部服务。

- [ ] `xfoc_core`：控制算法与必要的设备抽象。
- [ ] `xfoc_services`：参数、保护、调度等服务。
- [ ] `xfoc_protocol`：通信与命令处理。
- [ ] 板级应用：启动、设备装配、复位及烧录相关行为。

协议处理、IAP、状态灯等应用功能可逐步移入可选组件或宿主，避免成为算法核心的强制依赖。

### 第三阶段：按需要发布预编译库

源码库是当前优先交付方式，可随宿主工具链和平台配置重新编译。发布预编译 `.a` 时，还需要：

- [ ] 配套版本的稳定公开头文件。
- [ ] 平台适配接口、外部符号契约及接入示例。
- [ ] CMSIS-DSP 等依赖及可供消费者使用的 CMake 包配置。
- [ ] 明确 CPU、FPU、浮点 ABI、结构布局与影响 ABI 的配置约束。

当前 `xdr_s` 的工具链配置为 `cortex-m4 / fpv4-sp-d16 / hard-float`，对应产物不能作为任意 MCU 通用的二进制库。startup、HAL/BSP 实现、链接脚本与调度仍由宿主提供。

### 验证与验收

- [ ] 使用独立消费者 target 验证公开头文件及依赖传播，不依赖应用私下补充 include 路径。
- [ ] 运行板级编译，确认 `xfoc`、CMSIS-DSP 和 `m` 的链接依赖可正常解析。
- [ ] 将重复中断定义等板级构建问题与库化问题分别处理，不通过屏蔽错误验证库化结果。
- [ ] 验证初始化能够返回，周期入口可由宿主调用。
- [ ] 后续以另一板卡或最小平台适配验证迁移边界；算法测试与硬件运行验证分别进行。
