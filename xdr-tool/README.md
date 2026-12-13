# XDr 上位机

`start.py` 启动 UI；`app/services/device_service.py` 负责设备会话、参数和波形，串口与 USB 传输由 `app/services/serial_service.py` 统一调度。所有 payload 为小端二进制，由上下位机各自手工维护编解码。

## 启动

在 Windows 的仓库根目录运行：

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r xdr-tool/requirements.txt
.\.venv\Scripts\python.exe xdr-tool/start.py
```

使用 XDr-S USB 连接 PsifBench 实验固件后，在配置页电机校准区域选择「ψf 磁链诊断」。可先查询验证通信，再手动启动正转测量或停止。候选结果显示在界面和终端，固件不会自动写入磁链参数。

电流环带宽系数默认 0.5。在电机释放且已有有效 RL 带宽时，单独写入新系数会用现有 d/q 带宽和当前母线电压重算四个 PI 增益与电流滤波系数。写入后可核对回读，需要掉电保留时再保存参数。

## 协议生成与维护

```bash
# 在仓库根目录运行：生成命令枚举、参数/观测元数据和设备常量
python3 protocol/gen_protocol.py

# 确认生成文件与 YAML 元数据同步
python3 protocol/gen_protocol.py --check
```

输入文件：

- `protocol/cmd.yaml`：生成命令 ID、帧常量和反馈枚举；其中请求/回复的 payload 描述仅供查阅，不参与代码生成或布局校验。
- `protocol/fieldvaluetype.yaml`：生成固件的字段类型枚举和字节数查询。
- `protocol/parameter.yaml`、`protocol/obsdata.yaml`：参数、观测项、单位、默认值和选项。
- `protocol/devices.yaml`：USB VID/PID 等设备常量。

生成输出为 `xdr-tool/protocol/__init__.py`、`xdr-tool/protocol/devices.py`，以及 `xdr-s/MOTOR_DRIVE/protocol/` 下的 `cmd_list.h`、`fieldvaluetype.h`、`parameter_list.h`、`data_list.h`、`devices.h`。`cmd_list.h` 只含 `eCmdId`、`eUartFrame`、`eFeedBack` 等枚举。

payload 在以下位置手工维护，生成脚本不会覆盖：

- `xdr-s/MOTOR_DRIVE/app/payload.h`：现有 CMD 固定 payload 的装包/解包宏，直接维护字段偏移、缩放和长度；调用方负责接收长度校验。动态 payload 保留在业务 handler 中处理。
- `xdr-tool/app/services/payload_codec.py`：上位机编码和解码，直接维护字节格式、字段偏移、长度检查和数值范围。

修改 payload 时，按需同步两端实现。YAML 中已有的 payload 描述保留为参考，无须为了编解码修改 YAML 或运行生成脚本。

参数与观测 ID 按 YAML 字段顺序从 `0x01` 自动分配；已发布协议增项时应追加，避免重排引起 ID 变化。参数/观测项的值类型继续引用生成元数据，字节编码由手写代码负责。

## USB 设备识别

安装 USB 枚举依赖（在仓库根目录执行）：

```bash
python3 -m pip install -r xdr-tool/requirements.txt
```

运行环境还需提供 libusb 1.0 后端。Linux 通常由发行版的 `libusb-1.0` 软件包提供，并需通过 udev 规则授予当前用户设备访问权限；Windows 需安装可被 PyUSB 加载的 libusb 后端，并为 APP、BL 对应的 USB 设备分别绑定 WinUSB（可用 Zadig）。

设备列表每 2.5 秒扫描一次，显示 `(USB)XDr-S`、`(USB)XDr-S BL`、`(USB)XDr-P` 或 `(USB)XDr-P BL`。内部仍按 VID/PID 和总线地址定位选中的设备。ID 引用由 `protocol/devices.yaml` 生成的 `protocol/devices.py`，不再维护旧 PID 表。缺少 PyUSB 或 USB 后端时会在日志中报告扫描失败，串口和蓝牙扫描仍可继续。

选择 USB 后点击连接，将认领 Vendor 接口 0 / alt 0，通过 OUT `0x01`、IN `0x81` 进行 Bulk 收发；不转换成串口、不嵌套 UART 帧。打开成功后沿用现有 `CMD_CONNECT`、心跳、参数和数据流处理。GUI 在收到 12 字节版本回复并校验编码和硬件版本范围后开放业务命令。握手上限 1.5 秒，发送线程每 200 ms 独立发心跳，800 ms 未收到有效心跳即判超时。示波流不能代替心跳。扫描、打开与释放在后台串行执行。XDr-S 固件从 USB 接收队列处理应用命令，实机联调结果见根 README 的验证基线。

USB 帧：`A5 5A | id:u8 | len:u16 LE | data | CRC16 LE`。`len` 只计算数据，范围 0..4095；CRC16/CCITT-FALSE（poly `0x1021`、init `0xFFFF`）覆盖头部和数据。支持半帧、连续多帧、CRC/非法长度重新同步和半帧空闲超时。同步接收每次请求 64 字节，按帧内长度和 CRC 拆帧。发送时将编码后的整帧交给 USB。收发异常及手动断开会停止线程、释放 USB 接口并清空待发送队列。

固件升级使用 TinyUSB DFU：设备进入 DFU/BL 模式后，在顶部状态栏点击固件栏选择固件文件，再点击“烧录”，上位机调用 `dfu-util -a 0 -D <固件>`（端口选中 BL 设备时追加 `-d VID:PID`），烧录过程输出写入日志页，状态栏日志终端显示最新操作结果。上位机需自行安装 dfu-util；状态栏同时显示固件版本（连接回包回填）与软件版本。

## 传输与业务

串口帧：`[head][id][len][payload][crc8(id,len,payload)][tail]`。最大 payload 为 128 字节。

- 参数单读：`CMD_PARAM_READ [id] -> [id][raw N]`；单写：`CMD_PARAM_WRITE [id][raw N]`。
- GUI 参数写入先预检，再依次写入、等待确认、回读并逐字节核对。全部通过后才发送应用请求。批量写入只提交界面可编辑项。失败时设备 RAM 可能已有部分修改，不提供自动回滚。请重新连接并读取设备参数后再决定如何处理。每步等待上限 1.5 秒。释放命令优先，取消尚在队列中的普通命令，保留示波订阅。已经交给驱动的命令不能撤回。
- 示波订阅：`CMD_DATA_STREAM_SET [count][id...]`，最多 3 路；`CMD_DATA_STREAM` 的值类型和顺序由订阅上下文决定。
- GUI 非空订阅默认在列表末尾追加单字节 0xA1。仅在设备明确回复 FB_FAILURE 后重试一次基础格式。超过 1 秒无确认时关闭连接，避免迟到确认与后续订阅混淆。CLI 保持基础格式。
- 扩展上报在原数据后追加两个小端 uint32，依次为本次订阅从 0 开始的发送尝试序号、MCU 调度毫秒数。计数器均按 32 位回绕。序号跳变不能区分设备排队失败和链路丢失。调度时刻不能用于精确测量 ADC 相位。USB 调度间隔 1 ms，扩展 UART 在 115200 8N1 下为 4 ms，基础格式保持原 1 ms。实际接收频率受设备和链路负载影响。悬停采样状态可查看有效帧率、缓冲溢出、解码异常和最新扩展信息。
- MIT：位置为 `i24/2^18`；速度、力矩的配置指数为正数 6/8，线上写入负指数。

## 无头调试闭环（debug_cli）

`debug_cli.py` 提供不依赖 Qt 的脚本化调试通道，供自动化/Agent 闭环使用：
常驻守护进程独占 USB Vendor 接口，每 200ms 发心跳保活（固件 1s 无心跳停
数据流），缓存回包与示波帧，掉线或复位后自动重连；CLI 在 Unix 下使用本地 socket（默认 `/tmp/xdr-debug-<uid>.sock`），在 Windows 下使用命名管道，传输 JSON。Windows 的 `--sock` 参数指定认证标记文件，默认位于用户临时目录，文件仅供本机使用，请勿分享。异常退出后若标记仍存在，可指定新的独立路径。

**与 GUI 互斥**：同一时刻只能有一个进程 claim 接口 0。用 debug_cli 前先
断开 GUI 连接；反之亦然。Unix 日志在 `/tmp/xdr-debug-daemon-<uid>.log`，Windows 日志在用户临时目录的 `xdr-debug-daemon.log`。

```bash
# 仓库根目录，使用 .venv 解释器（需 pyusb，见上文依赖）
.venv/bin/python xdr-tool/debug_cli.py scan                 # 枚举设备
.venv/bin/python xdr-tool/debug_cli.py status               # 自动拉起守护进程并连接
.venv/bin/python xdr-tool/debug_cli.py param get motor_rs   # 读参数（field 名/PARAM_* 名/id）
.venv/bin/python xdr-tool/debug_cli.py param get all
.venv/bin/python xdr-tool/debug_cli.py param set qclkp 0.5 --apply
.venv/bin/python xdr-tool/debug_cli.py ask vbus             # 单次观测
.venv/bin/python xdr-tool/debug_cli.py stream current_q current_d_ref duty \
    --seconds 2 --csv /tmp/wave.csv                         # 示波采集 1kHz 写 CSV
.venv/bin/python xdr-tool/debug_cli.py log                  # 最近非示波回包
.venv/bin/python xdr-tool/debug_cli.py stop                 # 断开并退出守护进程
```

驱动电机的命令（`ctrl`/`target`/`calib`/`zero`）与 GUI 语义一致：控制类
命令固件**成功时静默、失败才回包**，CLI 发送后不等待 ACK，用心跳状态核对
结果；`disable`、`param`、`ask`、`stream` 等观测类命令等待回包。守护进程
启动与观测不改变电机输出。`reset system` 后设备重枚举，守护进程自动重连。

离线回归（仿真固件应答，无需硬件与 Qt）：

```bash
python3 -B -m unittest discover -s xdr-tool -p test_debug_cli.py -v
```

## 测试

协议测试不依赖 Qt：

```bash
PYTHONPATH=xdr-tool python3 -B -m unittest discover -s xdr-tool -p test_protocol.py -v
python3 -B -m unittest discover -s protocol -p 'test_*.py' -v
python3 protocol/gen_protocol.py --check
```

安装 PyQt5、QFluentWidgets 和相关运行依赖后，可在离屏模式运行 UI 回归：

```bash
cd xdr-tool
QT_QPA_PLATFORM=offscreen python3 -B -m unittest test_ui -v
```

它需要 Python、PyQt5、QFluentWidgets 和 `cffi` 后端版本一致。
