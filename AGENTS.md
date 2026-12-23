# X-motor-Drive (XDr-S) 工程技术红线

- **目录布局（Xshared V1.0）**：`firmware/`（STM32G474 固件 + `firmware/third_party/` TinyUSB）、`software/`（Python 上位机 XDr-Tool 与无头 CLI）、`protocol/`（YAML 协议单一真相源）。`docs/`、`motor-sim/`、`.local/`（含暂停的 `xdr-studio`、旧构建缓存与实验运行产物）保持 gitignore，不入 Git。
- **公私严格隔离**：严禁向本仓库写入任何私有知识库路径、个人凭据或工作站内部交接文档。
- **验证命令**：
  - 协议同步：`python protocol/gen_protocol.py --check`
  - 上位机全量回归：`(cd software && ../.venv/Scripts/python.exe -m unittest discover -s . -p "test_*.py")`
  - 固件构建：`(cd firmware && cmake --preset Production && cmake --build --preset Production)`（另有 `Debug` / `Release`）
- **协作约定**：先看相关改动，保留已有工作；按改动范围验证，区分已验证与未验证项；重要阶段报告与可复算证据归入 `docs/验证记录/`，暂缓问题统一归入 `PROGRESS.md` 分类表。
- **权限边界**：提交、推送、破坏性操作及实机上电/电机启动须逐次人工确认。
