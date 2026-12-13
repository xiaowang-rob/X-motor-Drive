"""本地参数配置存储。

目录约定：
  Software/config/config.json    QFluentWidgets 主题配置（不参与预设列表）
  Software/config/*.json         参数预设（default.json 为默认预设）
"""

import json
import os
import tempfile
from pathlib import PureWindowsPath
from pathlib import Path

from protocol import PARAMETERS


class ConfigStore:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.theme_file = "config.json"

    def names(self):
        return sorted(
            path.stem for path in self.directory.glob("*.json")
            if path.name != self.theme_file
        )

    def path(self, name):
        if (not name or name != name.strip() or name.endswith(".")
                or any(c in '<>:"/\\|?*' or ord(c) < 32 for c in name)
                or name.casefold() == "config" or PureWindowsPath(name).is_reserved()):
            raise ValueError("配置名称无效或已保留")
        path = self.directory / f"{name}.json"
        if path.resolve().parent != self.directory.resolve() or path.is_symlink():
            raise ValueError("配置路径无效")
        return path

    def load(self, name):
        path = self.path(name)
        if not path.exists():
            raise FileNotFoundError(path)
        raw = json.loads(path.read_text(encoding="utf-8"))
        params = raw.get("params", raw) if isinstance(raw, dict) else raw

        # 兼容旧版按参数索引保存的列表格式
        if isinstance(params, list):
            ordered = sorted(PARAMETERS.values(), key=lambda item: item.id)
            params = {
                meta.id_name: value
                for meta, value in zip(ordered, params)
            }

        if not isinstance(params, dict):
            raise ValueError(f"配置文件格式错误：{path}")
        return params

    def save(self, name, values):
        path = self.path(name)
        data = json.dumps({"params": dict(values)}, indent=4, ensure_ascii=False, allow_nan=False)
        tmp = tempfile.NamedTemporaryFile(dir=self.directory, delete=False, mode="w", encoding="utf-8")
        try:
            with tmp:
                tmp.write(data + "\n")
                tmp.flush()
                os.fsync(tmp.fileno())
            os.replace(tmp.name, path)
        finally:
            Path(tmp.name).unlink(missing_ok=True)
        return path

    def delete(self, name):
        if name.casefold() == "default":
            raise ValueError("default 配置受保护，不能删除")
        self.path(name).unlink(missing_ok=True)
