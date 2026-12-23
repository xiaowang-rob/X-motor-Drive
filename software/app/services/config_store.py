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

from protocol import PARAMETERS, Pidx, eEncList
from app.ripple import MAP_FIELDS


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
            # Positional presets predate the removal of protection slots 69/70.
            ordered = sorted((p for p in PARAMETERS.values() if p.id < 0x4D), key=lambda item: item.id)
            slot = next(i for i, p in enumerate(ordered) if p.id == 0x47)
            old_margin = params[slot] if len(params) > slot else None
            params = params[:slot] + params[slot+2:]
            params = {
                meta.id_name: value
                for meta, value in zip(ordered, params)
            }
            if old_margin is not None:
                params["PARAM_PRO_TOLERANCE"] = old_margin

        if not isinstance(params, dict):
            raise ValueError(f"配置文件格式错误：{path}")
        margin = params.pop("PARAM_PRO_TOLERANCE", None)
        params.pop("PARAM_PRO_TOLERANCE_TIME_MS", None)
        if margin is not None and "PARAM_MOTOR_RATED_CURRENT" in params:
            params.setdefault("PARAM_MOTOR_MAX_CURRENT",
                              float(params["PARAM_MOTOR_RATED_CURRENT"]) * (1 + min(1, max(0.01, float(margin)))))
        if not isinstance(raw, dict) or raw.get("current_pi_units") != "V":
            # Old duty gains cannot be converted without the calibration voltage.
            for key in ("PARAM_DCLKP", "PARAM_DCLKI", "PARAM_QCLKP", "PARAM_QCLKI"):
                if key in params:
                    params[key] = 0.0
        # Match the firmware's schema 6/7 migration. A previous motor's
        # calibration must not fill missing fields of a SinCos preset.
        if int(str(params.get("PARAM_ROTOR_ENC", 0)).strip()) == eEncList.ENC_SINCOS:
            for key in (Pidx.PARAM_SINCOS_CROSS, Pidx.PARAM_SINCOS_RATIO):
                field = PARAMETERS[key]
                params.setdefault(field.id_name, field.default)
        if "PARAM_MOTOR_RS" in params or "PARAM_MOTOR_POLEPAIRS" in params:
            for key in ("PARAM_MOTOR_RU", "PARAM_MOTOR_RV", "PARAM_MOTOR_RW"):
                params.setdefault(key, 0.)
            params.setdefault("PARAM_PHASE_R_ENABLE", False)
        if "PARAM_MOTOR_RS" in params or "PARAM_MOTOR_POLEPAIRS" in params:
            for key in ("ENABLE","RATIO","FULL_SPEED","EXIT_SPEED"):
                field=PARAMETERS[getattr(Pidx,"PARAM_BOOST_"+key)]
                params.setdefault(field.id_name,field.default)
            for key in MAP_FIELDS:
                field = PARAMETERS[key]
                params.setdefault(field.id_name, field.default)
            for key in ("ENABLE", "START", "END", "RATIO"):
                field = PARAMETERS[getattr(Pidx, "PARAM_VSCHED_" + key)]
                params.setdefault(field.id_name, field.default)
        if any(key.startswith("PARAM_FW") for key in params):
            params.setdefault("PARAM_FW_ENABLE", False)
        return params

    def save(self, name, values):
        path = self.path(name)
        data = json.dumps({"current_pi_units": "V", "params": dict(values)}, indent=4, ensure_ascii=False, allow_nan=False)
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
