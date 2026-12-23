"""Whole-turn calibration on the active USB connection."""
import json
import math
from pathlib import Path

from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtWidgets import QApplication, QDialog, QFileDialog, QHBoxLayout, QVBoxLayout
from qfluentwidgets import (BodyLabel, CaptionLabel, LineEdit, MessageBox, PlainTextEdit,
                            PrimaryPushButton, PushButton, SubtitleLabel, isDarkTheme)

from app import anticog, anticog_runner, directional_runner, ripple
from app.services.calibration_link import CalibrationLink
from protocol import CmdId


class ProfileJob(QThread):
    progress = pyqtSignal(str)

    def __init__(self, service, action, path, current, parent):
        super().__init__(parent)
        self.link = CalibrationLink(service, self.progress.emit)
        self.action, self.path, self.current = action, path, current
        self.result = "未完成，请重新查询状态"
        self.error = None

    def run(self):
        link = self.link
        try:
            link.idle()
            serial = link.service._usb._device.serial_number
            if not serial or link.failed:
                raise RuntimeError("未能确认 USB 设备序列号")
            request = lambda data: link.request(CmdId.CMD_SPEED_RIPPLE, data)
            if self.action == "calibrate":
                profile = anticog_runner.calibrate(link, serial, self.current, Path(str(self.path)+".runs"))
                if link.failed:
                    raise RuntimeError("校准已中止")
                with self.path.open("x", encoding="utf8") as f:
                    json.dump(profile, f, indent=2, allow_nan=False)
                self.progress.emit("两档连续复验通过，已保存配置。需要使用时请加载。")
            elif self.action == "calibrate_pair":
                profile = directional_runner.calibrate(link, serial, self.current, Path(str(self.path) + ".runs"))
                if link.failed:
                    raise RuntimeError("校准已中止")
                with self.path.open("x", encoding="utf8") as f:
                    json.dump(profile, f, indent=2, allow_nan=False)
                self.progress.emit("正反向四阶复验通过，已保存双向表。需要使用时请点击加载。")
            elif self.action == "install":
                profile = json.loads(self.path.read_text(encoding="utf8"))
                anticog.install(request, profile, serial, anticog_runner.read_config(link))
            elif self.action == "directional":
                if anticog.status(request)[0]:
                    raise ValueError("请先清除整圈补偿")
                profile = json.loads(self.path.read_text(encoding="utf8"))
                ripple.install_directional(request, profile, serial, anticog_runner.read_config(link))
            elif self.action == "off_pair":
                _, terms = ripple.unpack(request(ripple.pack(0)))
                if len(terms)!=8 or ripple.unpack(request(ripple.pack(3)))!=(1,terms):
                    raise ValueError("未确认双向表关闭，请查询状态")
            elif self.action == "clear":
                anticog.clear(request)
            state, digest = anticog.status(request)
            text = ("关闭", "已暂存第一档", "已暂存两档", "已启用")[state]
            self.result = f"{serial} · 整圈{text}" + (f" · {digest}" if state else "")
            enabled, terms = ripple.unpack(request(ripple.pack(0)))
            self.result += " · 双向表" + (("已开启" if enabled==2 else "已关闭") if len(terms)==8 else "未装载")
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            if link.cancelled.is_set():
                self.error = "操作已中止，请确认电机已释放并重新查询"


class AnticogDialog(QDialog):
    def __init__(self, service, current):
        super().__init__(service.window)
        self.service = service
        self.job = None
        QApplication.instance().aboutToQuit.connect(self.shutdown)
        self.setWindowTitle("整圈补偿")
        self.setMinimumWidth(540)
        self.setStyleSheet("QDialog {background: %s;}" % ("#202020" if isDarkTheme() else "#f7f7f7"))
        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 22, 24, 20)
        layout.setSpacing(12)
        layout.addWidget(SubtitleLabel("整圈补偿  ·  正向 1～2 rad/s"))
        self.state = BodyLabel("正在查询设备状态…")
        layout.addWidget(self.state)
        hint = BodyLabel("使用设备当前速度 PI。请先完成机械辨识和速度环整定，关闭弱磁和补偿。"
                         "校准会连续正转，最多 24 轮，每轮约 4.25 秒。请固定外壳，保持轴端空载净空。")
        hint.setWordWrap(True)
        layout.addWidget(hint)
        row = QHBoxLayout()
        row.addWidget(BodyLabel("校准电流 (A)"))
        self.current = LineEdit()
        self.current.setText(str(current))
        self.current.setAccessibleName("整圈校准电流")
        self.current.setMaximumWidth(92)
        row.addWidget(self.current)
        row.addStretch()
        self.start = PrimaryPushButton("校准并另存为…")
        row.addWidget(self.start)
        layout.addLayout(row)
        self.log = PlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFixedHeight(142)
        self.log.setPlaceholderText("这里显示每轮进度、波动率和最低百毫秒均速")
        layout.addWidget(self.log)
        info = CaptionLabel("校准通过后保存到电脑。加载会启用 RAM 补偿，断开 USB 后仍生效。"
                            "复位或重新应用参数会清除补偿。更换电机前请先关闭。")
        info.setWordWrap(True)
        layout.addWidget(info)
        actions = QHBoxLayout()
        self.buttons = [self.start]
        for text, action in (("加载并启用…","install"), ("关闭并清除","clear"), ("查询状态","status")):
            button = PushButton(text)
            button.clicked.connect(lambda _, key=action: self.begin(key))
            actions.addWidget(button)
            self.buttons.append(button)
        actions.addStretch()
        self.stop = PushButton("关闭窗口")
        self.stop.clicked.connect(self.reject)
        actions.addWidget(self.stop)
        layout.addLayout(actions)
        pair = QHBoxLayout()
        pair.addWidget(CaptionLabel("双向四阶 · 4～5 rad/s · 替换 RAM 谐波表"))
        for text, action in (("自动校准双向表…", "calibrate_pair"), ("加载并启用双向表…", "directional"), ("关闭双向表", "off_pair")):
            button = PushButton(text)
            button.clicked.connect(lambda _, key=action: self.begin(key))
            pair.addWidget(button)
            self.buttons.append(button)
        layout.addLayout(pair)
        self.start.clicked.connect(lambda: self.begin("calibrate"))
        for button in self.buttons+[self.stop]:
            button.setAutoDefault(False)
        QTimer.singleShot(0, self.query)

    def query(self):
        if self.isVisible() and not self.job:
            self.begin("status")

    def begin(self, action):
        if self.job:
            return
        path, current = None, None
        try:
            if action in ("calibrate", "calibrate_pair"):
                try:
                    current = float(self.current.text())
                except ValueError:
                    current = 0
                if not math.isfinite(current) or not 0 < current <= 5:
                    raise ValueError("请输入大于 0 且不超过 5 A 的校准电流，不能超过额定电流")
                is_pair = action == "calibrate_pair"
                default_name = "directional.json" if is_pair else "anticog.json"
                name, _ = QFileDialog.getSaveFileName(self, "选择新的补偿文件", default_name, "JSON (*.json)")
                if not name:
                    return
                path = Path(name)
                if path.exists() or Path(str(path)+".runs").exists():
                    raise ValueError("文件或采集目录已存在，请换一个新文件名")
                title = "启动双向四阶校准？" if is_pair else "启动整圈校准？"
                detail = (f"电流上限 {current:g} A。将自动正反转 4、5 rad/s 共 12 轮，每轮约 4.25 秒。"
                          if is_pair else
                          f"电流上限 {current:g} A。将自动正转 1、2 rad/s，最多 24 轮。")
                confirm = MessageBox(title, detail + "请确认电机固定、轴端空载净空且可随时断电。", self)
                confirm.yesButton.setText("启动校准")
                if not confirm.exec_():
                    return
            elif action in ("install", "directional"):
                title = "加载并启用整圈补偿" if action=="install" else "加载并启用双向表"
                name, _ = QFileDialog.getOpenFileName(self, title, "", "JSON (*.json)")
                if not name:
                    return
                path = Path(name)
            self.service.check_anticog_ready()
            job = ProfileJob(self.service.serial, action, path, current, self)
            self.service.serial.begin_calibration(job.link)
        except (RuntimeError, ValueError) as exc:
            self.state.setText("操作未开始")
            self.log.appendPlainText(str(exc))
            return
        self.job = job
        self.state.setText({"calibrate":"正在校准","calibrate_pair":"正在校准双向表","install":"正在校验并加载","clear":"正在清除","status":"正在查询","directional":"正在核对双向表","off_pair":"正在关闭双向表"}[action])
        if path:
            self.log.appendPlainText(str(path))
        for w in self.buttons+[self.current]:
            w.setEnabled(False)
        is_cal = action in ("calibrate", "calibrate_pair")
        self.stop.setText("中止并释放" if is_cal else "请稍候")
        self.stop.setEnabled(is_cal)
        job.progress.connect(self.log.appendPlainText)
        job.finished.connect(self.complete)
        if is_cal:
            self.service.serial.release_on_close = True
        job.start()

    def complete(self):
        job = self.job
        self.service.serial.end_calibration(job.link)
        self.state.setText(job.result)
        if job.action in ("calibrate", "calibrate_pair") and not job.error:
            self.service.serial.release_on_close = False
        if job.error:
            self.log.appendPlainText(job.error)
        self.service._event("整圈补偿 · " + (job.error or job.result))
        self.job = None
        job.deleteLater()
        for w in self.buttons+[self.current,self.stop]:
            w.setEnabled(True)
        self.stop.setText("关闭窗口")

    def reject(self):
        if not self.job:
            super().reject()
        elif self.job.action in ("calibrate", "calibrate_pair") and not self.job.link.cancelled.is_set():
            self.job.link.cancel()
            self.service.serial.send(CmdId.CMD_DISABLE)
            self.stop.setEnabled(False)
            self.state.setText("正在中止，请确认电机释放")

    def shutdown(self):
        if self.job:
            self.job.link.cancel()
            self.job.wait()

    def closeEvent(self, event):
        if self.job:
            event.ignore()
            self.reject()
        else:
            super().closeEvent(event)
