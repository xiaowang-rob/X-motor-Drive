"""校准依赖编排（RL → OBS → PSIF → 控制器）、机械扫频/低速补偿与运动控制 Mixin。"""

import math
import struct
from time import monotonic

from app.ripple import map_values
from app.ripple_trial import RippleTrial
from app.services import payload_codec as codec
from protocol import CmdId, FbId, PARAMETERS, Pidx, eEncList, eMotorState


class CalibrationMotionMixin:
    """负责配置页校准编排、机械扫频/低速补偿试验，以及控制页运动使能与目标下发。"""

    # ---------- 低速补偿试验与机械扫频 ----------
    def _clear_trial(self):
        self._trial = None
        self._map_timer.stop()

    def _map_timeout(self):
        self._clear_trial()
        self.serial.request_close("补偿回读超时，后续测试已取消，请重连核对 RAM")

    def _trial_model(self):
        return tuple(self.config_page.get_parameter(key) for key in (
            Pidx.PARAM_MOTOR_POLEPAIRS, Pidx.PARAM_MOTOR_KE,
            Pidx.PARAM_MOTOR_J, Pidx.PARAM_MOTOR_B))

    def _trial_reply(self, payload):
        self._map_timer.stop()
        trial = self._trial
        try:
            if self.mechanical.error or trial.model != self._trial_model():
                raise ValueError("设备状态或电机参数已变化")
            trial.acknowledge(payload)
            self._start_sweep(trial.current, low_speed=True, ripple_run="trial")
        except (ValueError, TypeError) as error:
            self._abort_sweep(str(error))

    def _trial_result(self):
        trial = self._trial
        if trial.model != self._trial_model():
            raise ValueError("电机参数已变化")
        packet = trial.collect(self.mechanical.frames, self.mechanical.dt)
        a, b = trial.reports[-1]
        self._event(f"补偿辨识第 {trial.stage+1} 轮，5、10 rad/s 波动率 {a[2]/5:.2%}、{b[2]/10:.2%}")
        if packet is None:
            self._clear_trial()
            if not trial.passed():
                self._event("补偿复验未通过，试验表关闭，未改补偿参数")
                return
            values = map_values(trial.terms)
            self._event(f"补偿复验通过，正在写入 RAM（默认关闭）{trial.terms}")
            self._start_write([(PARAMETERS[k], v) for k, v in values.items()])
            return
        if not self._send_payload(CmdId.CMD_SPEED_RIPPLE, packet, "装载关闭状态的试验表"):
            raise ValueError("试验表发送失败")
        self._map_timer.start(1500)

    def _abort_sweep(self, reason):
        self._clear_trial()
        self._sweep_timer.stop()
        self._sweep_fit = False
        self.mechanical.invalidate(reason)
        if not self._sweep_waiting:
            self._send_empty(CmdId.CMD_DISABLE, "中止主动辨识")
        self._wave_map = {}
        self._set_subscription()
        self._event(reason + "，请确认电机已释放。")

    def _start_sweep(self, current, *, low_speed=False, ripple_run=None):
        if isinstance(getattr(self, "_trial", None), RippleTrial) and ripple_run != "trial":
            raise ValueError("低速补偿辨识正在进行")
        if ripple_run and (self._speed_test or self._pending_params or
                           getattr(self.control_page, "_ripple_request", None)):
            raise ValueError("请等待参数、速度测试或补偿操作完成")
        if not self._timed_stream or self._stream_channels or self._stream_pending is not None or self._wave_map:
            raise ValueError("请先暂停波形并确认 USB 定时采样可用。")
        if self._reads or self._write_steps or self._sweep_timer.isActive():
            raise ValueError("请等待当前操作完成。")
        kt = self.config_page.get_parameter(Pidx.PARAM_MOTOR_KE)
        self._verify_low_speed = low_speed
        self._sweep_request = codec.pack_mechanical_sweep(kt, current, low_speed=low_speed, ripple_run=ripple_run)
        if ripple_run == "baseline":
            model = self._trial_model()
            if not (model[0] > 0 and model[1] > 0 and model[2] > 0 and model[3] >= 0):
                raise ValueError("请先完成机械辨识并回读参数")
            self._trial = RippleTrial(current, model)
        self.mechanical.start(kt, low_speed=low_speed)
        self._sweep_waiting = True
        self._sweep_fit = False
        self._mechanical_rx = monotonic()
        self._wave_map = dict(enumerate(self.mechanical.channels))
        self._sweep_timer.start(1500)
        self._set_subscription()
        if self._stream_pending is None:
            self._abort_sweep("未能订阅辨识波形")

    def _sweep_samples(self, frames):
        capture = self.mechanical
        now = monotonic()
        if capture.error or now - self._mechanical_rx > .25:
            self._abort_sweep(capture.error or "主动辨识波形超时")
            return
        if frames:
            self._mechanical_rx = now
        if not self._sweep_waiting or len(capture.frames) < 100:
            return
        try:
            if isinstance(getattr(self, "_trial", None), RippleTrial):
                if self._trial.model != self._trial_model():
                    raise ValueError("配置已变化，已取消补偿辨识")
            if (any(not (-1 <= v <= 1) for v, _, _ in capture.frames) or
                    capture.kt != self.config_page.get_parameter(Pidx.PARAM_MOTOR_KE)):
                raise ValueError("请先停机并核对 Kt")
            request = self._sweep_request
        except ValueError as error:
            self._abort_sweep(str(error))
            return
        capture.frames.clear()
        if not self._send_payload(CmdId.CMD_MECH_TUNNING, request, "主动机械辨识"):
            self._abort_sweep("启动辨识失败")
            return
        self._sweep_waiting = False
        self._sweep_timer.start(5500)
        self._event("控制器校准中，可用释放电机中止。")

    def _confirm_sweep(self):
        page = self.config_page
        kt = page.get_parameter(Pidx.PARAM_MOTOR_KE)
        if self._verify_low_speed:
            from app.mechanical import low_speed_report, order_fit, compensation_candidate
            if not self.mechanical.ready or self.mechanical.error:
                raise ValueError(self.mechanical.error or "低速验证采集未完成")
            if isinstance(getattr(self, "_trial", None), RippleTrial):
                self._trial_result()
                return
            report = low_speed_report(self.mechanical.frames, self.mechanical.dt)
            for target, mean, ripple, minimum, freq, order, ok in report:
                if order:
                    self._event(f"{target} rad/s 速度波动主频 {freq} Hz，约每转 {order:.1f} 次")
                self._event(f"低速验证 {target} rad/s · 均值 {mean:.2f} · 标准差 {ripple:.2f} · "
                            f"最低百毫秒均速 {minimum:.2f} · {'通过' if ok else '未通过'}")
            try:
                terms = order_fit(self.mechanical.frames, self.mechanical.dt,
                                  page.get_parameter(Pidx.PARAM_MOTOR_POLEPAIRS), kt,
                                  page.get_parameter(Pidx.PARAM_MOTOR_J),
                                  page.get_parameter(Pidx.PARAM_MOTOR_B), orders="auto")
                for term in terms:
                    self._event(f"{term.target} rad/s · {term.order} 阶等效扰动电流 · "
                                f"cos {term.cosine*1000:.1f} / sin {term.sine*1000:.1f} mA · "
                                f"前后半段差 {term.spread*1000:.1f} mA")
                candidate = compensation_candidate(terms)
                self._event(f"补偿候选（阶次、cos mA、sin mA）{candidate}，未装载")
            except ValueError as error:
                self._event(f"未生成补偿候选：{error}")
            self._event("低速验证" + ("通过" if all(r[-1] for r in report) else "未通过") + "，详见日志，参数未修改。")
            return
        from app.services import device_service as _ds
        fit = self.mechanical.fit(kt)
        box = _ds.MessageBox(
            "机械参数辨识",
            f"转子侧 J = {fit.j:.6g} kg·m²\nB = {fit.b:.6g} N·m·s/rad\n"
            f"Kt = {kt:.6g} N·m/A，残差 {fit.residual:.1%}，跨轮误差 {fit.prediction_error:.1%}\n"
            f"Id 有效值 {fit.id_rms:.3f} A，峰值 {fit.id_peak:.3f} A，10 ms 均值峰值 {fit.id_filtered_peak:.3f} A\n"
            + ("Id 原始纹波偏高，请核对反馈。\n" if fit.id_rms > .1 or fit.id_peak > .5 else "") +
            "确认后将 J、B 和两环 PI 一起应用到设备 RAM。若设备已开启速度调度，将采用低速抗扰整定，保留高速比例和速度区间。关闭调度后如需恢复固定增益整定，请重新校准。",
            self.window,
        )
        box.yesButton.setText("整定并应用")
        box.cancelButton.setText("取消")
        if box.exec_():
            if not self.mechanical.ready or page.get_parameter(Pidx.PARAM_MOTOR_KE) != kt:
                raise ValueError("采集已失效，请重新校准。")
            data = codec.pack_calibration(CmdId.CMD_PID_TUNNING,
                                          dict(scope=2, kt=kt, j=fit.j, b=fit.b))
            self._send_payload(CmdId.CMD_PID_TUNNING, data, "控制器校准")

    def check_anticog_ready(self):
        if not self._connected or not self.serial.is_usb or not self._timed_stream:
            raise ValueError("整圈补偿需要已连接的 USB 和定时采样固件")
        if (self._trial or self._speed_test or self._sweep_timer.isActive() or self._psif_timer.isActive()
                or self._reads or self._write_steps or self._pending_params or self._flash_process
                or self._position_limit_target is not None or self._stream_channels
                or self._stream_pending is not None or self._wave_map
                or getattr(self.control_page, "_ripple_request", None)):
            raise ValueError("请先暂停波形，等待参数和校准操作完成")

    # ---------- 配置页动作与校准编排 ----------
    def _handle_config_action(self, action, payload):
        if action == "anticog":
            from app.anticog_dialog import AnticogDialog
            try:
                self.check_anticog_ready()
            except ValueError as error:
                self._event(str(error))
                return
            dialog = AnticogDialog(self, payload.get("current", ""))
            dialog.exec_()
            dialog.deleteLater()
            return
        if action == "load_config":
            self._load_config(self.config_page.config_file.currentText())
        elif action == "save_config_as":
            self._save_config_as()
        elif action == "delete_config":
            self._delete_config()
        elif action == "capture_position_limit":
            self._capture_position_limit(payload.get("id"))
        elif action == "read_parameters":
            self._read_all_parameters()
        elif action == "write_parameters":
            self._write_all_parameters()
        elif action == "save_to_device":
            self._send_empty(CmdId.CMD_PARAM_SAVE, "保存参数")
        elif action == "restore_defaults":
            self._reload_all_parameters()
        elif action == "calibrate":
            command = payload.get("command")
            if command in ("psif_start", "psif_status", "psif_stop"):
                if command == "psif_stop":
                    self._cal_queue.clear()
                    self._psif_action(command)
                    return
                if command == "psif_start" and self._connected and self.serial.is_usb:
                    missing = [s for s in ("rl", "obs") if s not in self._cal_done]
                    if missing:
                        cur = self._cal_card_current()
                        if not (cur > 0.0):
                            self._event("本次尚未完成前置校准（RL / 观测器），请先填写校准电流（A）")
                            return
                        self._cal_queue = [(s, cur) for s in missing[1:]] + [("psif", cur)]
                        names = " → ".join({"rl": "RL", "obs": "观测器"}[s] for s in missing)
                        self._event(f"自动按依赖推进校准：{names} → PSIF")
                        self._run_cal_step(missing[0], cur)
                        return
                self._psif_action(command)
                return
            try:
                if command == CmdId.CMD_PID_TUNNING and not (self._connected and self.serial.is_usb):
                    self._host("控制器校准需要 USB 连接")
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 4:
                    self._start_sweep(payload["values"]["tune_current"], low_speed=True, ripple_run="baseline")
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 3:
                    self._start_sweep(payload["values"]["tune_current"], low_speed=True)
                    return
                if command == CmdId.CMD_PID_TUNNING and payload.get("values", {}).get("scope") == 2:
                    self._start_sweep(payload["values"]["tune_current"])
                    return
                if command == CmdId.CMD_OBS_TUNNING and self._connected and "rl" not in self._cal_done:
                    cur = float((payload.get("values") or {}).get("tune_current", 0.0))
                    if not (math.isfinite(cur) and cur > 0.0):
                        self._event("本次尚未完成 RL 校准，请先填写校准电流（A）")
                        return
                    self._cal_queue = [("obs", cur)]
                    self._event("本次尚未完成 RL 校准，自动先执行 RL → 观测器校准")
                    self._run_cal_step("rl", cur)
                    return
                if command == CmdId.CMD_RL_TUNNING:
                    self._cal_queue.clear()
                precise = command == "rl_precision"
                if precise:
                    if not self._connected or not self.serial.is_usb:
                        self._host("精确RL校准需要 USB 连接")
                        return
                    command = CmdId.CMD_RL_TUNNING
                data = codec.pack_calibration(command, payload.get("values") or {})
                if precise:
                    data = b"\xa2" + data  # Free-shaft RL. Reject the locked-rotor firmware.
                if command == CmdId.CMD_OBS_TUNNING and not self._fixed_scan:
                    # 0.3.8 及更早固件仍要求机械速度字段。
                    data += struct.pack("<f", 1.0)
            except (KeyError, TypeError, ValueError, OverflowError, struct.error) as error:
                self._host(f"校准输入无效：{error}")
                return
            self._send_payload(
                command, data,
                f"校准 {payload.get('scope')} / {payload.get('operation')}",
            )
        elif action == "calibration_invalid":
            self._host(f"校准输入无效：{payload.get('error')}")

    def _set_psif_running(self, running):
        if running:
            self._psif_timer.start()
        else:
            self._psif_timer.stop()
        self.config_page.motor_calibration.set_psif_running(running)

    def _cal_card_current(self):
        editor = self.config_page.motor_calibration.inputs.get("tune_current")
        if editor is None:
            return 0.0
        try:
            cur = float(editor.text().strip())
            return cur if math.isfinite(cur) and cur > 0.0 else 0.0
        except (ValueError, TypeError, AttributeError):
            return 0.0

    def _run_cal_step(self, step, current):
        if not self._connected:
            self._cal_queue.clear()
            return
        if step == "rl":
            data = codec.pack_calibration(CmdId.CMD_RL_TUNNING, {"tune_current": current})
            self._send_payload(CmdId.CMD_RL_TUNNING, data, "自动前置校准 / RL校准")
        elif step == "obs":
            data = codec.pack_calibration(CmdId.CMD_OBS_TUNNING, {"tune_current": current})
            if not self._fixed_scan:
                data += struct.pack("<f", 1.0)
            self._send_payload(CmdId.CMD_OBS_TUNNING, data, "自动接续校准 / 观测器校准")
        elif step == "psif":
            self._psif_action("psif_start")

    def _psif_action(self, action):
        if not self._connected or not self.serial.is_usb:
            self._host("ψf 校准需要通过 USB 连接 XDr-S")
            return
        if action == "psif_start" and self._psif_timer.isActive():
            return
        request = {
            "psif_start": b"\xb6\x06",
            "psif_status": b"\xb6\x00",
            "psif_stop": b"\xb6\x03",
        }[action]
        if action == "psif_stop":
            self._set_psif_running(False)
        if self._send_payload(CmdId.CMD_PSIF_TUNNING, request, "ψf 校准"):
            if action == "psif_start":
                self._psif_deadline = monotonic() + 0.35
                self._set_psif_running(True)

    def _poll_psif(self):
        if monotonic() >= self._psif_deadline:
            self._psif_action("psif_stop")
            self._event("ψf 状态超时，已请求停止")
        elif not self.serial.send(CmdId.CMD_PSIF_TUNNING, b"\xb6\x00"):
            self._psif_action("psif_stop")

    def _receive_psif(self, payload):
        ack, _, result, mode, state, stage, windows, reason, *values = struct.unpack(
            "<8B10f", payload
        )
        psi, request, speed, frames, missed, peak, vdc, id_fb, iq_fb, _ = values
        if ack != FbId.FB_EXECUTE:
            self._set_psif_running(False)
            self._event(f"ψf 请求被拒绝（校准状态 {result}）")
            return
        if mode:
            self._psif_deadline = monotonic() + 0.35
            self._host(
                f"ψf 第 {stage + 1} 档（最多 4 档），窗口 {windows}，"
                f"ωe {speed:.1f} rad/s，iq {iq_fb:.2f}/{request:.2f} A"
            )
            return
        self._set_psif_running(False)
        states = ("已释放", "候选", "配置无效", "保护停机", "反馈无效",
                  "测量超时", "拟合失败", "已中止", "扫速完成", "校准完成")
        reasons = ("", "相电流超限", "母线电压超限", "超速", "母线数据过期", "配对帧缺失")
        status = states[state] if state < len(states) else str(state)
        detail = reasons[reason] if reason < len(reasons) else str(reason)
        if state == 3 and reason == 3:
            detail += f"，第 {stage + 1} 档，已采集 {windows} 个窗口"
            if self._psif_trip_snapshot:
                detail += f"，触发时电角速度 {speed:.1f} rad/s，Iq 指令 {request:.2f} A，反馈 {iq_fb:.2f} A"
        if state == 9:
            self._cal_done.add("psif")
            detail = f"{psi * 1000:.4f} mWb（已应用到 RAM，核对后可保存）"
            self._read_parameter(Pidx.PARAM_MOTOR_PSIF)
            self._read_parameter(Pidx.PARAM_MOTOR_KE)
            detail += "，正在回读磁链和转矩常数 Kt"
        elif state == 1:
            detail = f"{psi:.6g} Wb（采集 {windows} 个窗口，未写入）"
        message = (
            f"ψf {status} {detail}，峰值 {peak:.2f} A，母线 {vdc:.2f} V，"
            f"id {id_fb:.2f} A，采样 {frames:.0f}，缺帧 {missed:.0f}"
        )
        self._event(message)

    # ---------- 控制页动作 ----------
    def _handle_control_action(self, action, payload):
        if self._speed_test:
            if action == "disable":
                self._finish_speed_test("测试已中止")
            return
        if action == "speed_test":
            self._start_speed_test(payload)
            return
        if action == "ripple":
            if not self.serial.is_usb or not self._send_payload(CmdId.CMD_SPEED_RIPPLE, payload, "低速补偿 RAM"):
                self.control_page.ripple_reply(b"")
            return
        if action == "send_target":
            channel = payload.get("channel")
            command, data = self._build_target_payload(
                channel, payload.get("value", 0.0)
            )
            if command is None:
                self._host(f"未知目标通道：{channel}")
            else:
                self._send_payload(
                    command, data, f"发送目标 {channel} = {payload.get('value')}"
                )
        elif action == "wave_start":
            channels = payload.get("channels", [])
            self._wave_map = {int(row): int(channel_id) for row, channel_id in channels}
            self._set_subscription()
        elif action == "wave_stop":
            self._wave_map = {}
            self._set_subscription()
        elif action == "disable":
            self._cal_queue.clear()
            self._send_empty(CmdId.CMD_DISABLE, "释放电机")
        elif action == "enable":
            self._send_enable_control()
        elif action == "set_zero":
            self._send_empty(CmdId.CMD_SET_ZERO_POS, "设置零点")

    def _build_target_payload(self, channel, value):
        mode = self.control_page.get_mode()
        value = float(value)
        if channel == "位置":
            if mode == eMotorState.MOTOR_MIT_MODE:
                return CmdId.CMD_MIT_CTRL, codec.pack_mit_ctrl(value)
            return CmdId.CMD_PID_POS_CTRL, codec.pack_single(value)
        if channel == "速度":
            return CmdId.CMD_PID_VEL_CTRL, codec.pack_single(value)
        if channel in ("电流", "力矩"):
            return CmdId.CMD_CUR_TAU_CTRL, codec.pack_current_torque(value)
        if channel in ("开环角度", "开环速度", "占空比"):
            if channel == "占空比":
                duty = value
                angle_or_velocity = self.control_page.openloop_control.value()
            else:
                duty = self.control_page.openloop_duty.value()
                angle_or_velocity = value
            return CmdId.CMD_OPENLOOP_CTRL, codec.pack_openloop_ctrl(
                duty, angle_or_velocity
            )
        return None, b""

    def _ctrl_config_payload(self, mode):
        """普通模式发送模式和子控制字节，MIT 另带刚度和阻尼。"""
        if mode == eMotorState.MOTOR_OPENLOOP:
            return codec.pack_ctrl_config(
                mode, self.control_page.openloop_kind.currentData()
            )
        if mode == eMotorState.MOTOR_CURRENT_MODE:
            return codec.pack_ctrl_config(
                mode, 1 if self.control_page.is_torque_mode() else 0
            )
        if mode == eMotorState.MOTOR_SPEED_MODE:
            return codec.pack_ctrl_config(mode, 0)
        if mode == eMotorState.MOTOR_POSITION_MODE:
            return codec.pack_ctrl_config(mode, 0)
        if mode == eMotorState.MOTOR_MIT_MODE:
            kp = self.config_page.get_parameter(Pidx.PARAM_MIT_KP)
            kd = self.config_page.get_parameter(Pidx.PARAM_MIT_KD)
            if kp < 0 or kd < 0:
                raise ValueError("刚度和阻尼必须非负")
            return codec.pack_ctrl_config_mit(kp, kd)
        return None

    def _send_enable_control(self):
        """使能：只发一次 CMD_CTRL_CONFIG 配置模式，不再补发目标值。"""
        mode = self.control_page.get_mode()
        try:
            pure_sensorless = (
                int(self.config_page.get_parameter(Pidx.PARAM_SENSORLESS)) != 0
                and int(self.config_page.get_parameter(Pidx.PARAM_ROTOR_ENC)) == eEncList.ENC_NONE
            )
        except (KeyError, ValueError, TypeError):
            pure_sensorless = False
        if pure_sensorless and mode in (
            eMotorState.MOTOR_POSITION_MODE,
            eMotorState.MOTOR_MIT_MODE,
        ):
            self._event("纯无感 HFI+SMO 模式仅支持速度模式或电流/力矩模式，请先切换控制模式")
            return
        try:
            payload = self._ctrl_config_payload(mode)
        except (KeyError, ValueError, TypeError, OverflowError, struct.error) as error:
            self._event(f"控制参数无效，未使能：{error}")
            return
        if payload is None:
            self._host("当前模式不支持使能，请选择控制模式")
            return
        self._send_payload(CmdId.CMD_CTRL_CONFIG, payload, "使能/配置控制模式")
