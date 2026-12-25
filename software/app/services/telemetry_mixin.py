"""遥测流、心跳状态与速度阶跃测试 Mixin。"""

from time import monotonic

from app.speed_response import SpeedTest
from app.services import payload_codec as codec
from protocol import CmdId, Didx, FbId, OBSDATA, Pidx, eMotorState

STATUS_CHANNELS = (
    Didx.DATA_MOTOR_STATE,
    Didx.DATA_FAULT,
    Didx.DATA_VBUS,
    Didx.DATA_DRIVER_TEMP,
)

# 心跳位图中的非故障警告，可按固件协议扩展。
WARNING_FLAGS = {1: "电流满载", 2: "速度满载", 4: "位置限幅"}


class TelemetryMixin:
    """负责心跳解析、示波订阅、数据流消费及速度阶跃测试。"""

    def _handle_heartbeat(self, payload):
        """传输层独立检查心跳，界面只更新状态。"""
        status_values = codec.unpack_heartbeat(payload)
        if status_values[1] and self.mechanical.kt is not None:
            self.mechanical.invalidate("检测到设备故障，请重新采集。")
        state, fault = status_values[:2]
        self._speed_ready = monotonic() if state == eMotorState.MOTOR_SPEED_MODE and not fault else 0
        if self._speed_test and not self._speed_ready:
            self._finish_speed_test("设备故障或已退出速度模式")
        if state == eMotorState.MOTOR_IDLE and not getattr(self.serial, "_calibration_link", None):
            self.serial.release_on_close = False
        for channel_id, value in zip(STATUS_CHANNELS, status_values):
            self._update_observed(channel_id, value)
        self.status.set_motor_output(*status_values[5:8])
        flags = status_values[8] if len(status_values) > 8 else 0
        labels = [label for bit, label in WARNING_FLAGS.items() if flags & bit]
        self.status.update_status({"warnings": "/".join(labels) if labels else "—"})

    def _drain_stream(self):
        if self._stream_pending is not None:
            return
        frames, dropped = self.serial.take_stream_frames()
        now = monotonic()
        since, initial = self._rate_start
        if now - since >= 0.5:
            received, overruns, errors, seq, tick, gaps = self.serial.stream_stats()
            rate = (received - initial) / (now - since)
            self._rate_start = (now, received)
            self.control_page.set_stream_rate(rate)
            mode = "A2 双采样" if self._paired_stream else "A1 单采样" if self._timed_stream else "基础格式"
            self.control_page.stream_status.setToolTip(
                f"{mode} · 有效接收 {rate:.1f} 点/秒/通道\n"
                f"本次连接累计序号缺口 {gaps} 点（基础格式无法统计）\n"
                f"电脑缓存溢出 {overruns} 点，解码异常 {errors} 包\n"
                "横轴按接收点排列，缺点不占位"
                + (f"\n设备序号 {seq}，调度时刻 {tick} ms" if seq is not None else ""))
        if self._stream_channels == self.mechanical.channels and self.mechanical.kt is not None:
            self.mechanical.append(frames, dropped)
            if self._sweep_timer.isActive():
                self._sweep_samples(frames)
            return
        if self._sweep_timer.isActive() and self.mechanical.error:
            self._abort_sweep(self.mechanical.error)
            return
        if dropped:
            self.control_page.record_stream_loss(dropped)
            if self._speed_test:
                self._finish_speed_test("采样丢点，请检查连接后重测")
                return
        if not frames or not self._stream_channels:
            return
        if self.serial.is_usb and self._timed_stream and self.control_page.ripple_capture is not None:
            from app.ripple import CHANNELS
            if self._stream_channels == CHANNELS:
                self.control_page.ripple_capture.extend(frames)
        for channel, values in zip(self._stream_channels, zip(*frames)):
            self.control_page.add_wave_batch(self._rows_by_channel[channel], values)

        if self._speed_test:
            self._check_speed_test(len(frames))

    def _start_speed_test(self, targets):
        page = self.control_page
        now = monotonic()
        if not self._connected or page.get_mode() != eMotorState.MOTOR_SPEED_MODE or not (
                self._speed_ready and now - self._speed_ready < .6):
            page.speed_message("请连接设备，使能速度模式，等状态显示速度模式后再开始。")
            return
        if self._pending_params:
            page.speed_message("参数尚未确认，请先重新写入并应用。")
            return
        if self._write_steps or self._reads or self._stream_pending or self._flash_process:
            page.speed_message("请等待参数传输和波形订阅完成。")
            return
        try:
            limit = self.config_page.get_parameter(Pidx.PARAM_VELOCITY_LIMIT)
            test = SpeedTest(targets, limit, now)
        except (ValueError, KeyError, TypeError) as exc:
            page.speed_message(str(exc))
            return
        self.serial.release_on_close = True
        page._start_preset((Didx.DATA_VELOCITY_REF, Didx.DATA_VELOCITY, Didx.DATA_CURRENT))
        self._speed_test = test
        page.set_speed_testing(True, "正在检查速度反馈，收到波形后开始运行…")
        self._speed_timer.start()

    def _check_speed_test(self, count=0):
        test = self._speed_test
        if not test:
            return
        page = self.control_page
        now = monotonic()
        try:
            if now - self._speed_ready > .6 or page.get_mode() != eMotorState.MOTOR_SPEED_MODE:
                raise ValueError("速度模式状态失效")
            test.check(now)
            if not count:
                return
            canvas = page.wave_canvas
            target = test.advance(now, canvas._channel_view(0), canvas._channel_view(1),
                                  count, canvas.sample_interval_ms)
            if target is not None:
                if not self._send_payload(CmdId.CMD_PID_VEL_CTRL, codec.pack_single(target),
                                          f"速度测试 {target:g} rad/s"):
                    raise ValueError("速度指令发送失败")
                action = "等待起速稳定" if test.stage == 1 else "记录速度响应"
                page.speed_message(f"{test.stage}/2  {action} · {target:g} rad/s · 完成后自动释放")
            elif test.report:
                self._finish_speed_test(test.summary, test.report)
        except ValueError as exc:
            self._finish_speed_test(str(exc))

    def _finish_speed_test(self, reason, report=""):
        self._speed_test = None
        self._speed_timer.stop()
        self._speed_ready = 0
        if self._connected:
            sent = self._send_empty(CmdId.CMD_DISABLE, "结束速度测试")
            reason += " · 已发送释放指令" if sent else " · 释放发送失败，请立即检查电机"
        self.control_page._pause_all_waves()
        self.control_page.set_speed_testing(False, reason, report)
        self._host(reason)

    def _update_observed(self, channel_id, value):
        if channel_id == Didx.DATA_MOTOR_STATE:
            self.status.update_status({"state": self._option_text(channel_id, value)})
        elif channel_id == Didx.DATA_FAULT:
            fault = self._option_text(channel_id, value)
            if value and fault != self.status.error:
                self._terminal(f"电机故障：{fault}")
            self.status.update_status({"error": fault})
        elif channel_id == Didx.DATA_VBUS:
            self.status.update_status({"voltage": f"{float(value):.2f} V"})
        elif channel_id == Didx.DATA_DRIVER_TEMP:
            text = "无效" if value == 255 else f"{float(value):.1f} °C"
            self.status.update_status({"temperature": text})

    @staticmethod
    def _option_text(channel_id, value):
        meta = OBSDATA.get(channel_id)
        if meta and meta.options:
            for text, option_value in meta.options:
                if option_value == value:
                    return text
        return str(value)

    def _set_subscription(self):
        if self._trial and not self._sweep_timer.isActive() and self._wave_map:
            self._clear_trial()
            self._sweep_fit = False
            self._event("波形订阅已变化，已取消补偿辨识")
        if self._sweep_timer.isActive() and self._wave_map != dict(enumerate(self.mechanical.channels)):
            self._abort_sweep("波形订阅已变化")
            return
        desired = tuple(self._wave_map.items())
        if not self._connected or self._stream_pending is not None or desired == self._stream_active_layout:
            return
        channels = tuple(dict.fromkeys(channel for _, channel in desired))[:codec.MAX_STREAM_CHANNELS]
        request = codec.pack_stream_set(channels)
        if channels and self._timed_stream:
            request += codec.STREAM_PAIR if self._paired_stream else codec.STREAM_TIMED
        if not self._send_payload(CmdId.CMD_DATA_STREAM_SET, request,
                                  f"订阅示波数据流 {len(channels)} 通道"):
            return
        self._stream_pending = (desired, channels)
        self._stream_timer.stop()
        self._stream_reply_timer.start(1000)
        self.control_page.set_stream_status("等待设备确认")

    def _stream_subscription_timed_out(self):
        if self._speed_test:
            self._finish_speed_test("订阅超时")
        self.control_page.set_stream_status("订阅超时")
        # Without a transaction ID a late ACK cannot be safely reused.
        self.serial.request_close("示波订阅超时，请重新连接")

    def _finish_subscription(self, payload):
        if self._stream_pending is None:
            return
        self._stream_reply_timer.stop()
        layout, channels = self._stream_pending
        self._stream_pending = None
        if channels and self._timed_stream and payload == bytes([FbId.FB_FAILURE]):
            if self._paired_stream:
                self._paired_stream = False
                self._host("设备不支持双采样，回退到单采样示波")
            else:
                self._timed_stream = False
                self._host("扩展示波订阅被拒绝，尝试基础格式")
            self._stream_active_layout = None
            self._set_subscription()
            return
        if payload != bytes((FbId.FB_EXECUTE,)):
            self._clear_trial()
            self._sweep_fit = False
            self._event("设备拒绝示波订阅")
            self.mechanical.invalidate("设备拒绝订阅，请重新采集。")
            if self._speed_test:
                self._finish_speed_test("设备拒绝采样订阅")
            self.control_page.set_stream_status("订阅未生效")
            self._stream_active_layout = None
            self._stream_channels = []
            return
        self._stream_active_layout = layout
        self._stream_channels = channels
        self.mechanical.subscription(channels, self._timed_stream, self._paired_stream)
        self._rows_by_channel = {
            channel: [row for row, selected in layout if selected == channel]
            for channel in channels
        }
        if tuple(self._wave_map.items()) != layout:
            self._set_subscription()
        elif channels:
            interval = 0.5 if self._paired_stream else 1
            if self._timed_stream and not self.serial.is_usb:
                interval = 4
            self.control_page.wave_canvas.set_sample_interval(interval)
            self.control_page.set_stream_status("采样中")
            self._rate_start = (monotonic(), self.serial.stream_stats()[0])
            self._stream_timer.start()
        else:
            self.control_page.set_stream_status("已暂停")
            if self._sweep_fit:
                self._sweep_fit = False
                try:
                    self._confirm_sweep()
                except (ValueError, TypeError, ArithmeticError) as error:
                    self._clear_trial()
                    self._event(str(error))
