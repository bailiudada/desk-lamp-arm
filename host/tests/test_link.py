"""I2 调控接口的测试：哨兵同步、EVT 分流、越界拦截、status 解析、断线重连。

用一个假的 Transport 代替真实 socket，所以不连硬件也能跑。
"""
from __future__ import annotations

import unittest

from lamp_host.link.device_link import (ArmState, DeviceLink, Event,
                                        ReconnectingTcpTransport, SerialTransport, _kv)

STATUS_REPLY = [
    "---- 状态 ----",
    "arm=IDLE  pose_known=yes  mode=idle  alert_count=2",
    "action=-  step=0  busy=no  plays=7",
    "light: out=60/50  target=60/50  breathing=off  module=present",
    "net: STA 192.168.1.23",
    "cfg: L4=17.70cm  trim=(0.0, 0.0, 0.0, 0.0)  source=flash",
]


class FakeTransport:
    """按脚本回话的假传输。script 是「收到某条命令 -> 回哪些行」。"""

    def __init__(self, script: dict[str, list[str]] | None = None,
                 default: list[str] | None = None):
        self.script = script or {}
        self.default = default or []
        self.sent: list[str] = []
        self._pending: list[str] = []

    def send_line(self, line: str) -> None:
        self.sent.append(line)
        self._pending.extend(self.script.get(line, self.default))

    def read_line(self, timeout: float) -> str | None:
        return self._pending.pop(0) if self._pending else None

    def close(self) -> None:
        pass


class TestSentinels(unittest.TestCase):
    def test_ok_sentinel_returns_immediately(self):
        t = FakeTransport({"light 60 40": ["OK light"]})
        link = DeviceLink(t)
        link.light(60, 40)
        self.assertTrue(link.last_ok)
        self.assertEqual(t.sent, ["light 60 40"])

    def test_err_sentinel_marks_failure(self):
        # 注意 DeviceLink 会把参数格式化成一位小数，脚本键必须对得上
        t = FakeTransport({"pose 999.0 0.0 10.0 -40.0 1500": ["ERR pose"]})
        link = DeviceLink(t)
        link.pose(999, 0, 10, -40)
        self.assertFalse(link.last_ok)

    def test_evt_lines_are_split_out_not_returned_as_reply(self):
        t = FakeTransport({"status": ["EVT arm.done nod"] + STATUS_REPLY + ["OK status"]})
        link = DeviceLink(t)
        got: list[Event] = []
        link.subscribe(got.append)
        lines = link._cmd("status")
        self.assertNotIn("EVT arm.done nod", lines)
        self.assertEqual(got[0].name, "arm.done")
        self.assertEqual(got[0].args, ["nod"])

    def test_timeout_does_not_hang(self):
        t = FakeTransport(default=[])
        link = DeviceLink(t, cmd_timeout=0.2)
        lines = link._cmd("status")
        self.assertEqual(lines, [])          # 老固件没哨兵，超时后空返回，不抛
        self.assertFalse(link.last_ok)

    def test_ack_for_another_command_is_ignored(self):
        transport = FakeTransport({"light 60 40": ["OK status"]})
        link = DeviceLink(transport, cmd_timeout=0.02)
        link.light(60, 40)
        self.assertFalse(link.last_ok)

    def test_no_sentinel_keeps_failure(self):
        # 没有哨兵就不能当成功，半截应答也不行
        t = FakeTransport({"status": STATUS_REPLY})
        link = DeviceLink(t, cmd_timeout=0.2)
        link._cmd("status")
        self.assertFalse(link.last_ok)

    def test_foreign_sentinel_is_ignored(self):
        # 上一条命令的迟到哨兵不能被当作当前命令的确认
        t = FakeTransport({"status": ["OK light"] + STATUS_REPLY + ["OK status"]})
        link = DeviceLink(t, cmd_timeout=0.2)
        lines = link._cmd("status")
        self.assertTrue(link.last_ok)
        self.assertIn(STATUS_REPLY[1], lines)

    def test_poll_yields_while_command_holds_reply_lock(self):
        # 面板 poll 不能从正在等待应答的 _cmd 手里抢走同一路数据
        reply = ["EVT arm.done nod", "OK status"]
        t = FakeTransport({"status": reply})
        link = DeviceLink(t, cmd_timeout=0.2)
        t.send_line("status")
        with link._reply_lock:
            link.poll(0.01)
        self.assertEqual(t._pending, reply)


class TestSafety(unittest.TestCase):
    def test_out_of_range_pose_rejected_before_sending(self):
        t = FakeTransport()
        link = DeviceLink(t, bounds={"x": [5, 35], "y": [-25, 25],
                                     "z": [0, 30], "pitch": [-80, 20]})
        with self.assertRaises(ValueError):
            link.pose(99, 0, 10, -40)
        self.assertEqual(t.sent, [])         # 一条都不该发出去

    def test_unknown_mode_rejected(self):
        link = DeviceLink(FakeTransport())
        with self.assertRaises(ValueError):
            link.mode("fly")

    def test_unknown_event_rejected(self):
        link = DeviceLink(FakeTransport())
        with self.assertRaises(ValueError):
            link.event("explode")

    def test_light_clamped_not_rejected(self):
        t = FakeTransport()
        link = DeviceLink(t)
        link.light(999, -5)
        self.assertEqual(t.sent, ["light 100 0"])


class TestStatusParsing(unittest.TestCase):
    def test_all_fields_parsed(self):
        t = FakeTransport({"status": STATUS_REPLY + ["OK status"]})
        st = DeviceLink(t).status()
        self.assertIsInstance(st, ArmState)
        self.assertEqual(st.mode, "idle")
        self.assertEqual(st.arm, "IDLE")
        self.assertTrue(st.pose_known)
        self.assertEqual(st.alert_count, 2)
        self.assertFalse(st.busy)
        self.assertEqual(st.action, "")
        self.assertEqual((st.light_bri, st.light_cct), (60, 50))
        self.assertEqual(st.light_module, "present")
        self.assertIn("STA", st.net)
        self.assertAlmostEqual(st.l4, 17.70, places=2)

    def test_busy_and_action(self):
        t = FakeTransport({"status": [
            "arm=MOVING  pose_known=no  mode=manual  alert_count=0",
            "action=nod  step=3  busy=yes  plays=1",
            "OK status"]})
        st = DeviceLink(t).status()
        self.assertTrue(st.busy)
        self.assertEqual(st.action, "nod")
        self.assertFalse(st.pose_known)

    def test_garbage_lines_do_not_raise(self):
        t = FakeTransport({"status": ["乱码", "light: out=xx/yy", "OK status"]})
        st = DeviceLink(t).status()
        self.assertEqual(st.light_bri, 0)     # 解析不了就保持默认

    def test_kv_helper(self):
        self.assertEqual(_kv("arm=IDLE  mode=idle", "mode"), "idle")
        self.assertEqual(_kv("light: out=60/50", "out"), "60/50")
        self.assertEqual(_kv("nothing here", "x"), "")


class TestReconnect(unittest.TestCase):
    def test_construct_does_not_connect(self):
        # 端口给一个必然连不上的，构造也不该抛——上位机要能在设备上电前启动
        t = ReconnectingTcpTransport("127.0.0.1", 1, connect_timeout=0.2,
                                     backoff=[0.01])
        self.assertFalse(t.connected)

    def test_send_when_offline_raises_connection_error(self):
        t = ReconnectingTcpTransport("127.0.0.1", 1, connect_timeout=0.2,
                                     backoff=[0.01])
        with self.assertRaises(ConnectionError):
            t.send_line("status")

    def test_read_when_offline_returns_none_without_blocking(self):
        import time as _t
        t = ReconnectingTcpTransport("127.0.0.1", 1, connect_timeout=0.2,
                                     backoff=[0.01])
        t.send_line  # noqa: B018  仅确认属性存在
        start = _t.monotonic()
        self.assertIsNone(t.read_line(0.05))
        self.assertLess(_t.monotonic() - start, 1.0)

    def test_backoff_grows_and_caps(self):
        t = ReconnectingTcpTransport("127.0.0.1", 1, connect_timeout=0.1,
                                     backoff=[1, 2, 4])
        for _ in range(5):
            t._next_try = 0          # 跳过退避等待，模拟"时间到了再试"
            t._ensure()
        self.assertGreaterEqual(t._step, 3)   # 连续失败后进入封顶档位
        self.assertEqual(t._backoff[min(t._step, len(t._backoff) - 1)], 4)


class _FakeSerial:
    """模拟 pyserial 的串口：可注入 read 异常模拟 ESP32 断电/COM 口消失。"""

    def __init__(self, fail_read=None):
        self.port = None
        self.dtr = self.rts = True
        self.timeout = 0.03
        self.fail_read = fail_read
        self.opened = False
        self.written = []
        self.closed = False
        self.incoming = b""

    def open(self):
        if self.fail_read == "open":
            raise PermissionError("拒绝访问。")
        self.opened = True

    def write(self, data):
        if self.fail_read == "write":
            raise PermissionError("拒绝访问。")
        self.written.append(data)
        return len(data)

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, n):
        if self.fail_read == "read":
            raise PermissionError("GetOverlappedResult failed")
        out, self.incoming = self.incoming[:n], self.incoming[n:]
        return out

    def close(self):
        self.closed = True


class TestSerialReconnect(unittest.TestCase):
    def test_construct_does_not_open_port(self):
        from unittest.mock import patch
        with patch("serial.Serial") as cls:
            t = SerialTransport("COM_TEST")
            self.assertFalse(t.connected)
            cls.assert_not_called()

    def test_read_exception_drops_link_instead_of_raising(self):
        from unittest.mock import patch
        fake = _FakeSerial(fail_read="read")
        with patch("serial.Serial", return_value=fake):
            t = SerialTransport("COM_TEST")
            t._ensure()
            self.assertTrue(t.connected)
            # ESP32 断电时原先这里会抛 SerialException 把 runtime 整个带崩
            self.assertIsNone(t.read_line(0.05))
            self.assertFalse(t.connected)
            self.assertTrue(fake.closed)

    def test_reconnects_after_port_comes_back(self):
        from unittest.mock import patch
        instances = [_FakeSerial(), _FakeSerial(fail_read="open"), _FakeSerial()]

        def factory(*a, **kw):
            return instances.pop(0)

        with patch("serial.Serial", side_effect=factory):
            t = SerialTransport("COM_TEST", backoff=[0.01])
            self.assertTrue(t._ensure())
            t._drop()
            self.assertFalse(t._ensure())      # 第二次打开失败（设备还在重启）
            t._next_try = 0
            self.assertTrue(t._ensure())       # 第三次打开成功
            self.assertTrue(t.connected)

    def test_send_while_disconnected_raises_connection_error(self):
        from unittest.mock import patch
        fake = _FakeSerial(fail_read="open")
        with patch("serial.Serial", return_value=fake):
            t = SerialTransport("COM_TEST", backoff=[10])
            with self.assertRaises(ConnectionError):
                t.send_line("status")

    def test_device_link_poll_survives_read_failure(self):
        from unittest.mock import patch
        fake = _FakeSerial(fail_read="read")
        with patch("serial.Serial", return_value=fake):
            t = SerialTransport("COM_TEST")
            t._ensure()
            link = DeviceLink(t)
            link.poll(0.05)                    # 不许抛异常
            self.assertFalse(t.connected)

    def test_disconnect_during_command_read_returns_fast_and_fails(self):
        from unittest.mock import patch

        class ReadFail(_FakeSerial):
            def __init__(self):
                super().__init__()
                self.reads = 0

            def read(self, n):
                self.reads += 1
                if self.reads >= 1:
                    raise PermissionError("GetOverlappedResult failed")
                return b""

        fake = ReadFail()
        with patch("serial.Serial", return_value=fake):
            t = SerialTransport("COM_TEST")
            t._ensure()
            link = DeviceLink(t, cmd_timeout=5.0)
            import time as _t
            start = _t.monotonic()
            link.light(60, 40)
            self.assertLess(_t.monotonic() - start, 1.0)
            self.assertFalse(link.last_ok)
            self.assertFalse(t.connected)


class TestDeskFrame(unittest.TestCase):
    """桌面系 → 固件系的竖直偏移（见 docs/坐标系规范.md）。

    锁住一件事：上层永远只谈"离桌面多高"，减 h 的动作只在 DeviceLink.pose 里发生一次。
    """

    def test_default_no_offset_keeps_old_behaviour(self):
        # desk_height_cm 缺省为 0，老调用方的语义不变（测试用的都是固件系坐标）
        t = FakeTransport({"pose 20.0 0.0 9.0 -40.0 1500": ["OK pose"]})
        link = DeviceLink(t)
        link.pose(20, 0, 9, -40)
        self.assertTrue(link.last_ok)
        self.assertEqual(t.sent, ["pose 20.0 0.0 9.0 -40.0 1500"])

    def test_desk_z_is_shifted_by_height(self):
        # 桌面上一点（z=0）在固件系是 -h；上位机的这层换算不许漏
        t = FakeTransport({"pose 20.0 0.0 -12.0 -40.0 1500": ["OK pose"]})
        link = DeviceLink(t, desk_height_cm=12.0)
        link.pose(20, 0, 0, -40)
        self.assertTrue(link.last_ok)
        self.assertEqual(t.sent[-1], "pose 20.0 0.0 -12.0 -40.0 1500")

    def test_bounds_are_in_desk_frame(self):
        # 上限 20 是"桌面以上 20cm"：25 拒；桌面 0 必须放行，不能被 z 下限吃掉
        t = FakeTransport()
        link = DeviceLink(t, bounds={"z": [-2, 20]}, desk_height_cm=12.0)
        with self.assertRaises(ValueError):
            link.pose(20, 0, 25, -40)
        self.assertEqual(t.sent, [])
        link.pose(20, 0, 0, -40)
        self.assertEqual(len(t.sent), 1)

    def test_height_round_trip(self):
        from lamp_host.world import to_desk_z, to_firmware_z
        self.assertAlmostEqual(to_firmware_z(0, 12.0), -12.0)
        self.assertAlmostEqual(to_desk_z(-12.0, 12.0), 0.0)

    def test_height_read_from_config(self):
        from lamp_host.world import desk_height_cm
        self.assertAlmostEqual(desk_height_cm({"world": {"desk_height_cm": 12.0}}), 12.0)

    def test_height_falls_back_when_missing_or_illegal(self):
        # 配置缺段、值缺失、值非正，都必须回落到实测兜底值，不能让主循环崩
        from lamp_host.world import DEFAULT_DESK_HEIGHT_CM, desk_height_cm
        self.assertAlmostEqual(desk_height_cm({}), DEFAULT_DESK_HEIGHT_CM)
        self.assertAlmostEqual(desk_height_cm({"world": {}}), DEFAULT_DESK_HEIGHT_CM)
        self.assertAlmostEqual(desk_height_cm({"world": {"desk_height_cm": 0}}),
                               DEFAULT_DESK_HEIGHT_CM)

    def test_default_is_the_measured_value(self):
        # 12.0 是 2026-12-10 卷尺手测值（±0.5cm，非精密）；换底座/加垫片要连同这条一起改
        from lamp_host.world import DEFAULT_DESK_HEIGHT_CM
        self.assertAlmostEqual(DEFAULT_DESK_HEIGHT_CM, 12.0)


if __name__ == "__main__":
    unittest.main()
