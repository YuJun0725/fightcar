"""共享电机控制与旧入口的行为回归；假总线、假时钟，不连接硬件。"""

import json
import os
from pathlib import Path
import socket
import subprocess
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src" / "board"))

import keyboard_car
import motor_control
import motor_server


class FakeBus:
    def __init__(self):
        self.calls = []
        self.stop_failure = None

    def CDS_SetSpeed(self, motor_id, speed):
        self.calls.append((motor_id, speed))
        if speed == 0 and motor_id == self.stop_failure:
            raise OSError("injected stop failure")


class Screen:
    def __init__(self, events, clock):
        self.events = iter(events)
        self.clock = clock

    def getch(self):
        when, key = next(self.events)
        self.clock.now = when
        return ord(key) if isinstance(key, str) else key

    def keypad(self, enabled):
        pass

    def timeout(self, milliseconds):
        pass

    def erase(self):
        pass

    def addstr(self, *args):
        pass

    def refresh(self):
        pass


class Client:
    def __init__(self, events, clock):
        self.events = iter(events)
        self.clock = clock
        self.replies = []

    def settimeout(self, value):
        pass

    def recv(self, size):
        when, data = next(self.events)
        self.clock.now = when
        if data is None:
            raise socket.timeout()
        return data

    def sendall(self, data):
        self.replies.append(json.loads(data.decode("utf-8")))


class MotorControlTests(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.clock = SimpleNamespace(now=10.0)
        self.sleep = patch("time.sleep")
        self.monotonic = patch("time.monotonic", side_effect=lambda: self.clock.now)
        self.sleep.start()
        self.monotonic.start()
        self.addCleanup(self.sleep.stop)
        self.addCleanup(self.monotonic.stop)

    def state(self, action):
        return dict(motor_server.DEFAULT, action=action, speed=300, spin_speed=200)

    def keyboard(self, events):
        fake_curses = SimpleNamespace(KEY_UP=1001, KEY_DOWN=1002, KEY_LEFT=1003,
                                      KEY_RIGHT=1004, error=RuntimeError)
        args = SimpleNamespace(left_id=1, right_id=2, reverse=False, speed=300,
                               spin_speed=200, track_width=0.30, radius=0.50)
        with patch.dict(sys.modules, {"curses": fake_curses}):
            keyboard_car.control(Screen(events, self.clock), self.bus, args)

    def test_motion_targets_and_physical_mapping(self):
        # 此处列出车辆朝向/左右轮预期，不从被测实现计算预期值。
        expected = {"w": (300, 300), "s": (-300, -300),
                    "a": (-200, 200), "d": (200, -200),
                    "j": (150, 300), "l": (300, 150), "": (0, 0)}
        for action, target in expected.items():
            with self.subTest(action=action):
                wheels = motor_control.wheel_speeds(action, 300, 200, 0.4, 0.6)
                self.assertEqual(wheels, target)
                self.bus.calls.clear()
                motor_control.send(self.bus, (7, 8), wheels)
                self.assertEqual(self.bus.calls, [(7, target[0]), (8, -target[1])])
                self.bus.calls.clear()
                motor_control.send(self.bus, (7, 8), wheels, reverse=True)
                self.assertEqual(self.bus.calls, [(7, -target[0]), (8, target[1])])

    def test_stop_failure_does_not_skip_other_wheel_or_second_attempt(self):
        self.bus.stop_failure = 1
        with self.assertRaisesRegex(RuntimeError, "ID 1"):
            motor_control.stop(self.bus, (1, 2))
        self.assertEqual(self.bus.calls, [(1, 0), (2, 0)] * 2)

    def test_remote_refresh_reversal_and_explicit_stop(self):
        controller = motor_server.Controller(self.bus)
        self.assertEqual(controller.apply(self.state("w")), (300, 300))
        self.clock.now += 0.01
        controller.apply(self.state("w"))
        self.assertEqual(self.bus.calls, [(1, 300), (2, -300)])
        self.clock.now += 0.11
        controller.apply(self.state("w"))
        self.assertEqual(self.bus.calls[-2:], [(1, 300), (2, -300)])
        self.assertEqual(len(self.bus.calls), 4)
        self.bus.calls.clear()
        controller.apply(self.state("s"))
        self.assertEqual(self.bus.calls, [(1, 0), (2, 0)] * 2 + [(1, -300), (2, 300)])
        self.bus.calls.clear()
        controller.apply(self.state(""))
        self.assertEqual(self.bus.calls, [(1, 0), (2, 0)] * 2)

    def test_remote_stop_failure_blocks_reversal(self):
        controller = motor_server.Controller(self.bus)
        controller.apply(self.state("w"))
        self.bus.calls.clear()
        self.bus.stop_failure = 1
        with self.assertRaises(RuntimeError):
            controller.apply(self.state("s"))
        self.assertEqual(self.bus.calls, [(1, 0), (2, 0)] * 2)

    def test_keyboard_parameter_change_does_not_extend_key_timeout(self):
        self.keyboard([(10.0, "w"), (10.2, "+"), (10.61, -1), (10.62, "q")])
        self.assertEqual(self.bus.calls, [(1, 300), (2, -300), (1, 350), (2, -350)]
                         + [(1, 0), (2, 0)] * 2)

    def test_keyboard_reversal_stops_both_sides_first(self):
        self.keyboard([(10.0, "w"), (10.2, "s"), (10.3, " "), (10.4, "q")])
        self.assertEqual(self.bus.calls, [(1, 300), (2, -300)]
                         + [(1, 0), (2, 0)] * 2 + [(1, -300), (2, 300)]
                         + [(1, 0), (2, 0)] * 2)

    def test_network_watchdog_and_disconnect_stop(self):
        packet = json.dumps(dict(self.state("w"), seq=7)).encode("utf-8") + b"\n"
        client = Client([(10.0, packet), (10.71, None), (10.72, b"")], self.clock)
        motor_server.serve_client(client, motor_server.Controller(self.bus), simulate=True)
        self.assertEqual(client.replies[0]["seq"], 7)
        self.assertEqual((client.replies[0]["left"], client.replies[0]["right"]), (300, 300))
        self.assertEqual(self.bus.calls[:2], [(1, 300), (2, -300)])
        # 心跳失效先停一次，连接退出清理再尝试停车。
        self.assertEqual(self.bus.calls[2:], [(1, 0), (2, 0)] * 4)

    def test_invalid_network_packet_stops_previous_motion(self):
        valid = json.dumps(self.state("w")).encode("utf-8") + b"\n"
        client = Client([(10.0, valid), (10.1, b'{"action":"w"}\n')], self.clock)
        with self.assertRaises(ValueError):
            motor_server.serve_client(client, motor_server.Controller(self.bus))
        self.assertEqual(self.bus.calls, [(1, 300), (2, -300)] + [(1, 0), (2, 0)] * 2)

    def test_competition_control_import_does_not_import_keyboard_or_vendor(self):
        source = (
            "import sys; import fightcar.control.drive; "
            "assert not any('keyboard' in key or 'uptech' in key for key in sys.modules)"
        )
        process = subprocess.run([sys.executable, "-c", source],
                                 env=dict(os.environ, PYTHONPATH=str(ROOT / "src")),
                                 cwd=str(ROOT), capture_output=True, text=True, timeout=10)
        self.assertEqual(process.returncode, 0, process.stderr)


if __name__ == "__main__":
    unittest.main()
