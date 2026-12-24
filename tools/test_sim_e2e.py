"""End-to-end: simulated drive <-> HCP engine in the host binary."""
import contextlib
import io
import sys
import time
import types
import unittest
from unittest import mock

sys.dont_write_bytecode = True
from hoermann_sim import OPEN, STOPPED, Drive, HostTransport, Master, SerialTransport, exchange

HOST = sys.argv[1]


class CannedLink:
    """Serial console: echoes the input and mixes in log lines."""

    def __init__(self, lines):
        self.lines = lines

    def send(self, line):
        self.lines.insert(0, line + "\n")

    def readline(self):
        return self.lines.pop(0) if self.lines else ""


class FakePort:
    """A pyserial port whose board answers every line with `answer`. `gone`: failed calls until it is back."""

    def __init__(self, *_, **__):
        self.is_open, self.gone, self.data, self.answer = True, 0, b"", b"HCP> 0a0b\r\n"

    def check(self):
        if self.gone:
            self.gone -= 1
            raise OSError("Device not configured")  # SerialException is an OSError

    def open(self):
        self.check()
        self.is_open = True

    def close(self):
        self.is_open = False

    @property
    def in_waiting(self):
        self.check()
        return len(self.data)

    def read(self, size):
        data, self.data = self.data[:size], self.data[size:]
        return data

    def readline(self):
        self.check()
        return self.read(self.data.find(b"\n") + 1 or len(self.data))

    def write(self, data):
        self.check()
        self.data += data + self.answer


class SerialConsole(unittest.TestCase):
    def setUp(self):
        with mock.patch.dict(sys.modules, serial=types.SimpleNamespace(Serial=FakePort)):
            self.link = SerialTransport("port")
        self.port = self.link.port

    def ask(self):
        """Returns the reply and what was printed."""
        with contextlib.redirect_stdout(io.StringIO()) as printed:
            reply = exchange(self.link, "hcp 00", "HCP> ")
        return reply, printed.getvalue()

    def test_device_log_is_shown(self):
        self.port.data = b"I (5) ota: before\r\nI (6) chip[DL]: noise\r\nHCP> 0102\r\nW (7) ota: cut "
        self.port.answer = b"off\r\nE (8) chip[DL]: I (9) hcp: within\r\nHCP> 0a0b\r\n"
        self.port.write = lambda data: FakePort.write(self.port, b"")  # no echo within the cut line
        self.assertEqual(self.ask(), ("0a0b", "I (5) ota: before\nW (7) ota: cut off\nI (9) hcp: within\n"))

    def test_reconnects(self):
        self.assertEqual(self.ask()[0], "0a0b")
        self.port.gone = 3
        for _ in range(3):
            self.assertIsNone(self.ask()[0])
        self.assertFalse(self.port.is_open)
        self.assertEqual(self.ask()[0], "0a0b")

    def test_port_vanishes_while_waiting_for_the_reply(self):
        def write(_):
            self.port.gone = 1
        self.port.write = write
        self.assertIsNone(self.ask()[0])
        del self.port.write
        self.assertEqual(self.ask()[0], "0a0b")


class SimE2E(unittest.TestCase):
    def setUp(self):
        self.link = HostTransport(HOST)
        self.addCleanup(self.link.close)
        self.drive = Drive(travel=2)
        self.master = Master(self.link, self.drive)
        self.assertTrue(self.until(lambda: self.state()["valid"] == "1", 1), "no status at the device")

    def ask(self, line, prefix):
        reply = exchange(self.link, line, prefix)
        self.assertIsNotNone(reply, line)
        return reply

    def cmd(self, text):
        self.ask("cmd " + text, "OK")

    def state(self):
        return dict(field.split("=") for field in self.ask("state", "STATE ").split())

    def until(self, condition, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.master.tick()
            if condition():
                return True
        return False

    def run_for(self, seconds):
        self.until(lambda: False, seconds)

    def test_open_drives_to_end(self):
        self.cmd("open")
        self.assertTrue(self.until(lambda: self.drive.position == 200 and self.state()["state"] == "Open", 4),
                        self.state())

    def test_position_stops_halfway(self):
        # The stop arrives up to three ticks late, then the drive runs down. A slow one overshoots less.
        self.drive.speed = 200 / 8
        self.cmd("pos 50")
        self.assertTrue(self.until(lambda: self.drive.position > 0 and not self.drive.moving, 6), "did not stop")
        self.run_for(0.5)
        self.assertTrue(90 <= self.drive.position <= 110 and not self.drive.moving, self.drive.position)

    def test_next_position_while_running_down(self):
        self.drive.speed = 200 / 8
        self.drive.exact, self.drive.state = 200.0, OPEN
        self.run_for(0.2)
        self.cmd("pos 70")
        self.assertTrue(self.until(lambda: self.drive.stands_at, 4), "did not stop at the first position")
        self.cmd("pos 40")
        self.assertTrue(self.until(lambda: self.drive.state == STOPPED, 1), "did not run down")
        self.assertTrue(self.until(lambda: self.drive.moving, 1), "did not start again")
        self.assertTrue(self.until(lambda: not self.drive.moving, 6), "did not stop")
        self.assertTrue(70 <= self.drive.position <= 90, self.drive.position)

    def test_light_on(self):
        self.cmd("light on")
        self.assertTrue(self.until(lambda: self.drive.light and self.state()["light"] == "1", 1), self.state())

    def test_remote_open_is_reported(self):
        self.master.command("remote open")
        self.assertTrue(self.until(lambda: self.state()["state"] == "Opening", 1), self.state())

    def test_command_during_silence_expires(self):
        self.master.command("quiet 3")
        self.cmd("open")
        self.run_for(4)
        self.assertTrue(self.drive.position == 0 and not self.drive.moving, self.drive.position)
        self.cmd("open")  # control: the bus is back, so this one arrives
        self.assertTrue(self.until(lambda: self.drive.moving, 1), "bus did not resume")

    def test_silent_device_is_dropped(self):
        self.run_for(0.3)
        with mock.patch.object(self.master, "link", CannedLink([])):
            self.run_for(1.5)
        self.assertTrue(self.master.dropped)
        self.cmd("open")
        self.run_for(1)
        self.assertEqual(self.drive.position, 0)
        self.master.command("power")
        self.cmd("open")
        self.assertTrue(self.until(lambda: self.drive.position > 0, 1))

    def test_paused_device_may_be_silent(self):
        self.run_for(0.3)
        self.cmd("pause")
        self.assertTrue(self.until(lambda: self.master.paused, 1))
        self.assertEqual(self.state()["paused"], "1")
        self.cmd("open")  # ignored, also later
        with mock.patch.object(self.master, "link", CannedLink([])):
            self.run_for(6 * 1.1)
        self.assertFalse(self.master.dropped)
        self.cmd("resume")
        self.assertTrue(self.until(lambda: not self.master.paused, 2))
        self.run_for(0.5)
        self.assertEqual(self.drive.position, 0)
        self.cmd("open")
        self.assertTrue(self.until(lambda: self.drive.position > 0, 1))

    def test_console_noise_is_skipped(self):
        link = CannedLink(["I (12) log: HCP> not this\n", "HCP> 0a0b\r\n"])
        self.assertEqual(exchange(link, "hcp 00", "HCP> "), "0a0b")
        self.assertIsNone(exchange(CannedLink([]), "hcp 00", "HCP> "))


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1], buffer=True)
