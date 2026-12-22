"""End-to-end: simulated drive <-> HCP engine in the host binary."""
import sys
import time
import unittest

sys.dont_write_bytecode = True
from hoermann_sim import OPEN, STOPPED, Drive, HostTransport, Master, exchange

HOST = sys.argv[1]


class CannedLink:
    """Serial console: echoes the input and mixes in log lines."""

    def __init__(self, lines):
        self.lines = lines

    def send(self, line):
        self.lines.insert(0, line + "\n")

    def readline(self):
        return self.lines.pop(0) if self.lines else ""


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

    def test_console_noise_is_skipped(self):
        link = CannedLink(["I (12) log: HCP> not this\n", "HCP> 0a0b\r\n"])
        self.assertEqual(exchange(link, "hcp 00", "HCP> "), "0a0b")
        self.assertIsNone(exchange(CannedLink([]), "hcp 00", "HCP> "))


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1], buffer=True)
