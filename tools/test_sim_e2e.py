"""End-to-end: simulated drive <-> HCP engine in the host binary."""
import contextlib
import io
import sys
import time

sys.dont_write_bytecode = True
from hoermann_sim import Drive, HostTransport, Master, exchange

HOST = sys.argv[1]


class Rig:
    def __init__(self, travel=2):
        self.link = HostTransport(HOST)
        self.drive = Drive(travel)
        self.master = Master(self.link, self.drive)
        assert self.until(lambda: self.state()["valid"] == "1", 1), "no status at the device"

    def cmd(self, text):
        assert exchange(self.link, "cmd " + text, "OK") is not None, text

    def state(self):
        reply = exchange(self.link, "state", "STATE ")
        return dict(field.split("=") for field in reply.split())

    def until(self, condition, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.master.tick()
            if condition():
                return True
        return False


def open_drives_to_end(rig):
    rig.cmd("open")
    assert rig.until(lambda: rig.drive.position == 200 and rig.state()["state"] == "Open", 4), rig.state()


def position_stops_halfway(rig):
    # The stop arrives up to three ticks late; a slow drive keeps that overshoot small.
    rig.cmd("pos 50")
    assert rig.until(lambda: rig.drive.position > 0 and not rig.drive.moving, 6), "did not stop"
    rig.until(lambda: False, 0.5)
    assert 90 <= rig.drive.position <= 110 and not rig.drive.moving, rig.drive.position


def light_on(rig):
    rig.cmd("light on")
    assert rig.until(lambda: rig.drive.light and rig.state()["light"] == "1", 1), rig.state()


def remote_open_is_reported(rig):
    rig.master.command("remote open")
    assert rig.until(lambda: rig.state()["state"] == "Opening", 1), rig.state()


def command_during_silence_expires(rig):
    rig.master.command("quiet 3")
    rig.cmd("open")
    rig.until(lambda: False, 4)
    assert rig.drive.position == 0 and not rig.drive.moving, rig.drive.position
    rig.cmd("open")  # control: the bus is back, so this one arrives
    assert rig.until(lambda: rig.drive.moving, 1), "bus did not resume"


class CannedLink:
    """Serial console: echoes the input and mixes in log lines."""

    def __init__(self, lines):
        self.lines = lines

    def send(self, line):
        self.lines.insert(0, line + "\n")

    def readline(self):
        return self.lines.pop(0) if self.lines else ""


def console_noise_is_skipped():
    link = CannedLink(["I (12) log: HCP> not this\n", "HCP> 0a0b\r\n"])
    assert exchange(link, "hcp 00", "HCP> ") == "0a0b"
    assert exchange(CannedLink([]), "hcp 00", "HCP> ") is None


failed = 0
console_noise_is_skipped()
for case in (open_drives_to_end, position_stops_halfway, light_on, remote_open_is_reported,
             command_during_silence_expires):
    rig, log = None, io.StringIO()
    try:
        with contextlib.redirect_stdout(log):  # drive log, only shown on failure
            rig = Rig(travel=6 if case is position_stops_halfway else 2)
            case(rig)
        print("ok  ", case.__name__)
    except AssertionError as error:
        failed += 1
        print("FAIL", case.__name__, error, "\n" + log.getvalue())
    finally:
        if rig:
            rig.link.close()
sys.exit(1 if failed else 0)
