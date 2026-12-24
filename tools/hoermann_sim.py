#!/usr/bin/env python3
"""Simulates a Hörmann series 4 drive (Modbus RTU master) talking to the HCP slave.

  tools/hoermann_sim.py --host build-host/hcp_host
  uv run --with pyserial tools/hoermann_sim.py --serial /dev/cu.usbmodem101

Interactive: remote open|close|stop, light, quiet <seconds>, power, q
Needs Python >= 3.10.
"""
import argparse
import queue
import re
import subprocess
import sys
import termios
import threading
import time

SLAVE, BROADCAST = 2, 0
COMMAND_ADDR, STATUS_ADDR, READ_ADDR = 0x9C41, 0x9D31, 0x9CB9
TICK_S = 0.05
REPLY_TIMEOUT_S = 0.5
RUN_DOWN_S = 0.3  # from a stop or reversal to the standing door, at half speed
START_DELAY_S = 0.2
MAX_MISSES = 5  # unanswered polls in a row until the drive drops the device; the real number is unknown
PAUSE_POLL_S = 1  # how often it asks a paused device; unknown as well
HELP = "commands: remote open|close|stop, light, quiet <seconds>, power, q"

OPENING, CLOSING, OPEN, CLOSED, STOPPED = 0x01, 0x02, 0x20, 0x40, 0x00
LOG = re.compile(r"[EWI] \(\d+\) (ota|hcp|app|door|log): .*")  # our tags; Matter logs far too much
NAMES = {OPENING: "opening", CLOSING: "closing", OPEN: "open", CLOSED: "closed", STOPPED: "stopped"}


class HostTransport:
    """The host binary on stdin/stdout pipes."""

    def __init__(self, path):
        self.process = subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def send(self, line):
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()

    def readline(self):
        line = self.process.stdout.readline()
        if not line:
            raise EOFError("host binary exited")
        return line

    def close(self):
        self.process.stdin.close()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.process.stdout.close()


full_log = None  # file for --log


def show_log(line):
    """Prints a log line of the device. It may start within another one: Matter prints in parts."""
    if full_log and line.strip():
        full_log.write(f"{time.strftime('%H:%M:%S')} {line.rstrip()}\n")
    if match := LOG.search(line):
        print(match[0].rstrip(), flush=True)


class SerialTransport:
    """The console of the board. When the board restarts, the port vanishes for a moment."""

    def __init__(self, port):
        import serial  # only needed with --serial

        self.port = serial.Serial(port, 115200, timeout=REPLY_TIMEOUT_S)
        self.rest = b""  # start of a line that was not complete yet
        self.lost = None  # why the port is gone

    def drop(self, error):
        self.port.close()  # the next send() tries to open it again
        if str(error) != self.lost:
            print(f"port lost: {error}", flush=True)
        self.lost = str(error)

    def send(self, line):
        try:
            if not self.port.is_open:
                self.port.open()
            # What came since the last reply: log lines, and late replies, which are dropped.
            *lines, self.rest = (self.rest + self.port.read(self.port.in_waiting)).split(b"\n")
            for old in lines:
                show_log(old.decode(errors="replace"))
            self.port.write((line + "\n").encode())
            self.lost = None
        except (OSError, termios.error) as error:  # OSError is also the base of SerialException
            self.drop(error)

    def readline(self):
        """Returns "" on timeout and without a port."""
        try:
            line = self.rest + self.port.readline() if self.port.is_open else b""
        except (OSError, termios.error) as error:
            self.drop(error)
            line = b""
        self.rest = b""
        return line.decode(errors="replace")

    def close(self):
        self.port.close()


def exchange(link, line, prefix):
    """Sends a line, returns the rest of the first reply line with `prefix`, None on timeout or ERR."""
    link.send(line)
    deadline = time.monotonic() + REPLY_TIMEOUT_S
    while time.monotonic() < deadline:
        reply = link.readline()
        if not reply or reply.startswith("ERR"):
            break
        if reply.startswith(prefix):
            return reply[len(prefix):].strip()
        show_log(reply)
    return None


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc.to_bytes(2, "little")


def words(*values):
    return b"".join(value.to_bytes(2, "big") for value in values)


class Drive:
    """Door and light. Position in half percent: 0 = closed, 200 = open.

    Like a real drive it still reports a movement while running down, and starts with a delay.
    """

    def __init__(self, travel):
        self.speed = 200 / travel
        self.exact = 0.0
        self.state = CLOSED
        self.light = False
        self.last_direction = CLOSING
        self.pending = None  # direction to start in
        self.start_at = 0.0
        self.stands_at = None  # end of the run-down
        self.updated = time.monotonic()

    @property
    def position(self):
        return round(self.exact)

    @property
    def moving(self):
        return self.state in (OPENING, CLOSING)

    @property
    def target(self):
        return {OPENING: 200, CLOSING: 0}.get(self.state, self.position)

    def advance(self):
        now = time.monotonic()
        step = self.speed * (now - self.updated) * (0.5 if self.stands_at else 1)
        self.updated = now
        if self.state == OPENING:
            self.exact = min(200.0, self.exact + step)
            if self.exact == 200:
                self.stand(OPEN)
        elif self.state == CLOSING:
            self.exact = max(0.0, self.exact - step)
            if self.exact == 0:
                self.stand(CLOSED)
        elif self.pending and now >= self.start_at:
            self.state = self.last_direction = self.pending
            self.pending = None
        if self.stands_at and now >= self.stands_at:
            self.stand(STOPPED)

    def stand(self, state):
        self.state = state
        self.stands_at = None
        self.start_at = self.updated + START_DELAY_S

    def move(self, direction, end):
        if self.state == direction and not self.stands_at:
            return
        self.pending = direction if self.position != end else None
        if self.moving:
            self.run_down()
        else:
            self.start_at = time.monotonic() + START_DELAY_S

    def run_down(self):
        self.stands_at = self.stands_at or time.monotonic() + RUN_DOWN_S

    def open(self):
        self.move(OPENING, 200)

    def close(self):
        self.move(CLOSING, 0)

    def stop(self):
        self.pending = None
        if self.moving:
            self.run_down()

    def impulse(self):
        if self.moving and not self.stands_at:
            self.stop()
        elif self.position == 0 or (self.position < 200 and self.last_direction == CLOSING):
            self.open()
        else:
            self.close()

    def toggle_light(self):
        self.light = not self.light

    def press(self, reg2, reg3):
        """Acts on the start values of a key press; end values are ignored."""
        if reg2 == 0x0210:
            self.open()
        elif reg2 == 0x0220:
            self.close()
        elif reg2 == 0x0240:
            self.impulse()
        elif (reg2, reg3) == (0x0100, 0x0200):
            self.toggle_light()


class Master:
    """The bus side of the drive: one frame per tick."""

    def __init__(self, link, drive):
        self.link = link
        self.drive = drive
        self.counter = 0
        self.frames = 0
        self.quiet_until = 0.0
        self.answering = True
        self.shown = None
        self.power_cycle()

    def power_cycle(self):
        self.misses = None  # counted from the first answer on
        self.dropped = False
        self.paused = False
        self.next_poll = 0.0
        self.request(SLAVE, 0x17, words(READ_ADDR, 5, COMMAND_ADDR, 3) + b"\x06" + words(2, 0, 0))  # bus scan

    def request(self, address, function, payload):
        """Sends a frame, returns the reply without CRC, None if there is none or it is broken."""
        frame = bytes([address, function]) + payload
        text = exchange(self.link, "hcp " + (frame + crc16(frame)).hex(), "HCP> ")
        if address == BROADCAST:
            return None
        try:
            reply = bytes.fromhex(text or "")
        except ValueError:
            reply = b""
        ok = len(reply) > 4 and reply[:2] == frame[:2] and crc16(reply[:-2]) == reply[-2:]
        if ok != self.answering:
            self.answering = ok
            print("device answers again" if ok else f"no valid reply: {text!r}", flush=True)
        return reply[:-2] if ok else None

    def send_status(self):
        drive = self.drive
        registers = (0, drive.target << 8 | drive.position, drive.state << 8, 0, 0, 0, 0x10 * drive.light, 0, 0)
        self.request(BROADCAST, 0x10, words(STATUS_ADDR, 9) + b"\x12" + words(*registers))

    def poll_command(self):
        self.counter = (self.counter + 1) & 0xFF
        reply = self.request(SLAVE, 0x17, words(READ_ADDR, 8, COMMAND_ADDR, 2) + b"\x04" + words(self.counter << 8 | 3, 0))
        if not reply or len(reply) != 3 + 16:
            if self.misses is not None and not self.paused:
                self.misses += 1
                if self.misses >= MAX_MISSES:
                    self.dropped = True
                    print("drive: drops the device, only `power` brings it back", flush=True)
            return
        self.misses = 0
        kind, reg2, reg3 = reply[6], int.from_bytes(reply[7:9], "big"), int.from_bytes(reply[9:11], "big")
        if kind == 0x29 and reg2 == SLAVE:
            self.confirm_pause()
        elif self.paused:
            self.paused = False
            print("drive: the device is back", flush=True)
        if kind == 0x01:
            self.drive.press(reg2, reg3)

    def confirm_pause(self):
        if self.paused:
            return
        transfer = words(self.counter << 8 | 4, 0x1900, SLAVE << 8)
        reply = self.request(SLAVE, 0x17, words(READ_ADDR, 2, COMMAND_ADDR, 3) + b"\x06" + transfer)
        if reply and reply[5:7] == b"\x04\xfd":
            self.paused = True
            print("drive: agrees to a pause", flush=True)

    def tick(self):
        self.drive.advance()
        if self.paused:
            if time.monotonic() >= self.next_poll:
                self.next_poll = time.monotonic() + PAUSE_POLL_S
                self.poll_command()
        elif time.monotonic() >= self.quiet_until and not self.dropped:
            self.frames += 1
            if self.frames % 2:
                self.send_status()
            else:
                self.poll_command()
        state = (NAMES[self.drive.state], self.drive.light)
        if state != self.shown:
            self.shown = state
            line = f"drive: {state[0]} at {self.drive.position / 2:.0f} %, light {'on' if state[1] else 'off'}"
            print(line, flush=True)
            show_log(line)  # no log line of the board, only goes to --log
        time.sleep(TICK_S)

    def command(self, text):
        """An interactive command: the wall button, the remote or a silent bus."""
        match text.split():
            case ["remote", "open"]:
                self.drive.open()
            case ["remote", "close"]:
                self.drive.close()
            case ["remote", "stop"]:
                self.drive.stop()
            case ["light"]:
                self.drive.toggle_light()
            case ["power"]:
                self.power_cycle()
            case ["quiet", seconds]:
                try:
                    self.quiet_until = time.monotonic() + float(seconds)
                except ValueError:
                    print(HELP)
            case []:
                pass
            case _:
                print(HELP)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--host", help="path of the host binary")
    target.add_argument("--serial", help="serial port of the board")
    parser.add_argument("--travel", type=float, default=15, help="seconds from closed to open (default 15)")
    parser.add_argument("--log", help="file for the full log of the board, including Matter")
    args = parser.parse_args()
    if args.log:
        global full_log
        full_log = open(args.log, "a", buffering=1)

    link = HostTransport(args.host) if args.host else SerialTransport(args.serial)
    lines = queue.Queue()

    def read_stdin():
        for line in sys.stdin:
            lines.put(line.strip())
        lines.put("q")

    threading.Thread(target=read_stdin, daemon=True).start()
    master = Master(link, Drive(args.travel))
    try:
        while True:
            while not lines.empty():
                line = lines.get()
                if line == "q":
                    return
                master.command(line)
            master.tick()
    except KeyboardInterrupt:
        pass
    finally:
        link.close()


if __name__ == "__main__":
    main()
