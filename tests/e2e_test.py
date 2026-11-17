#!/usr/bin/env python3
"""End-to-end test: transmitter_pi3 <-> pseudo-terminal <-> sim_receiver.

sim_receiver runs the real Pico receiver logic (receiver_logic.c) behind a simulated
radio link, so this tests both programs and the protocol between them, including
lost answers, an unreachable receiver, slow links and junk on the radio.

    python3 tests/e2e_test.py --transmitter build-tests/transmitter/transmitter_pi3 \
                              --sim build-tests/sim_receiver [-v]

Exit code 0 = all passed. Uses only the Python standard library.
"""

import argparse
import fcntl
import os
import re
import struct
import subprocess
import sys
import termios
import threading
import time

TX_ARGS = ["--no-gpio", "--period", "500", "--timeout", "600", "--lost-after", "3"]


class Failure(Exception):
    pass


class Proc:
    """A child process whose output lines are collected in the background."""

    def __init__(self, name, args, echo):
        self.name = name
        self.echo = echo
        self.lines = []
        self.cv = threading.Condition()
        self.p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True, bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            line = line.rstrip("\n")
            with self.cv:
                self.lines.append(line)
                self.cv.notify_all()
            if self.echo:
                print(f"    {self.name:>3} | {line}")

    def send(self, text):
        self.p.stdin.write(text + "\n")
        self.p.stdin.flush()

    def mark(self):
        with self.cv:
            return len(self.lines)

    def since(self, mark):
        with self.cv:
            return list(self.lines[mark:])

    def wait_for(self, pattern, since=0, timeout=5.0):
        """Waits for a line matching pattern after line number `since`. Returns the match."""
        rx = re.compile(pattern)
        deadline = time.monotonic() + timeout
        i = since
        with self.cv:
            while True:
                while i < len(self.lines):
                    m = rx.search(self.lines[i])
                    if m:
                        return m
                    i += 1
                left = deadline - time.monotonic()
                if left <= 0:
                    raise Failure(f"{self.name}: no line matching /{pattern}/ within {timeout} s")
                self.cv.wait(left)

    def stop(self):
        if self.p.poll() is None:
            self.p.kill()
            self.p.wait()


def check(cond, msg):
    if not cond:
        raise Failure(msg)


def step(name):
    print(f"--- {name}")


def sim_status(sim):
    """Asks the simulator for its state; returns (position, moves)."""
    mark = sim.mark()
    sim.send("status")
    m = sim.wait_for(r"status -> position=(\d+) moves=(\d+)", mark)
    return int(m.group(1)), int(m.group(2))


def release(tx, word, pattern, timeout=5.0):
    mark = tx.mark()
    tx.send(word)
    return tx.wait_for(pattern, mark, timeout)


def test_startup_errors(tx_path, pty):
    step("startup errors are reported clearly")
    cases = [
        (["--no-gpio", "--port", "/nonexistent"], 1, r"Can't open /nonexistent"),
        (["--no-gpio", "--port", "/dev/null"], 1, r"isn't a serial port"),
        (["--period", "abc"], 2, r"--period needs a number"),
        (["--bogus"], 2, r"Usage:"),
    ]
    try:
        with open("/proc/device-tree/model", "rb") as f:
            on_pi = b"Raspberry Pi" in f.read()
    except OSError:
        on_pi = False
    if not on_pi:  # on a real Pi this would take the GPIO pins, so only off the Pi
        cases.append((["--port", pty], 1, r"doesn't look like a Raspberry Pi"))
    for args, code, pattern in cases:
        r = subprocess.run([tx_path] + args, capture_output=True, text=True, timeout=10, stdin=subprocess.DEVNULL)
        out = r.stdout + r.stderr
        check(r.returncode == code, f"{args}: exit code {r.returncode}, expected {code}\n{out}")
        check(re.search(pattern, out), f"{args}: output doesn't match /{pattern}/:\n{out}")


def test_plain_mode(tx_path, sim, pty, echo):
    tx = Proc("tx", [tx_path, "--plain", "-v", "--port", pty] + TX_ARGS, echo)
    try:
        step("link comes up, heartbeat shows the servo at center")
        tx.wait_for(r"Local E32: not checked \(--no-gpio\)")
        tx.wait_for(r"LINK OK")
        tx.wait_for(r"heartbeat OK, RTT \d+ ms, servo at 90 deg \(center\)")

        step("release LEFT turns 45 deg clockwise, until the end of travel")
        release(tx, "l", r"release LEFT DONE: servo at 135 deg \(45 deg CW of center\), RTT \d+ ms")
        release(tx, "left", r"release LEFT DONE: servo at 180 deg \(90 deg CW of center\)")
        release(tx, "L", r"release LEFT received, but the servo is already at the end of its travel: 180 deg")

        step("release RIGHT turns 45 deg counter-clockwise, down to the other end")
        for pos in (135, 90, 45, 0):
            release(tx, "r", rf"release RIGHT DONE: servo at {pos} deg")
        release(tx, "right", r"release RIGHT received, but .*: 0 deg \(90 deg CCW of center\)")
        check(sim_status(sim) == (0, 6), "simulator should be at 0 deg after 6 moves")

        step("a second command while one is pending is refused, not queued")
        mark = tx.mark()
        tx.send("l\nr")
        tx.wait_for(r"Busy: release LEFT is still waiting", mark)
        tx.wait_for(r"release LEFT DONE: servo at 45 deg", mark)
        time.sleep(1.5)
        check(sim_status(sim) == (45, 7), "only the LEFT command may have run")
        check(not any("release RIGHT" in l for l in tx.since(mark)), "RIGHT must not be sent")

        step("junk on the radio doesn't disturb the link")
        mark = tx.mark()
        sim.send("noise")
        time.sleep(2.5)
        lines = tx.since(mark)
        check(sum("heartbeat OK" in l for l in lines) >= 3, "heartbeats should keep working")
        check(not any(re.search(r"LINK (UNSTABLE|LOST)|Late", l) for l in lines), "noise caused link events")
        check(all("servo at 45 deg" in l for l in lines if "heartbeat OK" in l), "position changed by noise")

        step("lost answer: NO ANSWER, the command is NOT repeated, heartbeat shows where the servo is")
        sim.send("lose-next-ack")
        mark = tx.mark()
        release(tx, "r", r"release RIGHT: NO ANSWER after 600 ms")
        tx.wait_for(r"heartbeat OK, .*servo at 0 deg", mark)
        time.sleep(2.0)
        check(sim_status(sim) == (0, 8), "the RIGHT command must run exactly once")

        step("receiver out of range: UNSTABLE, then LOST")
        mark = tx.mark()
        sim.send("mute")
        tx.wait_for(r"LINK UNSTABLE", mark)
        tx.wait_for(r"LINK LOST: no answer to the last 3 requests", mark, timeout=8)

        step("release while LOST: warned, sent, no answer, servo untouched")
        mark = tx.mark()
        tx.send("l")
        tx.wait_for(r"Warning: link LOST, sending anyway", mark)
        tx.wait_for(r"release LEFT: NO ANSWER", mark)
        check(sim_status(sim) == (0, 8), "a muted receiver must not move")

        step("receiver back in range: LINK OK again")
        mark = tx.mark()
        sim.send("unmute")
        tx.wait_for(r"LINK OK", mark)
        tx.wait_for(r"heartbeat OK, .*servo at 0 deg", mark)

        step("slow link (answer after the timeout): reported as a late answer")
        sim.send("delay 400")
        time.sleep(1.0)
        mark = tx.mark()
        tx.send("l")
        tx.wait_for(r"release LEFT: NO ANSWER", mark)
        tx.wait_for(r"Late answer: release LEFT DID run, servo at 45 deg", mark)
        sim.send("delay 100")
        mark = tx.mark()
        tx.wait_for(r"heartbeat OK", mark)

        step("receiver reboot: heartbeat shows it back at center")
        mark = tx.mark()
        sim.send("reboot")
        tx.wait_for(r"heartbeat OK, .*servo at 90 deg \(center\)", mark)

        step("status and unknown commands")
        mark = tx.mark()
        tx.send("s")
        tx.wait_for(r"STATUS link OK, last answer .* RTT \d+ ms, answered \d+/\d+, servo 90 deg", mark)
        tx.send("fire")
        tx.wait_for(r"Unknown command 'fire'", mark)

        step("quit")
        tx.send("q")
        check(tx.p.wait(timeout=5) == 0, "transmitter should exit with code 0")
        tx.wait_for(r"Stopped\.")
    finally:
        tx.stop()


def test_dashboard(tx_path, sim, pty, echo):
    step("dashboard mode (stdin/stdout are a terminal): keys l and q")
    master, slave = os.openpty()
    fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack("HHHH", 30, 100, 0, 0))
    env = dict(os.environ, TERM="xterm")
    p = subprocess.Popen([tx_path, "--port", pty] + TX_ARGS, stdin=slave, stdout=slave, stderr=slave,
                         env=env, start_new_session=True)
    os.close(slave)

    out = bytearray()
    lock = threading.Lock()

    def reader():
        while True:
            try:
                data = os.read(master, 4096)
            except OSError:
                return
            if not data:
                return
            with lock:
                out.extend(data)

    threading.Thread(target=reader, daemon=True).start()

    def wait_screen(text, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with lock:
                if text.encode() in out:
                    return
            time.sleep(0.05)
        raise Failure(f"dashboard: '{text}' never appeared")

    try:
        wait_screen("LoRa release transmitter")
        wait_screen("LINK OK")
        wait_screen("90 deg (center)")
        os.write(master, b"l")
        wait_screen("release LEFT DONE: servo at 135 deg")
        os.write(master, b"q")
        check(p.wait(timeout=5) == 0, "dashboard should exit with code 0")
        time.sleep(0.2)
        with lock:
            screen = out.decode(errors="replace")
        check("\x1b[?1049h" in screen and "\x1b[?1049l" in screen, "alternate screen not entered/left")
        if echo:
            tail = screen.split("\x1b[?1049l")[-1]
            print("    after exit the terminal shows:\n" + "\n".join("      " + l for l in tail.splitlines()))
        check(sim_status(sim)[0] == 135, "the key l should have moved the simulated servo")
    finally:
        if p.poll() is None:
            p.kill()
            p.wait()
        os.close(master)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--transmitter", required=True)
    ap.add_argument("--sim", required=True)
    ap.add_argument("-v", "--verbose", action="store_true", help="show both programs' output")
    a = ap.parse_args()

    sim = Proc("sim", [a.sim, "--delay", "100"], a.verbose)
    try:
        pty = sim.wait_for(r"^PTY (\S+)").group(1)
        test_startup_errors(a.transmitter, pty)
        test_plain_mode(a.transmitter, sim, pty, a.verbose)
        test_dashboard(a.transmitter, sim, pty, a.verbose)  # also proves the port can be reopened
    except Failure as e:
        print(f"FAILED: {e}")
        if not a.verbose:
            print("(run with -v to see both programs' output)")
        return 1
    finally:
        sim.stop()
    print("All end-to-end tests passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
