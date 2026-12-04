#!/usr/bin/env python3
r"""
Balance Bot dashboard server (V2: connect, drive, settings, kill, live plot, automatic run recorder).

Run:      python tools\dash\server.py            (real robot, pip install pyserial)
          python tools\dash\server.py --sim      (fake robot, no hardware, records into a temp folder)
Options:  --no-browser   do not open the page      --port 8765   web port      --serial-port COM7
          --save-dir X   where the run files go (default D:\Balancing_bot_CSV, sim: a temp folder)

Only ONE program can use COM7 at a time (this server, tools/tuner.py, miniterm, the
debugger's serial view). Close the others first.

The server is the only thing that touches the serial port. Everything else subscribes:
  link.line_callbacks  -> fn(direction, text)   direction is "rx" or "tx"
  link.status_callbacks-> fn(connected, port, baud)
The run recorder (recorder.py) is one such subscriber (see App.on_line).
"""

import argparse
import collections
import csv
import hmac
import http.server
import json
import math
import os
import queue
import random
import re
import secrets
import select
import socket
import socketserver
import tempfile
import threading
import time
import webbrowser
from urllib.parse import urlparse, parse_qs

import recorder

HOST = "127.0.0.1"                 # localhost only, never 0.0.0.0
WEB_PORT = 8765
DEFAULT_SERIAL_PORT = "COM7"
DEFAULT_BAUD = 115200
MAX_MANUAL_PCT = 60                # same value as MANUAL_MAX_PCT in main.c
MAX_RAW_PWM = 600                  # same value as MANUAL_MAX_RAW_PWM in main.c ("pwm L R")
MAX_DRIVE_PER_S = 20               # fwd/back/pwm commands per second the server lets through
MAX_CMD_LEN = 40
RETRY_AFTER_S = 0.4                # no reply after this long -> send the command again
MAX_RETRIES = 2
STALE_AFTER_S = 2.0                # a ready robot sends HB every second
DATA_BATCH_S = 0.1                 # D samples are sent to the page in batches of this length
HERE = os.path.dirname(os.path.abspath(__file__))

# tests_log.csv: one row per saved test result (see App.add_test_result)
TEST_LOG_COLUMNS = ["time", "run", "test", "step", "test_id", "kp", "ki", "kd", "sp", "db", "minpwm", "alpha", "mode",
                    "ptp_angle", "mean_err", "osc_hz", "flips_per_s", "sat_pct", "mean_acc_diff", "fields", "note"]
# quick numbers sent by the page -> tests_log.csv column
NUMBER_COLUMNS = {"ptp": "ptp_angle", "mean_err": "mean_err", "osc": "osc_hz", "flips": "flips_per_s",
                  "sat": "sat_pct", "accdiff": "mean_acc_diff"}


# ---------------------------------------------------------------- serial link
class SerialLink:
    """The only owner of the serial port."""

    def __init__(self):
        self.line_callbacks = []     # fn(direction, text)
        self.status_callbacks = []   # fn(connected, port, baud)
        self.ser = None
        self.port = None
        self.baud = None
        self._write_lock = threading.Lock()

    # -- callbacks
    def _fire_line(self, direction, text):
        for fn in list(self.line_callbacks):
            try:
                fn(direction, text)
            except Exception as error:               # a bad subscriber must not kill the reader
                print("line callback error:", error)

    def _fire_status(self):
        for fn in list(self.status_callbacks):
            try:
                fn(self.is_open(), self.port, self.baud)
            except Exception as error:
                print("status callback error:", error)

    # -- port
    def is_open(self):
        return self.ser is not None

    def open(self, port, baud):
        import serial                                  # only needed for a real robot
        self.close()
        self.ser = serial.Serial(port, baud, timeout=0.1, write_timeout=0.5)
        self.port, self.baud = port, baud
        self._fire_status()                            # status first, so it cannot overwrite the first lines
        threading.Thread(target=self._reader, args=(self.ser,), daemon=True).start()

    def close(self):
        """Send stop (best effort), then close."""
        if self.ser is not None:
            try:
                self.send_line("stop")
            except Exception:
                pass
            self._drop(self.ser)

    def _drop(self, ser):
        """Close this port object (called from close() and from the reader on errors)."""
        if self.ser is ser:
            self.ser = None
            try:
                ser.close()
            except Exception:
                pass
            self._fire_status()

    def send_line(self, text):
        """Write text + newline. Raises if the port is not open or the write fails."""
        ser = self.ser
        if ser is None:
            raise IOError("port not open")
        with self._write_lock:
            ser.write((text + "\n").encode("ascii"))
        self._fire_line("tx", text)

    def _reader(self, ser):
        buffer = b""
        try:
            while self.ser is ser:
                buffer += ser.read(256)
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    text = raw.decode("ascii", errors="replace").strip()
                    if text:
                        self._fire_line("rx", text)
        except Exception as error:                     # port unplugged, etc.
            print("serial error:", error)
        if self.ser is ser:                            # error, not a normal close
            try:
                ser.write(b"stop\n")                   # best effort, usually fails if unplugged
            except Exception:
                pass
            self._drop(ser)

    def list_ports(self):
        from serial.tools import list_ports
        return [{"device": p.device, "description": p.description} for p in list_ports.comports()]


# ---------------------------------------------------------------- simulated robot
class SimLink(SerialLink):
    """Fake robot with the same replies as the firmware (settings, ERR range, manual timeout,
    start-up lines, a run with a fall and a black box). Typing "sim reset" in the console restarts it."""

    RANGES = {"kp": (0, 300), "ki": (0, 100), "kd": (0, 10), "sp": (-8, 8), "mode": (1, 3),
              "db": (0, 2), "minpwm": (0, 400), "alpha": (0.9, 0.9999)}
    DEFAULTS = {"mode": 2, "kp": 100.0, "ki": 10.0, "kd": 2.0, "sp": -4.0, "db": 0.3, "minpwm": 20, "alpha": 0.995}

    def __init__(self, fast=False):
        super().__init__()
        self.fast = fast               # tests: short start-up and no random fall
        self.fall_after = None if fast else random.uniform(5, 20)   # seconds after DATA_START
        self.started = False           # False while BOOT / calibrating: commands are ignored
        self.ctl = 0                   # 0 balance, 1 manual
        self.killed = False
        self.fallen = False
        self.manual_ticks = 0          # 5 ms ticks left
        self.output = 0                # output counts sent to the "motors"
        self.params = dict(self.DEFAULTS)
        self.received = []             # every line the robot received
        self.drop_next = 0             # tests: answer the next N commands with "ERR rx"
        self.session = 0               # changes at every (re)start, old threads stop
        self.t0 = time.time()          # start of the current run (DATA_START)
        self.kick_amp = 0.0            # a tap: extra angle that dies away
        self.kick_t = 0.0

    def disturb(self, value):
        """A tap on the robot (value like 'light1' or 'firm2'): the angle gets a kick that dies away.
        With a low kp a firm tap is too much and the robot falls."""
        amp = 12.0 if value.startswith("firm") else 5.0
        if self.params["kp"] < 90 and value.startswith("firm"):
            amp *= 3
        self.kick_amp, self.kick_t = amp, time.time() - self.t0

    def list_ports(self):
        return [{"device": "SIM", "description": "Simulated robot"}]

    def open(self, port, baud):
        self.close()
        self.ser = object()            # "open"
        self.port, self.baud = "SIM", baud
        self._fire_status()
        self._restart()

    def close(self):
        if self.ser is not None:
            self.send_line("stop")
            self.ser = None
            self.session += 1
            self._fire_status()

    def _restart(self):
        self.session += 1
        threading.Thread(target=self._run, args=(self.ser, self.session), daemon=True).start()

    def ms(self):
        return int((time.time() - self.t0) * 1000)

    # -- the fake balance signal: a decaying sine that depends on kp / kd
    def _angle(self, t):
        kp, kd = self.params["kp"], self.params["kd"]
        tuned = 60 <= kp <= 170 and 0.8 <= kd <= 4
        amp = 0.6 + 1.5 * math.exp(-0.6 * t) if tuned else 0.5 * math.exp(0.35 * t)
        freq = 1.5 + kp / 200.0
        angle = self.params["sp"] * 0.8 + amp * math.sin(2 * math.pi * freq * t)
        if self.kick_amp and t >= self.kick_t:
            angle += self.kick_amp * math.exp(-4.0 * (t - self.kick_t))
        if self.fall_after is not None and t > self.fall_after:
            angle += 26.0 * min(1.0, (t - self.fall_after) / 0.3)       # tips over
        return angle

    def _output(self, angle):
        if abs(angle - self.params["sp"]) < self.params["db"]:
            return 0
        return int(max(-1000, min(1000, -self.params["kp"] * angle * 0.7)))

    def _run(self, me, session):
        """Start-up lines, then D lines at 50 Hz and HB once per second."""
        alive = lambda: self.ser is me and self.session == session
        self.params = dict(self.DEFAULTS)              # the firmware reloads its defaults at every RESET
        self.started = self.killed = self.fallen = False
        self.ctl, self.output, self.manual_ticks = 0, 0, 0
        self.kick_amp = 0.0
        self._fire_line("rx", "BOOT,1")
        time.sleep(0.05 if self.fast else 1.8)
        if not alive():
            return
        self.t0 = time.time()
        self._fire_line("rx", "RUN_START,%d" % int(time.time() * 1000 % 100000))
        r = random.uniform                              # small random calibration like a real board
        self._fire_line("rx", "CAL,0.0000,0.0000,0.0000,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,2" % (
            r(1.1, 1.3), r(-0.4, -0.2), r(0.4, 0.6), r(0.1, 0.2), r(0.2, 0.4), r(0.1, 0.2), r(-1.95, -1.75)))
        self._fire_line("rx", "INIT,0.40,0.00,0.10")
        self._fire_line("rx", self._cfg_line())
        time.sleep(0.05 if self.fast else 0.2)
        self.t0 = time.time()
        self.started = True
        self._fire_line("rx", "DATA_START")
        n = 0
        while alive():
            time.sleep(0.02)
            n += 1
            if self.manual_ticks > 0:
                self.manual_ticks = max(0, self.manual_ticks - 4)
                if self.manual_ticks == 0:
                    self.output = 0
            t = time.time() - self.t0
            if not self.fallen:
                angle = self._angle(t)
                if self.ctl == 0:
                    self.output = self._output(angle)
                    if abs(angle - self.params["sp"]) > 25:      # like the firmware: distance from the setpoint
                        self._do_fall(1)
                        continue
                gyro = (self._angle(t + 0.005) - angle) / 0.005
                err = self.params["sp"] - angle
                p = self.params["kp"] * err if self.ctl == 0 else 0.0
                d = self.params["kd"] * -gyro if self.ctl == 0 else 0.0
                self._fire_line("rx", "D,%d,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%d" % (
                    self.ms(), angle, angle + 0.1, gyro, err, p, 2.0, d, self.output))
            if n % 50 == 0:
                self._fire_line("rx", "HB,%d,%d,%d" % (self.ms(), self.ctl, 1 if self.fallen else 0))

    def _do_fall(self, reason):
        """FALL, ERRORS and the 400 sample black box, then the D lines stop (like the firmware)."""
        t = time.time() - self.t0
        angle = self._angle(t)
        self.fallen = True
        self.output = 0
        self._fire_line("rx", "FALL,%d,%d,%.2f,%.2f,%d,%s" % (self.ms(), reason, angle, 100.0, 850, "F" if angle >= 0 else "B"))
        self._fire_line("rx", "ERRORS,0,0")
        self._fire_line("rx", "LOG_START")
        for i in range(400):
            ts = t - (399 - i) * 0.005
            a = self._angle(ts)
            self._fire_line("rx", "%d,%.2f,%.2f,%d" % (i, a, 100.0, self._output(a)))
        self._fire_line("rx", "LOG_END")

    def _cfg_line(self):
        q = self.params
        return "CFG,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.4f,0.0050,1000,1000,300,25.0,20.0,800,100,-1,-1" % (
            q["mode"], q["kp"], q["ki"], q["kd"], q["sp"], q["db"], q["minpwm"], q["alpha"])

    def send_line(self, text):
        if self.ser is None:
            raise IOError("port not open")
        self.received.append(text)
        self._fire_line("tx", text)
        if text.lower() == "sim reset":                # not a firmware command: restart the fake robot
            self._fire_line("rx", "OK sim reset")
            self._restart()
            return
        if not self.started:
            return                                     # the firmware ignores commands while starting
        if self.drop_next > 0:
            self.drop_next -= 1
            self._fire_line("rx", "ERR rx")
            return
        for line in self._reply(text):
            self._fire_line("rx", line)

    def _reply(self, text):
        """The firmware replies, as a list of lines."""
        word = text.split(" ")[0]
        if text == "ping":
            return ["PONG"]
        if text == "manual":
            if self.killed:
                return ["ERR killed"]
            self.ctl, self.output, self.manual_ticks = 1, 0, 0
            return ["OK ctl=manual"]
        if text == "balance":
            if self.killed:
                return ["ERR killed"]
            self.ctl, self.output, self.manual_ticks = 0, 0, 0
            return ["OK ctl=balance"]
        if text == "stop":
            self.output, self.manual_ticks = 0, 0
            return ["OK stop"]
        if text == "kill":
            self.killed, self.output, self.manual_ticks = True, 0, 0
            if not self.fallen and self.ctl == 0:
                threading.Thread(target=self._do_fall, args=(3,), daemon=True).start()
            self.fallen = True
            return ["OK kill"]
        if text == "get":
            return [self._cfg_line()]
        if word == "pwm":
            if self.ctl != 1:
                return ["ERR not manual"]
            if self.killed:
                return ["ERR killed"]
            m = re.match(r"^pwm (-?\d+) (-?\d+)$", text)
            if not m:
                return ["ERR value pwm"]
            left, right = int(m.group(1)), int(m.group(2))
            if max(abs(left), abs(right)) > MAX_RAW_PWM:
                return ["ERR range pwm"]
            self.output = (left + right) // 2
            self.manual_ticks = 60
            return ["OK pwm %d %d" % (left, right)]
        if word in ("fwd", "back"):
            if self.ctl != 1:
                return ["ERR not manual"]
            if self.killed:
                return ["ERR killed"]
            try:
                pct = max(0, min(MAX_MANUAL_PCT, int(float(text.split(" ", 1)[1]))))
            except (IndexError, ValueError):
                return ["ERR value " + word]
            self.output = (1 if word == "fwd" else -1) * pct * (999 - self.params["minpwm"]) // 100
            self.manual_ticks = 60
            return ["OK %s %d" % (word, pct)]
        m = re.match(r"^(kp|ki|kd|sp|mode|db|minpwm|alpha)=(.*)$", text)
        if m:
            name = m.group(1)
            try:
                value = float(m.group(2))
            except ValueError:
                return ["ERR value " + name]
            low, high = self.RANGES[name]
            if not low <= value <= high:
                return ["ERR range " + name]
            if name in ("mode", "minpwm"):
                self.params[name] = int(value + 0.5)
                shown = "%d" % self.params[name]
            else:
                self.params[name] = value
                shown = ("%.4f" if name == "alpha" else "%.3f") % value
            return ["OK %s=%s" % (name, shown), "EV,%d,%s=%s" % (self.ms(), name, shown)]
        return ["ERR unknown"]


# ---------------------------------------------------------------- event hub (server -> browsers)
class Hub:
    def __init__(self):
        self.clients = []
        self.lock = threading.Lock()

    def subscribe(self):
        q = queue.Queue(maxsize=2000)
        with self.lock:
            self.clients.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)

    def publish(self, message):
        with self.lock:
            for q in self.clients:
                try:
                    q.put_nowait(message)
                except queue.Full:
                    pass                               # a stuck browser must not block the server


# ---------------------------------------------------------------- the app (state + rules)
class App:
    def __init__(self, link, web_port, token, default_serial_port=DEFAULT_SERIAL_PORT, save_dir=recorder.SAVE_DIR):
        self.link = link
        self.web_port = web_port
        self.token = token
        self.default_serial_port = default_serial_port
        self.hub = Hub()
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.rec = recorder.Recorder(save_dir)         # automatic run files
        self.rec_lock = threading.Lock()               # the recorder is fed from several threads
        self.rec.listeners.append(self.hub.publish)    # run / cfg / fall / summary events go to the page
        self.robot = "offline"                         # offline|booting|calibrating|ready|stale
        self.rx_count = 0
        self.data_count = 0
        self.rows_buf = []                             # D samples waiting for the next "data" batch
        self.last_rx = None
        self.ping_sent = None
        self.rtt_ms = None
        self.drive_times = collections.deque()
        self.pending = None                            # command waiting for a reply (for the retry)
        link.line_callbacks.append(self.on_line)
        link.status_callbacks.append(self.on_status)
        for loop in (self._stats_loop, self._retry_loop, self._data_loop):
            threading.Thread(target=loop, daemon=True).start()

    def ms(self):
        return int((time.time() - self.t0) * 1000)

    # -- robot state
    def set_robot(self, state):
        if state != self.robot:
            self.robot = state
            self.publish_status()

    def status_message(self):
        return {"t": "status", "connected": self.link.is_open(), "port": self.link.port,
                "baud": self.link.baud, "robot": self.robot}

    def publish_status(self):
        self.hub.publish(self.status_message())

    def on_status(self, connected, port, baud):
        with self.lock:
            self.last_rx = None
            self.pending = None
        if not connected:
            with self.rec_lock:
                self.rec.on_disconnect()               # closes a running run with end_reason DISCONNECT
        self.robot = "offline"
        self.publish_status()

    # -- lines from the link
    def on_line(self, direction, text):
        now = time.time()
        if direction == "tx":
            if text == "ping":
                self.ping_sent = now
            with self.rec_lock:
                self.rec.feed_tx(text)
            self.hub.publish({"t": "line", "dir": "tx", "text": text, "ms": self.ms()})
            return
        if not self.link.is_open():
            return                                     # a last line from a port that was just closed
        with self.lock:
            self.rx_count += 1
            self.last_rx = now
            if text.startswith("D,"):
                self.data_count += 1
        with self.rec_lock:
            self.rec.feed_line(text)                   # never raises
        # robot state from the firmware lines
        if text.startswith("BOOT"):
            self.set_robot("booting")
        elif text.startswith("RUN_START"):
            self.set_robot("calibrating")
        elif text.startswith("DATA_START") or text.startswith("HB,"):
            self.set_robot("ready")
        elif self.robot in ("offline", "stale") and text.startswith("D,"):
            self.set_robot("ready")                    # connected while the robot was already running
        elif self.robot == "stale":
            self.set_robot("ready")
        if text.startswith("D,"):
            self._add_row(text)
            return                                     # counted, not forwarded (50 Hz would flood the console)
        if text.startswith("PONG") and self.ping_sent:
            self.rtt_ms = round((now - self.ping_sent) * 1000)
            self.ping_sent = None
        # any real reply ends the retry wait ("ERR rx" means the line was damaged: keep waiting)
        if self.pending and re.match(r"^(OK|PONG|CFG|ERR (?!rx))", text):
            self.pending = None
        self.hub.publish({"t": "line", "dir": "rx", "text": text, "ms": self.ms()})

    def _add_row(self, text):
        """D,ms,angle,acc,gyro,error,p,i,d,out -> a row for the live plot (garbage is ignored)."""
        try:
            parts = text.split(",")
            if len(parts) == 10:
                self.rows_buf.append([int(parts[1])] + [float(x) for x in parts[2:10]])
        except ValueError:
            pass

    # -- background loops
    def _stats_loop(self):
        while True:
            time.sleep(1.0)
            with self.lock:
                rx, data, self.rx_count, self.data_count = self.rx_count, self.data_count, 0, 0
                age = None if self.last_rx is None else round((time.time() - self.last_rx) * 1000)
            if self.robot == "ready" and age is not None and age > STALE_AFTER_S * 1000:
                self.set_robot("stale")
            self.hub.publish({"t": "stats", "rx_per_s": rx, "data_per_s": data, "age_ms": age,
                              "rtt_ms": self.rtt_ms})
            with self.rec_lock:
                info = self.rec.run_info()
            self.hub.publish(info)                     # elapsed time of the run

    def _data_loop(self):
        """One "data" event every 100 ms with all D samples of that time."""
        while True:
            time.sleep(DATA_BATCH_S)
            rows, self.rows_buf = self.rows_buf, []
            if rows:
                self.hub.publish({"t": "data", "rows": rows})

    def _retry_loop(self):
        while True:
            time.sleep(0.1)
            p = self.pending
            if p and time.time() - p["sent"] > RETRY_AFTER_S:
                if p["tries"] >= MAX_RETRIES:
                    self.pending = None
                    continue
                p["tries"] += 1
                p["sent"] = time.time()
                try:
                    self.link.send_line(p["text"])
                except Exception:
                    self.pending = None

    # -- commands from the browser. Returns (http status, json answer).
    def handle_cmd(self, text):
        if not isinstance(text, str):
            return 400, {"error": "text must be a string"}
        text = text.strip()
        if not text or len(text) > MAX_CMD_LEN:
            return 400, {"error": "empty or longer than %d characters" % MAX_CMD_LEN}
        if not all(0x20 <= ord(c) <= 0x7E for c in text):
            return 400, {"error": "printable ascii only, one line"}
        word = text.split(" ")[0]
        is_drive = word in ("fwd", "back", "pwm")
        if is_drive:
            if word == "pwm":
                m = re.match(r"^pwm (-?\d{1,3}) (-?\d{1,3})$", text)
                if not m:
                    return 400, {"error": "use: pwm L R"}
                clamp = lambda v: max(-MAX_RAW_PWM, min(MAX_RAW_PWM, int(v)))
                text = "pwm %d %d" % (clamp(m.group(1)), clamp(m.group(2)))      # raw PWM cap
            else:
                m = re.match(r"^(fwd|back) (\d{1,3})$", text)
                if not m:
                    return 400, {"error": "use: fwd N or back N"}
                text = "%s %d" % (m.group(1), min(int(m.group(2)), MAX_MANUAL_PCT))   # speed cap
            now = time.time()
            while self.drive_times and now - self.drive_times[0] > 1.0:
                self.drive_times.popleft()
            if len(self.drive_times) >= MAX_DRIVE_PER_S:
                return 429, {"error": "drive limit %d per second" % MAX_DRIVE_PER_S}
            self.drive_times.append(now)
        if text not in ("stop", "kill") and self.robot != "ready":
            return 409, {"error": "robot is %s, wait for ready" % self.robot}
        if not is_drive and text not in ("stop", "ping"):
            self.pending = {"text": text, "sent": time.time(), "tries": 0}     # before sending: a fast reply must find it
        try:
            self.link.send_line(text)
        except Exception as error:
            self.pending = None
            return 409, {"error": "not connected (%s)" % error}
        return 200, {"ok": True, "sent": text}

    def stop_if_open(self):
        """Browser stream closed: make sure the robot is not left driving."""
        if self.link.is_open():
            for _ in range(3):
                try:
                    self.link.send_line("stop")
                except Exception:
                    break
                time.sleep(0.02)

    # -- run files
    def set_note(self, run, note):
        """run None: note for the next run header. run N: edit the note of the last finished run."""
        if not isinstance(note, str) or len(note) > 200 or not all(0x20 <= ord(c) <= 0x7E for c in note):
            return 400, {"error": "note: printable ascii, at most 200 characters"}
        with self.rec_lock:
            if run is None:
                self.rec.note = note
            elif self.rec.last_summary is not None and run == self.rec.last_summary["run"]:
                self.rec.edit_note(note)
            else:
                return 404, {"error": "no finished run %s" % run}
        return 200, {"ok": True}

    def set_volts(self, value):
        if not isinstance(value, str) or not re.match(r"^[0-9.]{0,8}$", value):
            return 400, {"error": "volts: digits and a dot only"}
        with self.rec_lock:
            self.rec.supply = value
        return 200, {"ok": True}

    def set_test_id(self, text):
        """Test id: written into the run file as '# EV t_ms=.. test=<id>', nothing is sent to the robot."""
        if not isinstance(text, str) or not re.match(r"^[A-Za-z0-9_.: -]{0,40}$", text):
            return 400, {"error": "test id: letters, digits and _ . : - space, at most 40"}
        with self.rec_lock:
            self.rec.set_test_id(text)
        return 200, {"ok": True}

    def mark(self, name, value):
        """A tap during the push recovery test: '# EV t_ms=.. tap=light1' in the run file. The sim gets a kick."""
        if name != "tap" or not isinstance(value, str) or not re.match(r"^[a-z]{3,8}[0-9]$", value):
            return 400, {"error": "mark: tap=<light|firm><digit>"}
        with self.rec_lock:
            self.rec.annotate(name, value)
        if hasattr(self.link, "disturb"):
            self.link.disturb(value)
        return 200, {"ok": True}

    def add_test_result(self, body):
        """POST /test-result {"test":"T3","step":"..","fields":{..},"numbers":{..}} -> a row in tests_log.csv
        and a '# RESULT ...' comment line in the run file."""
        test, step = body.get("test"), body.get("step", "")
        fields, numbers = body.get("fields") or {}, body.get("numbers") or {}
        printable = lambda v, n: isinstance(v, str) and len(v) <= n and all(0x20 <= ord(c) <= 0x7E for c in v)
        if not isinstance(test, str) or not re.match(r"^T[0-9]$", test) or not printable(step, 60):
            return 400, {"error": "test must be T0..T9, step printable ascii (max 60)"}
        if not isinstance(fields, dict) or len(fields) > 20 or not isinstance(numbers, dict):
            return 400, {"error": "fields: at most 20 key/value pairs"}
        clean = {}
        for k, v in fields.items():
            v = str(v)
            if not re.match(r"^[A-Za-z0-9_]{1,30}$", k) or not printable(v, 80):
                return 400, {"error": "bad field %r" % k}
            clean[k] = v.replace(" ", "_")             # one token per field, so '# RESULT' lines stay easy to parse
        row = {c: "" for c in TEST_LOG_COLUMNS}
        for short, column in NUMBER_COLUMNS.items():
            value = numbers.get(short)
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                row[column] = round(float(value), 3)
        with self.rec_lock:
            rec = self.rec
            row.update({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "run": rec.run_no, "test": test, "step": step,
                        "test_id": rec.test_id, "note": rec.note})
            for name in ("kp", "ki", "kd", "sp", "db", "minpwm", "alpha", "mode"):
                row[name] = "" if rec.settings.get(name) is None else rec.settings[name]
            snap = body.get("settings")                  # settings of the step (sent by the page); else the settings of now
            if isinstance(snap, dict):
                for name in ("kp", "ki", "kd", "sp", "db", "minpwm", "alpha", "mode"):
                    value = snap.get(name)
                    if isinstance(value, (int, float)) and not isinstance(value, bool):
                        row[name] = value
            if printable(body.get("test_id"), 40):
                row["test_id"] = body["test_id"]
            row["fields"] = " ".join("%s=%s" % kv for kv in clean.items())
            rec.write_result(test, step, clean)
        path = os.path.join(self.rec.save_dir, "tests_log.csv")
        new_file = not os.path.exists(path)
        with open(path, "a", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            if new_file:
                writer.writerow(TEST_LOG_COLUMNS)       # the header is written once
            writer.writerow([row[c] for c in TEST_LOG_COLUMNS])
        return 200, {"ok": True}

    def test_results(self, test):
        """Rows of tests_log.csv of one test (newest last, at most 50)."""
        path = os.path.join(self.rec.save_dir, "tests_log.csv")
        if not os.path.exists(path):
            return []
        with open(path, "r", encoding="utf-8", newline="") as f:
            rows = [r for r in csv.DictReader(f) if r.get("test") == test]
        return rows[-50:]

    def runs(self):
        """Last 20 rows of summary.csv, newest first."""
        path = os.path.join(self.rec.save_dir, "summary.csv")
        if not os.path.exists(path):
            return []
        with open(path, "r", encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        return rows[::-1][:20]

    def open_folder(self):
        """Open the run folder in Explorer. The folder is fixed, nothing comes from the client."""
        os.startfile(self.rec.save_dir)


# ---------------------------------------------------------------- HTTP
class Handler(http.server.BaseHTTPRequestHandler):
    server_version = "BalanceBotDash"

    def log_message(self, fmt, *args):                  # keep the terminal quiet
        pass

    @property
    def app(self):
        return self.server.app

    # -- helpers
    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _forbid(self, why):
        self._send(403, {"error": why})
        return False

    def _guard(self, need_token=None):
        """Host / Origin check, then the token. need_token: None, 'header' or 'query'."""
        port = self.app.web_port
        if self.headers.get("Host") not in ("127.0.0.1:%d" % port, "localhost:%d" % port):
            return self._forbid("bad Host")
        origin = self.headers.get("Origin")
        if origin is not None and origin not in ("http://127.0.0.1:%d" % port, "http://localhost:%d" % port):
            return self._forbid("bad Origin")
        if need_token:
            if need_token == "header":
                sent = self.headers.get("X-Token", "")
            else:
                sent = parse_qs(urlparse(self.path).query).get("token", [""])[0]
            if not hmac.compare_digest(sent.encode(), self.app.token.encode()):
                return self._forbid("bad token")
        return True

    def _read_json(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length > 1024:
                return None
            return json.loads(self.rfile.read(length) or b"{}")
        except (ValueError, UnicodeDecodeError):
            return None

    # -- GET
    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            if not self._guard():
                return
            with open(os.path.join(HERE, "index.html"), "r", encoding="utf-8") as f:
                page = f.read()
            config = json.dumps({"token": self.app.token, "port": self.app.default_serial_port,
                                 "baud": DEFAULT_BAUD, "maxPct": MAX_MANUAL_PCT,
                                 "saveDir": self.app.rec.save_dir})
            self._send(200, page.replace("__CONFIG__", config).encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/ports":
            if not self._guard("header"):
                return
            try:
                self._send(200, self.app.link.list_ports())
            except Exception as error:
                self._send(500, {"error": str(error)})
        elif path == "/runs":
            if self._guard("header"):
                self._send(200, self.app.runs())
        elif path == "/test-results":
            if self._guard("header"):
                test = parse_qs(urlparse(self.path).query).get("test", [""])[0]
                if re.match(r"^T[0-9]$", test):
                    self._send(200, self.app.test_results(test))
                else:
                    self._send(400, {"error": "test must be T0..T9"})
        elif path == "/events":
            if self._guard("query"):
                self._events()
        else:
            self._send(404, {"error": "not found"})

    def _events(self):
        """Server-Sent Events stream. When it drops, stop the robot."""
        app = self.app
        q = app.hub.subscribe()
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            # the page starts with the current state: status, run, settings the robot uses
            first = [app.status_message()]
            with app.rec_lock:
                first.append(app.rec.run_info())
                if app.rec.settings.get("kp") is not None:
                    first.append(app.rec._cfg_info())
            for message in first:
                self.wfile.write(("data: %s\n\n" % json.dumps(message)).encode())
            self.wfile.flush()
            idle = 0
            while True:
                try:
                    message = q.get(timeout=0.2)
                except queue.Empty:
                    message = None
                if self._client_gone():
                    break
                if message is not None:
                    self.wfile.write(("data: %s\n\n" % json.dumps(message)).encode())
                    self.wfile.flush()
                else:
                    idle += 1
                    if idle >= 5:                      # keep-alive comment once per second
                        idle = 0
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
        except OSError:
            pass
        finally:
            app.hub.unsubscribe(q)
            app.stop_if_open()

    def _client_gone(self):
        try:
            readable, _, _ = select.select([self.connection], [], [], 0)
            return bool(readable) and self.connection.recv(1, socket.MSG_PEEK) == b""
        except OSError:
            return True

    # -- POST
    def do_POST(self):
        path = urlparse(self.path).path
        if path not in ("/cmd", "/connect", "/disconnect", "/note", "/volts", "/test", "/mark",
                        "/test-result", "/open-folder"):
            return self._send(404, {"error": "not found"})
        body = self._read_json()                        # read the body first, so a 403 reaches the client cleanly
        if not self._guard("header"):
            return
        if not isinstance(body, dict):
            return self._send(400, {"error": "bad JSON"})
        app = self.app
        if path == "/cmd":
            code, answer = app.handle_cmd(body.get("text"))
            self._send(code, answer)
        elif path == "/note":
            code, answer = app.set_note(body.get("run"), body.get("note"))
            self._send(code, answer)
        elif path == "/volts":
            code, answer = app.set_volts(body.get("value"))
            self._send(code, answer)
        elif path == "/test":
            code, answer = app.set_test_id(body.get("id"))
            self._send(code, answer)
        elif path == "/mark":
            code, answer = app.mark(body.get("name"), body.get("value"))
            self._send(code, answer)
        elif path == "/test-result":
            code, answer = app.add_test_result(body)
            self._send(code, answer)
        elif path == "/open-folder":
            try:
                app.open_folder()                       # no argument: nothing from the client is used
                self._send(200, {"ok": True})
            except Exception as error:
                self._send(500, {"error": str(error)})
        elif path == "/connect":
            port, baud = body.get("port"), body.get("baud", DEFAULT_BAUD)
            if not isinstance(port, str) or not re.match(r"^[A-Za-z0-9_./-]{1,64}$", port) \
                    or not isinstance(baud, int) or not 1200 <= baud <= 4000000:
                return self._send(400, {"error": "bad port or baud"})
            try:
                app.link.open(port, baud)
                self._send(200, {"ok": True})
            except Exception as error:
                self._send(500, {"error": str(error)})
        else:
            app.link.close()
            self._send(200, {"ok": True})


class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = False


def make_server(link, web_port=WEB_PORT, token=None, default_serial_port=DEFAULT_SERIAL_PORT,
                save_dir=recorder.SAVE_DIR):
    """Create the server (web_port 0 = any free port, used by the tests)."""
    server = Server((HOST, web_port), Handler)
    server.app = App(link, server.server_address[1], token or secrets.token_urlsafe(24),
                     default_serial_port, save_dir)
    return server


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", action="store_true", help="fake robot, no hardware")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--port", type=int, default=WEB_PORT)
    parser.add_argument("--serial-port", default=DEFAULT_SERIAL_PORT)
    parser.add_argument("--save-dir", default=None, help="folder of the run files (sim: a temp folder)")
    args = parser.parse_args()
    link = SimLink() if args.sim else SerialLink()
    save_dir = args.save_dir or (tempfile.mkdtemp(prefix="dash_sim_") if args.sim else recorder.SAVE_DIR)
    try:
        server = make_server(link, args.port, None, "SIM" if args.sim else args.serial_port, save_dir)
    except OSError as error:
        raise SystemExit("cannot start on port %d (%s). Is the dashboard already running?" % (args.port, error))
    url = "http://%s:%d/" % (HOST, args.port)
    print("Dashboard at", url, "(sim)" if args.sim else "")
    print("Run files go to:", save_dir)
    if not args.no_browser:
        threading.Timer(0.5, webbrowser.open, args=(url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        link.close()                                    # sends stop first


if __name__ == "__main__":
    main()
