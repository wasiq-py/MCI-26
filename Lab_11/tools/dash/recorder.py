r"""
recorder.py - the run recorder of the Lab 11 balancing robot (shared by tools/dash/server.py and tools/tuner.py).

Recorder turns the lines of the robot into files in SAVE_DIR: run_NNN_<time>.csv, run_NNN_blackbox.csv,
summary.csv, latest_run.txt, COLUMNS.txt. It needs no window and no serial port.
Feed it with feed_line(text) for every line from the robot. The dashboard also calls feed_tx(text)
for every command it sends, so manual sections are marked in the file.
Listeners: recorder.listeners is a list of fn(dict) called with {"t": "run"|"cfg"|"fall"|"summary", ...}.
"""

import csv
import datetime
import os
import queue
import re
import threading
import time
from collections import deque

import numpy as np

# ------------------------------------------------------------------ settings
SAVE_DIR = r"D:\Balancing_bot_CSV"

SAT_OUTPUT = 800            # |output| at or above this counts as saturated
SKIP_SECONDS = 1.0          # the statistics ignore the first second of a run
LIVE_SECONDS = 10           # length of the live plot window

# Thresholds of the rule-based suggestions (suggestions only, nothing is changed automatically)
THRESH = {
    "fall_fast_s": 3.0,         # a fall earlier than this with saturated output = unstable
    "drift_mean_angle": 0.7,    # |mean angle| above this (degrees) = drift
    "slow_freq_hz": 3.0,        # oscillation slower than this ...
    "slow_p2p_deg": 3.0,        # ... and bigger than this = slow swing
    "fast_freq_hz": 5.0,        # oscillation faster than this = fast jitter
    "fast_flips_per_s": 15.0,   # or more output sign flips than this per second
    "saturated_pct": 20.0,      # more than this percent of the time saturated
}

SETTING_NAMES = ["kp", "ki", "kd", "sp", "mode", "db", "minpwm", "alpha"]
CFG_NAMES = ["mode", "kp", "ki", "kd", "sp", "db", "minpwm", "alpha", "dt", "ramp_step",
             "output_limit", "integral_limit", "fall_angle", "resume_angle", "sat_output",
             "sat_ticks", "motor_sign_right", "motor_sign_left"]
FALL_REASONS = {1: "ANGLE", 2: "SAT", 3: "KILL", 4: "TIMER"}

DATA_COLUMNS = ["t_ms", "angle", "acc_angle", "gyro_rate", "error", "p_term", "i_term",
                "d_term", "output", "kp", "ki", "kd", "sp", "mode", "db", "minpwm", "alpha"]

SUMMARY_COLUMNS = ["run", "start_time", "kp", "ki", "kd", "sp", "mode", "db", "minpwm", "alpha",
                   "volts", "duration_s", "end_reason", "fall_reason", "fall_direction",
                   "tip_angle", "mean_angle", "std_angle", "max_abs_angle", "p2p_angle",
                   "osc_freq_hz", "pct_saturated", "sign_flips_per_s", "mean_abs_output",
                   "gyro_rms", "errors_gyro", "errors_acc", "gain_changes", "note", "test_id"]

COLUMNS_TEXT = """COLUMNS of the run files (Lab 11 balancing robot)

Sign conventions
  angle      positive = robot tilted FORWARD, negative = tilted BACKWARD (degrees)
  output     positive = wheels drive FORWARD, negative = BACKWARD (PWM counts, -999..999)
  gyro_rate  positive = tilting forward (degrees per second)

run_NNN_<date>_<time>.csv  (lines starting with # are comments: use pandas.read_csv(..., comment='#'))
  t_ms       time since RUN_START in milliseconds (the run starts at 0)
  angle      filtered tilt angle, deg (complementary filter)
  acc_angle  tilt angle from the accelerometer only, deg
  gyro_rate  angular rate from the gyroscope, deg/s (offset removed)
  error      setpoint - angle, deg
  p_term     P term of the PID (0 when the PID did not run: fallen or dead band)
  i_term     I term of the PID (same)
  d_term     D term of the PID (same)
  output     motor_output that was really sent to the motors (after sign flip and ramp)
  kp ki kd sp mode db minpwm alpha   the settings that were active at that row
             (sp = setpoint deg, mode 1=PI 2=PD 3=PID, db = dead band deg,
              minpwm = smallest PWM, alpha = weight of the gyro in the filter)
  Comment lines: '# EV t_ms=.. kp=..' = a setting was changed live at that time.
  Header comments of newer runs also have: cal_gyro_std (gyro std x,y,z during calibration, dps),
             cal_start_acc_angle (mean accelerometer tilt during calibration, deg = where the filter starts),
             cal_mode (2 = new calibration without accelerometer offsets, 1 = old way).
             Old files do not have these lines.
  Comment lines: '# EV t_ms=.. test=<id>' = the test id typed in the dashboard (nothing is sent to the robot);
             '# EV t_ms=.. ctl=manual|balance' and 'cmd=fwd_30', 'cmd=pwm_L_R', 'cmd=stop' = manual drive.
  Footer: end_reason, fall details, sensor errors, duration.

run_NNN_blackbox.csv  (only if the robot fell; the last 2 s at 200 Hz)
  i                  sample number, oldest first
  ms_rel_to_fall     time relative to the fall in ms (last sample = 0, earlier = negative)
  angle, gyro_rate, motor_output   as above

summary.csv   one row per finished run (see the header line; stats ignore the first 1 s)
  tip_angle        angle when the robot fell (positive = forward)
  p2p_angle        95th minus 5th percentile of angle
  osc_freq_hz      oscillation frequency from the zero crossings of (angle - mean)
  pct_saturated    percent of samples with |output| >= 800
  sign_flips_per_s how often the output changes sign per second
  gain_changes     live changes during the run, e.g. 18.3s:kp=110
  test_id          the last test id set in the dashboard (empty in old rows)

latest_run.txt   name of the newest run (RUNNING while a run is in progress) and its summary
"""


# ------------------------------------------------------------------ helpers
def to_float(text):
    """Convert text to float, return None if it is not a number."""
    try:
        return float(text)
    except ValueError:
        return None


def fmt(value):
    """Short text of a number for the CSV."""
    if isinstance(value, float):
        return "%g" % value
    return str(value)


def next_run_number(save_dir):
    """Highest run number found in the folder plus one."""
    highest = 0
    if os.path.isdir(save_dir):
        for name in os.listdir(save_dir):
            match = re.match(r"run_(\d+)_", name)
            if match:
                highest = max(highest, int(match.group(1)))
    return highest + 1


def compute_stats(rows):
    """rows = list of dicts with t_ms, angle, gyro_rate, output. Statistics after the first second."""
    stats = {}
    window = [r for r in rows if r["t_ms"] >= SKIP_SECONDS * 1000]
    if len(window) < 10:
        return stats
    t = np.array([r["t_ms"] for r in window]) / 1000.0
    angle = np.array([r["angle"] for r in window])
    gyro = np.array([r["gyro_rate"] for r in window])
    output = np.array([r["output"] for r in window])
    span = t[-1] - t[0]

    mean_angle = float(np.mean(angle))
    stats["mean_angle"] = mean_angle
    stats["std_angle"] = float(np.std(angle))
    stats["max_abs_angle"] = float(np.max(np.abs(angle)))
    stats["p2p_angle"] = float(np.percentile(angle, 95) - np.percentile(angle, 5))

    # Oscillation frequency: count zero crossings of (angle - mean). Two crossings = one period.
    centered = angle - mean_angle
    signs = np.sign(centered)
    signs = signs[signs != 0]
    crossings = int(np.sum(signs[1:] != signs[:-1])) if len(signs) > 1 else 0
    stats["osc_freq_hz"] = crossings / (2.0 * span) if (crossings >= 4 and span > 0) else 0.0

    stats["pct_saturated"] = float(100.0 * np.mean(np.abs(output) >= SAT_OUTPUT))
    stats["mean_abs_output"] = float(np.mean(np.abs(output)))
    stats["gyro_rms"] = float(np.sqrt(np.mean(gyro ** 2)))

    # Sign flips of the output (zeros are skipped)
    nonzero = np.sign(output)
    nonzero = nonzero[nonzero != 0]
    flips = int(np.sum(nonzero[1:] != nonzero[:-1])) if len(nonzero) > 1 else 0
    stats["sign_flips_per_s"] = flips / span if span > 0 else 0.0
    return stats


def make_suggestions(summary):
    """Rule-based text suggestions from a summary dict. Returns a list of strings."""
    out = []
    fell = bool(summary.get("fall_reason"))
    freq = summary.get("osc_freq_hz") or 0.0
    mean_angle = summary.get("mean_angle")
    p2p = summary.get("p2p_angle") or 0.0
    flips = summary.get("sign_flips_per_s") or 0.0
    pct_sat = summary.get("pct_saturated") or 0.0
    duration = summary.get("duration_s") or 0.0

    if fell and duration < THRESH["fall_fast_s"] and summary.get("_sat_at_fall"):
        out.append("unstable: KD or KP too high/too low? check osc_freq (%.1f Hz)" % freq)
    if mean_angle is not None and not fell and abs(mean_angle) > THRESH["drift_mean_angle"]:
        out.append("drift: shift sp by about %+.2f" % mean_angle)
    if 0 < freq < THRESH["slow_freq_hz"] and p2p > THRESH["slow_p2p_deg"]:
        out.append("slow swing: raise KD or lower KP")
    if freq >= THRESH["fast_freq_hz"] or flips > THRESH["fast_flips_per_s"]:
        out.append("fast jitter: lower KD, raise db, lower minpwm")
    if pct_sat > THRESH["saturated_pct"]:
        out.append("output saturating: lower KP or smaller push")
    if (summary.get("errors_gyro") or 0) > 0 or (summary.get("errors_acc") or 0) > 0:
        out.append("sensor read errors: check wiring")
    return out


# ------------------------------------------------------------------ the recorder
class Recorder:
    """Turns the lines of the robot into files. No window and no serial port in here."""

    WAITING = "WAITING"
    CALIBRATING = "CALIBRATING"
    RUNNING = "RUNNING"
    ENDED = "ENDED"

    def __init__(self, save_dir=SAVE_DIR):
        self.save_dir = save_dir
        os.makedirs(save_dir, exist_ok=True)
        self.state = self.WAITING
        self.supply = ""              # typed in the GUI
        self.note = ""                # typed in the GUI
        self.last_reply = ""          # last OK/ERR/PONG line
        self.last_summary = None      # summary dict of the last finished run
        self.finished_file = ""       # file name of the last finished run
        self.last_suggestions = []
        self.settings = {name: None for name in SETTING_NAMES}   # what the robot really uses
        self.live = deque(maxlen=LIVE_SECONDS * 50 + 100)         # rows for the live plot
        self.settings_changed = False  # GUI refreshes its boxes when this is True
        self.run_no = 0
        self.listeners = []           # fn(dict): the dashboard server subscribes here
        self.test_id = ""             # last test id typed in the dashboard (kept between runs)
        self._write_columns_file()
        self._reset_run()

    # ---- state of one run
    def _reset_run(self):
        self.file = None
        self.file_name = ""
        self.rows = []                # dicts: t_ms, angle, gyro_rate, output
        self.events = []              # (t_ms, name, value)
        self.cal = None
        self.init = None
        self.cal_extra = None         # gyro_std_x,y,z, start_acc_angle, cal_mode (newer firmware)
        self.cfg = None
        self.fall = None
        self.errors = (0, 0)
        self.blackbox = []
        self.in_blackbox = False
        self.start_time = None
        self.last_flush = time.time()
        self.pending_run_start = False
        self.last_t_ms = 0
        self.saturated_at_fall = False

    def _write_columns_file(self):
        path = os.path.join(self.save_dir, "COLUMNS.txt")
        old = ""
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                old = f.read()
        if old != COLUMNS_TEXT:
            with open(path, "w", encoding="utf-8") as f:
                f.write(COLUMNS_TEXT)
        self._upgrade_summary(os.path.join(self.save_dir, "summary.csv"))

    def _upgrade_summary(self, path):
        """An older summary.csv without the newest columns gets the new header (old rows are padded)."""
        if not os.path.exists(path):
            return
        with open(path, "r", encoding="utf-8", newline="") as f:
            table = list(csv.reader(f))
        if not table or table[0] == SUMMARY_COLUMNS:
            return
        old_header = table[0]
        rows = []
        for cells in table[1:]:
            known = dict(zip(old_header, cells))
            rows.append([known.get(name, "") for name in SUMMARY_COLUMNS])
        with open(path, "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(SUMMARY_COLUMNS)
            writer.writerows(rows)

    def write_result(self, test, step, fields):
        """'# RESULT test=.. step=.. key=value ..' into the open run file (the run CSV stays self-contained)."""
        if self.state == self.RUNNING and self.file is not None:
            parts = ["test=%s" % test, "step=%s" % step.replace(" ", "_")] + ["%s=%s" % kv for kv in fields.items()]
            self.file.write("# RESULT %s\n" % " ".join(parts))

    def set_test_id(self, text):
        """Test id typed in the dashboard: stored, and marked in the run file. Nothing goes to the robot."""
        self.test_id = text
        self.annotate("test", text)

    # ---- events for listeners (never let a listener break the recording)
    def _emit(self, message):
        for fn in list(self.listeners):
            try:
                fn(message)
            except Exception as error:
                print("recorder listener error:", error)

    def run_info(self):
        """State of the run as a dict (sent to the page as the "run" event)."""
        names = {self.WAITING: "idle", self.CALIBRATING: "calibrating", self.RUNNING: "recording", self.ENDED: "ended"}
        return {"t": "run", "state": names[self.state], "n": self.run_no,
                "file": self.file_name or self.finished_file,
                "elapsed_s": round(self.last_t_ms / 1000.0, 1) if self.state == self.RUNNING else 0}

    def _set_state(self, state):
        self.state = state
        self._emit(self.run_info())

    def _cfg_info(self):
        info = {"t": "cfg"}
        info.update(self.settings)
        return info

    def annotate(self, name, value_text):
        """Write a '# EV t_ms=.. name=value' comment line into the open run (live changes, ctl mode, commands)."""
        if self.state == self.RUNNING and self.file is not None:
            self.file.write("# EV t_ms=%d %s=%s\n" % (self.last_t_ms, name, value_text))

    def feed_tx(self, text):
        """The dashboard calls this for every command it sends: drive commands are marked in the run file."""
        try:
            if text.split(" ")[0] in ("fwd", "back", "pwm", "stop"):
                self.annotate("cmd", text.replace(" ", "_"))
        except Exception as error:
            print("feed_tx error:", error)

    # ---- one line from the robot
    def feed_line(self, line):
        """Handle one text line. Bad lines are ignored, this never raises."""
        try:
            self._feed(line.strip())
        except Exception as error:      # a garbled line must never stop the program
            self.last_reply = "bad line ignored (%s)" % error

    def _feed(self, line):
        if not line:
            return
        parts = line.split(",")
        key = parts[0]

        if key == "BOOT":
            if self.state == self.RUNNING:
                self.end_run("RESET")
            self._reset_run()
            self._set_state(self.CALIBRATING)
        elif key == "RUN_START":
            if self.state == self.RUNNING:          # BOOT was missed: close the old run first
                self.end_run("RESET")
            self._reset_run()
            self.pending_run_start = True
            self._set_state(self.CALIBRATING)
        elif key == "CAL" and len(parts) in (7, 12):
            self.cal = [float(x) for x in parts[1:7]]
            if len(parts) == 12:                    # newer firmware: std x,y,z, start angle, cal mode
                self.cal_extra = [float(x) for x in parts[7:12]]
        elif key == "INIT" and len(parts) == 4:
            self.init = [float(x) for x in parts[1:4]]
        elif key == "CFG":
            self._handle_cfg(parts)
        elif key == "DATA_START":
            if self.pending_run_start:
                self._open_run()
        elif key == "D":
            self._handle_data(parts)
        elif key == "EV":
            self._handle_event(parts)
        elif key == "FALL" and len(parts) == 7:
            if self.state == self.RUNNING:
                self.fall = {"t_ms": int(parts[1]), "reason": int(parts[2]),
                             "angle": float(parts[3]), "gyro": float(parts[4]),
                             "output": int(parts[5]), "dir": parts[6]}
                self._emit({"t": "fall", "reason": FALL_REASONS.get(self.fall["reason"], str(self.fall["reason"])),
                            "angle": self.fall["angle"], "direction": self.fall["dir"], "t_ms": self.fall["t_ms"]})
        elif key == "ERRORS" and len(parts) == 3:
            self.errors = (int(parts[1]), int(parts[2]))
        elif key == "LOG_START":
            if self.state == self.RUNNING:
                self.in_blackbox = True
                self.blackbox = []
        elif key == "LOG_END":
            if self.state == self.RUNNING and self.in_blackbox:
                self.in_blackbox = False
                reason = "KILL" if (self.fall and self.fall["reason"] == 3) else "FALL"
                self.end_run(reason)
        elif self.in_blackbox and len(parts) == 4:
            self.blackbox.append((int(parts[0]), float(parts[1]), float(parts[2]), int(parts[3])))
        elif line.startswith("OK ctl="):                 # manual / balance: mark it in the run file
            self.annotate("ctl", line[len("OK ctl="):])
            self.last_reply = line
        elif key in ("PONG",) or line.startswith("OK") or line.startswith("ERR"):
            self.last_reply = line

    def _handle_cfg(self, parts):
        values = parts[1:]
        if len(values) != len(CFG_NAMES):
            return
        self.cfg = dict(zip(CFG_NAMES, values))
        self.last_reply = "CFG received"
        for name in SETTING_NAMES:
            self.settings[name] = to_float(self.cfg[name])
        self.settings_changed = True
        self._emit(self._cfg_info())

    def _handle_event(self, parts):
        # EV,<ms>,name=value
        if len(parts) != 3 or "=" not in parts[2]:
            return
        t_ms = int(parts[1])
        name, value_text = parts[2].split("=", 1)
        value = float(value_text)
        if name in self.settings:
            self.settings[name] = value
            self.settings_changed = True
            self._emit(self._cfg_info())
        if self.state == self.RUNNING:
            self.events.append((t_ms, name, value))
            self.file.write("# EV t_ms=%d %s=%s\n" % (t_ms, name, value_text))

    def _handle_data(self, parts):
        if self.state != self.RUNNING or len(parts) != 10:
            return
        t_ms = int(parts[1])
        values = [float(x) for x in parts[2:10]]
        angle, acc_angle, gyro_rate, error, p, i, d, output = values
        row = {"t_ms": t_ms, "angle": angle, "gyro_rate": gyro_rate, "output": output}
        self.rows.append(row)
        self.last_t_ms = t_ms
        self.live.append((t_ms / 1000.0, angle, acc_angle, gyro_rate, output))
        s = self.settings
        fields = [t_ms, angle, acc_angle, gyro_rate, error, p, i, d, int(output),
                  s["kp"], s["ki"], s["kd"], s["sp"], s["mode"], s["db"], s["minpwm"], s["alpha"]]
        self.file.write(",".join("" if v is None else fmt(v) for v in fields) + "\n")
        if time.time() - self.last_flush > 1.0:       # at least once per second
            self.file.flush()
            self.last_flush = time.time()

    # ---- open a run file
    def _open_run(self):
        self.pending_run_start = False
        self.run_no = next_run_number(self.save_dir)
        self.start_time = datetime.datetime.now()
        stamp = self.start_time.strftime("%Y%m%d_%H%M%S")
        self.file_name = "run_%03d_%s.csv" % (self.run_no, stamp)
        self.file = open(os.path.join(self.save_dir, self.file_name), "w", encoding="utf-8", newline="")
        w = self.file.write
        w("# run=%d\n" % self.run_no)
        w("# start_time=%s\n" % self.start_time.strftime("%Y-%m-%d %H:%M:%S"))
        if self.cfg:
            w("# firmware_cfg=%s\n" % " ".join("%s=%s" % (k, v) for k, v in self.cfg.items()))
        if self.cal:
            w("# cal_acc_offset=%s\n" % ",".join("%.4f" % x for x in self.cal[0:3]))
            w("# cal_gyro_offset=%s\n" % ",".join("%.4f" % x for x in self.cal[3:6]))
            if self.cal_extra:
                w("# cal_gyro_std=%s\n" % ",".join("%.4f" % x for x in self.cal_extra[0:3]))
                w("# cal_start_acc_angle=%.2f\n" % self.cal_extra[3])
                w("# cal_mode=%d\n" % int(self.cal_extra[4]))
        if self.init:
            w("# init_acc_angle=%.2f\n# init_angle=%.2f\n# init_gyro_rate=%.2f\n" % tuple(self.init))
        w("# supply_voltage=%s\n" % self.supply)
        w("# note=%s\n" % self.note)
        w(",".join(DATA_COLUMNS) + "\n")
        if self.test_id:
            w("# EV t_ms=0 test=%s\n" % self.test_id)
        self.file.flush()
        self.live.clear()
        with open(os.path.join(self.save_dir, "latest_run.txt"), "w", encoding="utf-8") as f:
            f.write("RUNNING %s\n" % self.file_name)
        self._set_state(self.RUNNING)

    # ---- close a run
    def end_run(self, end_reason):
        """Write footer, black box, summary row and latest_run.txt."""
        if self.file is None:
            self._set_state(self.ENDED)
            return
        duration = self.last_t_ms / 1000.0
        if self.fall:
            duration = self.fall["t_ms"] / 1000.0
        w = self.file.write
        w("# end_reason=%s\n" % end_reason)
        if self.fall:
            f = self.fall
            w("# fall: t_ms=%d reason=%s angle=%.2f gyro_rate=%.2f output=%d direction=%s\n" % (
                f["t_ms"], FALL_REASONS.get(f["reason"], str(f["reason"])), f["angle"], f["gyro"],
                f["output"], "FORWARD" if f["dir"] == "F" else "BACKWARD"))
        w("# errors gyro=%d acc=%d\n" % self.errors)
        w("# duration_s=%.2f\n" % duration)
        w("# note_final=%s\n" % self.note)
        self.file.close()
        self.file = None

        # black box file
        if self.blackbox:
            n = len(self.blackbox)
            path = os.path.join(self.save_dir, "run_%03d_blackbox.csv" % self.run_no)
            with open(path, "w", encoding="utf-8", newline="") as bf:
                bf.write("i,ms_rel_to_fall,angle,gyro_rate,motor_output\n")
                for index, angle, gyro, output in self.blackbox:
                    bf.write("%d,%d,%.2f,%.2f,%d\n" % (index, (index - (n - 1)) * 5, angle, gyro, output))
            tail = [abs(b[3]) for b in self.blackbox[-100:]]
            self.saturated_at_fall = sum(1 for o in tail if o >= SAT_OUTPUT) > len(tail) / 2

        summary = self._make_summary(end_reason, duration)
        self._append_summary(summary)
        self.last_summary = summary
        self.finished_file = self.file_name
        self.last_suggestions = make_suggestions(summary)
        self._write_latest(summary)
        self.state = self.ENDED
        message = {k: v for k, v in summary.items() if not k.startswith("_")}
        message.update({"t": "summary", "suggestions": self.last_suggestions})
        self._emit(message)
        self._emit(self.run_info())

    def _make_summary(self, end_reason, duration):
        s = self.settings
        row = {"run": self.run_no, "start_time": self.start_time.strftime("%Y-%m-%d %H:%M:%S"),
               "volts": self.supply, "duration_s": round(duration, 2), "end_reason": end_reason,
               "errors_gyro": self.errors[0], "errors_acc": self.errors[1], "note": self.note}
        for name in SETTING_NAMES:
            row[name] = s[name]
        row["fall_reason"] = ""
        row["fall_direction"] = ""
        row["tip_angle"] = ""
        if self.fall:
            row["fall_reason"] = FALL_REASONS.get(self.fall["reason"], str(self.fall["reason"]))
            row["fall_direction"] = "FORWARD" if self.fall["dir"] == "F" else "BACKWARD"
            row["tip_angle"] = self.fall["angle"]
        row.update(compute_stats(self.rows))
        row["test_id"] = self.test_id
        row["gain_changes"] = " ".join("%.1fs:%s=%s" % (t / 1000.0, n, fmt(v)) for t, n, v in self.events)
        row["_sat_at_fall"] = self.saturated_at_fall
        return row

    def _append_summary(self, summary):
        path = os.path.join(self.save_dir, "summary.csv")
        new_file = not os.path.exists(path)
        with open(path, "a", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            if new_file:
                writer.writerow(SUMMARY_COLUMNS)
            writer.writerow(self._summary_cells(summary))

    @staticmethod
    def _summary_cells(summary):
        cells = []
        for name in SUMMARY_COLUMNS:
            value = summary.get(name, "")
            if isinstance(value, float):
                value = round(value, 3)
            cells.append(value)
        return cells

    def _write_latest(self, summary):
        with open(os.path.join(self.save_dir, "latest_run.txt"), "w", encoding="utf-8") as f:
            f.write("%s\n" % self.file_name)
            for name in SUMMARY_COLUMNS:
                f.write("%s=%s\n" % (name, self._summary_cells(summary)[SUMMARY_COLUMNS.index(name)]))

    # ---- called by the GUI
    def on_disconnect(self):
        if self.state == self.RUNNING:
            self.end_run("DISCONNECT")
        self._set_state(self.WAITING)

    def edit_note(self, text):
        """Change the note of the last finished run: footer, summary.csv row and latest_run.txt are updated."""
        self.note = text
        if self.last_summary is None:
            return
        run = self.last_summary["run"]
        self.last_summary["note"] = text

        path = os.path.join(self.save_dir, self.finished_file)      # footer line
        with open(path, "r", encoding="utf-8") as f:
            lines = f.read().split("\n")
        lines = [("# note_final=%s" % text) if l.startswith("# note_final=") else l for l in lines]
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write("\n".join(lines))

        path = os.path.join(self.save_dir, "summary.csv")           # summary row
        with open(path, "r", encoding="utf-8", newline="") as f:
            table = list(csv.reader(f))
        for row in table[1:]:
            if row and row[0] == str(run):
                row[SUMMARY_COLUMNS.index("note")] = text
        with open(path, "w", encoding="utf-8", newline="") as f:
            csv.writer(f).writerows(table)

        self._write_latest(self.last_summary)
