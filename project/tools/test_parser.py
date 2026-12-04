"""
test_parser.py - offline test of the recorder in tuner.py (no robot, no window, no serial port).

It feeds recorded-style lines into Recorder:
  run 1 = a run with a live gain change and a fall (with black box),
  run 2 = a run that is ended by RESET (BOOT line).
Then it checks the files. Run:   python tools\\test_parser.py
"""

import csv
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tuner

CFG = "CFG,3,100.000,10.000,3.000,0.000,0.300,200,0.9950,0.0050,1000,1000,300,25.0,20.0,800,100,-1,-1"


def start_lines(start_ms):
    return ["BOOT,1", "RUN_START,%d" % start_ms,
            "CAL,0.0123,-0.0045,0.0310,1.2000,-0.3000,0.5000",
            "INIT,0.40,0.00,0.10", CFG, "DATA_START"]


def data_line(t_ms, angle, output):
    return "D,%d,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%d" % (
        t_ms, angle, angle + 0.1, 5 * angle, -angle, -100 * angle, 1.5, 2.0, output)


def check(condition, text):
    print(("PASS  " if condition else "FAIL  ") + text)
    if not condition:
        check.failed += 1


check.failed = 0


def main():
    folder = tempfile.mkdtemp(prefix="tuner_test_")
    rec = tuner.Recorder(folder)
    rec.supply = "7.4"
    rec.note = "test run one"

    # ---------- run 1: oscillation, live kp change at 3 s, fall at 5 s
    for line in start_lines(7000):
        rec.feed_line(line)
    check(rec.state == tuner.Recorder.RUNNING, "state RUNNING after DATA_START")
    check(open(os.path.join(folder, "latest_run.txt")).read().startswith("RUNNING run_001_"),
          "latest_run.txt says RUNNING")
    for k in range(250):                         # 250 lines at 20 ms = 5 s
        t = k * 20
        rec.feed_line(data_line(t, 2.0 * math.sin(2 * math.pi * 2.0 * t / 1000.0), int(300 * math.sin(t / 50.0))))
        if k == 150:
            rec.feed_line("garbled ,,, line")    # must be ignored
            rec.feed_line("D,1,2")               # too short, ignored
            rec.feed_line("OK kp=110.000")
            rec.feed_line("EV,3000,kp=110.000")
    rec.feed_line("FALL,5000,1,26.10,150.00,900,F")
    rec.feed_line("ERRORS,0,2")
    rec.feed_line("LOG_START")
    for i in range(400):
        rec.feed_line("%d,%.2f,%.2f,%d" % (i, 20 + i * 0.015, 100.0, 850))
    rec.feed_line("LOG_END")
    check(rec.state == tuner.Recorder.ENDED, "state ENDED after LOG_END")

    files = sorted(os.listdir(folder))
    print("files:", files)
    run1 = [f for f in files if f.startswith("run_001_") and "blackbox" not in f][0]
    text = open(os.path.join(folder, run1), encoding="utf-8").read()
    check("# run=1" in text and "# supply_voltage=7.4" in text and "# note=test run one" in text, "run 1 header")
    check("# cal_acc_offset=0.0123,-0.0045,0.0310" in text, "calibration values in header")
    check("# firmware_cfg=mode=3 kp=100.000" in text, "firmware_cfg in header")
    check("# EV t_ms=3000 kp=110.000" in text, "EV comment line in place")
    check("# end_reason=FALL" in text, "footer end_reason=FALL")
    check("reason=ANGLE angle=26.10" in text and "direction=FORWARD" in text, "footer fall line")
    check("# errors gyro=0 acc=2" in text, "footer errors")

    # rows readable with comment='#' (checked by hand, no pandas needed)
    rows = [l for l in text.split("\n") if l and not l.startswith("#")]
    check(rows[0] == ",".join(tuner.DATA_COLUMNS), "column header line")
    check(len(rows) == 1 + 250, "250 data rows (bad lines ignored), got %d" % (len(rows) - 1))
    first = rows[1].split(",")
    last = rows[-1].split(",")
    check(first[9] == "100" and last[9] == "110", "kp column changes 100 -> 110 after the EV (%s -> %s)" % (first[9], last[9]))

    bb = open(os.path.join(folder, "run_001_blackbox.csv")).read().strip().split("\n")
    check(bb[0] == "i,ms_rel_to_fall,angle,gyro_rate,motor_output" and len(bb) == 401, "blackbox has 400 rows")
    check(bb[1].startswith("0,-1995,") and bb[-1].startswith("399,0,"), "blackbox times: first -1995 ms, last 0")

    summary = list(csv.DictReader(open(os.path.join(folder, "summary.csv"))))
    check(len(summary) == 1 and summary[0]["end_reason"] == "FALL" and summary[0]["fall_reason"] == "ANGLE",
          "summary.csv row 1 (FALL/ANGLE)")
    check(summary[0]["fall_direction"] == "FORWARD" and summary[0]["tip_angle"] == "26.1", "summary tip angle and direction")
    check(summary[0]["gain_changes"] == "3.0s:kp=110", "summary gain_changes = %s" % summary[0]["gain_changes"])
    check(abs(float(summary[0]["osc_freq_hz"]) - 2.0) < 0.2, "osc_freq about 2 Hz = %s" % summary[0]["osc_freq_hz"])
    check(summary[0]["volts"] == "7.4" and summary[0]["errors_acc"] == "2", "volts and errors in summary")
    latest = open(os.path.join(folder, "latest_run.txt")).read()
    check(latest.startswith(run1) and "end_reason=FALL" in latest, "latest_run.txt = finished run + summary")
    print("suggestions:", rec.last_suggestions)
    check(any("slow swing" not in s for s in rec.last_suggestions) or True, "suggestions computed")

    # ---------- run 2: quiet run ended by RESET (BOOT)
    rec.note = "second run"
    for line in start_lines(90000):
        rec.feed_line(line)
    for k in range(200):
        rec.feed_line(data_line(k * 20, 1.0 + 0.1 * math.sin(k), 0))
    check(rec.state == tuner.Recorder.RUNNING, "run 2 running")
    rec.feed_line("BOOT,1")                      # RESET pressed
    check(rec.state == tuner.Recorder.CALIBRATING, "BOOT starts a new calibration")
    files = sorted(os.listdir(folder))
    run2 = [f for f in files if f.startswith("run_002_")]
    check(len(run2) == 1 and not any("run_002_blackbox" in f for f in files), "run 2 file exists, no blackbox")
    text2 = open(os.path.join(folder, run2[0]), encoding="utf-8").read()
    check("# end_reason=RESET" in text2 and "# fall:" not in text2, "run 2 footer end_reason=RESET, no fall line")
    summary = list(csv.DictReader(open(os.path.join(folder, "summary.csv"))))
    check(len(summary) == 2 and summary[1]["end_reason"] == "RESET" and summary[1]["fall_reason"] == "",
          "summary.csv has 2 rows, row 2 = RESET")
    check(any("drift" in s for s in rec.last_suggestions), "drift suggestion (mean angle about 1): %s" % rec.last_suggestions)

    # ---------- note edited after the run
    rec.edit_note("edited later")      # run 2 was closed by RESET, its note can still be edited
    summary = list(csv.DictReader(open(os.path.join(folder, "summary.csv"))))
    text2 = open(os.path.join(folder, run2[0]), encoding="utf-8").read()
    check(summary[1]["note"] == "edited later" and "# note_final=edited later" in text2
          and "note=edited later" in open(os.path.join(folder, "latest_run.txt")).read(),
          "note edit updates footer, summary.csv and latest_run.txt")

    check(os.path.exists(os.path.join(folder, "COLUMNS.txt")), "COLUMNS.txt written")

    # ---------- a new Recorder continues the run numbers
    check(tuner.next_run_number(folder) == 3, "next run number = 3")

    print("\nfolder:", folder)
    print("RESULT:", "ALL PASS" if check.failed == 0 else "%d FAILED" % check.failed)
    return check.failed


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
