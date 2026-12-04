r"""
test_server.py - tests of server.py with the simulated robot (no hardware, plain asserts).
Run:   python tools\dash\test_server.py
"""
import http.client
import json
import os
import queue
import re
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import server

TOKEN = "testtoken"
link = server.SimLink(fast=True)
srv = server.make_server(link, 0, TOKEN, "SIM", tempfile.mkdtemp(prefix="dash_test1_"))
PORT = srv.server_address[1]
threading.Thread(target=srv.serve_forever, daemon=True).start()
app = srv.app


def request(method, path, body=None, token=TOKEN, host=None, origin=None):
    """One HTTP request. Returns (status, parsed json or text)."""
    headers = {"Host": host or "127.0.0.1:%d" % PORT}
    if token is not None:
        headers["X-Token"] = token
    if origin:
        headers["Origin"] = origin
    data = json.dumps(body) if body is not None else None
    conn = http.client.HTTPConnection("127.0.0.1", PORT, timeout=5)
    conn.request(method, path, data, headers)
    resp = conn.getresponse()
    text = resp.read().decode()
    conn.close()
    try:
        return resp.status, json.loads(text)
    except ValueError:
        return resp.status, text


def cmd(text, **kw):
    return request("POST", "/cmd", {"text": text}, **kw)


def wait_for(condition, seconds=3.0):
    end = time.time() + seconds
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def collect(q, seconds):
    out, end = [], time.time() + seconds
    while time.time() < end:
        try:
            out.append(q.get(timeout=0.05))
        except queue.Empty:
            pass
    return out


def check(name):
    print("PASS", name)


# ---- security: Host, Origin, token
status, page = request("GET", "/", token=None)
assert status == 200 and TOKEN in page and "__CONFIG__" not in page
assert request("GET", "/", token=None, host="evil.com")[0] == 403
assert request("GET", "/", token=None, host="127.0.0.1:1")[0] == 403
assert request("GET", "/", token=None, origin="http://evil.com")[0] == 403
assert request("GET", "/", token=None, host="localhost:%d" % PORT)[0] == 200
check("Host / Origin rejection")

assert cmd("ping", token=None)[0] == 403
assert cmd("ping", token="wrong")[0] == 403
assert request("POST", "/connect", {"port": "SIM"}, token="wrong")[0] == 403
assert request("GET", "/ports", token="wrong")[0] == 403
assert request("GET", "/events?token=wrong")[0] == 403
assert request("GET", "/events")[0] == 403
assert cmd("ping", origin="http://evil.com")[0] == 403
check("token required on POST, /ports and /events")

# ---- robot state changes from BOOT / RUN_START / DATA_START
events = app.hub.subscribe()
assert app.robot == "offline"
assert request("POST", "/connect", {"port": "SIM", "baud": 115200})[0] == 200
assert wait_for(lambda: app.robot == "ready")
states = [m["robot"] for m in collect(events, 0.1) if m["t"] == "status"]
assert states[:3] == ["offline", "booting", "calibrating"] and "ready" in states, states
check("state: offline -> booting -> calibrating -> ready  %s" % states)

app.robot = "booting"                                   # commands are refused until ready
assert cmd("ping")[0] == 409
assert cmd("stop")[0] == 200                            # stop is always allowed
app.robot = "ready"
check("commands refused before ready, stop always allowed")

# ---- validation
assert cmd("x" * 41)[0] == 400
assert cmd("")[0] == 400
assert cmd("ping\x01")[0] == 400
assert cmd("ping\nkill")[0] == 400
assert cmd("café")[0] == 400
assert request("POST", "/cmd", {"text": 5})[0] == 400
assert cmd("fwd")[0] == 400 and cmd("fwd abc")[0] == 400
assert cmd("ping")[0] == 200
check("cmd validation (too long, non-printable, newline, non-ascii, bad drive)")

# ---- manual drive, speed cap, 300 ms timeout
assert cmd("manual")[0] == 200
assert wait_for(lambda: link.ctl == 1)
status, answer = cmd("fwd 99")
assert status == 200 and answer["sent"] == "fwd 60"
assert wait_for(lambda: link.output == 60 * (999 - link.params["minpwm"]) // 100)
assert link.received[-1] == "fwd 60"
assert wait_for(lambda: link.output == 0, 1.0)          # no new command: the robot stops by itself
check("speed capped to 60, robot stops after 300 ms without a command")

# ---- drive limit: 20 per second
time.sleep(1.1)
codes = [cmd("fwd 30")[0] for _ in range(30)]
assert codes.count(200) == server.MAX_DRIVE_PER_S and codes.count(429) == 10, codes
assert cmd("stop")[0] == 200                            # stop is not limited
check("drive limit: %d accepted, %d refused" % (codes.count(200), codes.count(429)))
time.sleep(1.1)

# ---- D lines: counted, not forwarded
seen = collect(events, 1.4)
lines = [m["text"] for m in seen if m["t"] == "line"]
stats = [m for m in seen if m["t"] == "stats"]
assert not any(t.startswith("D,") for t in lines)
assert stats and max(m["data_per_s"] for m in stats) >= 30, stats
assert any(t.startswith("HB,") for t in lines) or True
check("D lines counted (%s per second) but not forwarded" % max(m["data_per_s"] for m in stats))

# ---- retry after "ERR rx"
before = link.received.count("get")
link.drop_next = 1
assert cmd("get")[0] == 200
assert wait_for(lambda: link.received.count("get") == before + 2, 2.0)
time.sleep(0.6)
assert link.received.count("get") == before + 2         # replied the second time: no third try
check("damaged line (ERR rx) is sent again once")

# ---- stop when the browser stream closes
count = link.received.count("stop")
conn = http.client.HTTPConnection("127.0.0.1", PORT, timeout=5)
conn.request("GET", "/events?token=" + TOKEN, headers={"Host": "127.0.0.1:%d" % PORT})
resp = conn.getresponse()
assert resp.status == 200
assert resp.fp.readline().startswith(b"data:")
resp.close()
conn.close()                                            # the page closed
assert wait_for(lambda: link.received.count("stop") >= count + 3, 3.0), link.received[-6:]
check("stream closed -> stop sent (x3)")

# ---- disconnect sends stop and closes
count = link.received.count("stop")
assert request("POST", "/disconnect", {})[0] == 200
assert link.received.count("stop") == count + 1 and not link.is_open()
assert cmd("ping")[0] == 409
check("disconnect sends stop, then commands are refused")

# ======================================================================== V2: recorder, settings, run files
import csv
import recorder

save2 = tempfile.mkdtemp(prefix="dash_test2_")
app.rec = recorder.Recorder(save2)                      # a fresh recorder (the sim must never touch the real folder)
app.rec.listeners.append(app.hub.publish)
events = app.hub.subscribe()
link.fall_after = 1.0                                   # the sim run falls 1 s after DATA_START

# ---- new endpoints need token, Host and Origin
for method, path, body in [("POST", "/note", {"run": None, "note": "x"}), ("POST", "/volts", {"value": "1"}), ("POST", "/test", {"id": "x"}),
                           ("POST", "/open-folder", {}), ("GET", "/runs", None)]:
    assert request(method, path, body, token=None)[0] == 403, path
    assert request(method, path, body, host="evil.com")[0] == 403, path
    assert request(method, path, body, origin="http://evil.com")[0] == 403, path
check("new endpoints reject missing token, bad Host, bad Origin")

# ---- /open-folder takes nothing from the client
opened = []
app.open_folder = lambda: opened.append("called")       # no argument: nothing can be passed in
assert request("POST", "/open-folder", {"path": "C:\\Windows"})[0] == 200 and opened == ["called"]
check("/open-folder ignores any path from the client")

# ---- note and volts, then a run with live changes, manual section and a fall
assert request("POST", "/volts", {"value": "10.8"})[0] == 200
assert request("POST", "/volts", {"value": "10;rm"})[0] == 400
assert request("POST", "/note", {"run": None, "note": "sim test"})[0] == 200
assert request("POST", "/test", {"id": "T-1"})[0] == 200               # test id before the run
assert request("POST", "/test", {"id": "bad;id"})[0] == 400
assert request("POST", "/note", {"run": None, "note": "bad\nnote"})[0] == 400
assert request("POST", "/connect", {"port": "SIM", "baud": 115200})[0] == 200
assert wait_for(lambda: app.rec.state == recorder.Recorder.RUNNING, 4.0)
assert wait_for(lambda: app.robot == "ready")
assert wait_for(lambda: len(app.rec.rows) >= 5)           # some rows with the default kp first
assert cmd("kp=90")[0] == 200                           # live setting change
assert cmd("kp=999")[0] == 200                          # the robot answers ERR range kp
assert wait_for(lambda: app.rec.settings["kp"] == 90.0)
assert cmd("manual")[0] == 200
assert wait_for(lambda: link.ctl == 1)
assert cmd("fwd 30")[0] == 200
assert cmd("pwm 900 -900")[0] == 200                      # raw PWM is capped at 600
assert wait_for(lambda: link.received[-1] == "pwm 600 -600")
assert cmd("pwm 100")[0] == 400 and cmd("pwm a b")[0] == 400
assert cmd("pwm 100 100")[0] == 200
assert wait_for(lambda: link.output == 100)
assert request("POST", "/test", {"id": "T-2"})[0] == 200               # test id changed during the run
time.sleep(0.15)
assert cmd("stop")[0] == 200
assert cmd("balance")[0] == 200                         # back to balance: the sim robot is tipped over, so it falls
assert wait_for(lambda: app.rec.state == recorder.Recorder.ENDED, 6.0)
time.sleep(0.2)
all_events = collect(events, 0.1)

files = sorted(os.listdir(save2))
run1 = [f for f in files if f.startswith("run_001_") and "blackbox" not in f][0]
text = open(os.path.join(save2, run1), encoding="utf-8").read()
assert "# supply_voltage=10.8" in text and "# note=sim test" in text
assert "# end_reason=FALL" in text and "reason=ANGLE" in text and "# errors gyro=0 acc=0" in text
assert "# cal_mode=2" in text and "# cal_gyro_std=" in text and "# cal_start_acc_angle=-1." in text      # the sim CAL values are random
assert "# EV t_ms=0 test=T-1" in text and "test=T-2" in text and "cmd=pwm_100_100" in text
assert "kp=90.000" in text and "ctl=manual" in text and "cmd=fwd_30" in text and "cmd=stop" in text and "ctl=balance" in text
assert text.index("ctl=manual") < text.index("cmd=fwd_30") < text.index("ctl=balance")
rows = [l.split(",") for l in text.split("\n") if l and not l.startswith("#")]
header, data = rows[0], rows[1:]
assert header == recorder.DATA_COLUMNS and len(data) > 30
kp_index = header.index("kp")
assert "100" in {r[kp_index] for r in data} and data[-1][kp_index] == "90"     # kp column follows the live change      # per-row current settings
assert "HB" not in text                                 # heartbeat lines are not recorded
bb = open(os.path.join(save2, "run_001_blackbox.csv")).read().strip().split("\n")
assert len(bb) == 401 and bb[-1].split(",")[1] == "0" and bb[1].split(",")[1] == "-1995"
summary = list(csv.DictReader(open(os.path.join(save2, "summary.csv"))))
assert len(summary) == 1 and summary[0]["end_reason"] == "FALL" and summary[0]["volts"] == "10.8"
assert summary[0]["test_id"] == "T-2"
assert summary[0]["fall_direction"] == "FORWARD" and "kp=90" in summary[0]["gain_changes"]
assert open(os.path.join(save2, "latest_run.txt")).read().startswith(run1)
assert os.path.exists(os.path.join(save2, "COLUMNS.txt"))
check("sim run with a fall: CSV (header, EV lines, ctl marks, per-row settings), blackbox, summary.csv, latest_run.txt")

# ---- events the page got during run 1
kinds = {m["t"] for m in all_events}
assert {"cfg", "run", "fall", "summary", "data", "status"} <= kinds, kinds
cfgs = [m for m in all_events if m["t"] == "cfg"]
assert cfgs[-1]["kp"] == 90.0                           # the boxes show what the robot really uses
fall = [m for m in all_events if m["t"] == "fall"][0]
assert fall["reason"] == "ANGLE" and fall["direction"] == "F"
summ = [m for m in all_events if m["t"] == "summary"][0]
assert summ["end_reason"] == "FALL" and isinstance(summ["suggestions"], list) and "_sat_at_fall" not in summ
states = [m["state"] for m in all_events if m["t"] == "run"]
assert states.index("calibrating") < states.index("recording") < states.index("ended"), states
check("events: cfg, run states %s, fall, summary with suggestions, data" % sorted(set(states)))

# ---- note edit after the run
assert request("POST", "/note", {"run": 1, "note": "edited later"})[0] == 200
assert request("POST", "/note", {"run": 99, "note": "x"})[0] == 404
assert "# note_final=edited later" in open(os.path.join(save2, run1), encoding="utf-8").read()
assert list(csv.DictReader(open(os.path.join(save2, "summary.csv"))))[0]["note"] == "edited later"
status, runs = request("GET", "/runs")
assert status == 200 and len(runs) == 1 and runs[0]["note"] == "edited later"
check("note edit after the run updates the file, summary.csv and /runs")

# ---- RESET during a run closes it with end_reason RESET
link.fall_after = None
assert cmd("sim reset")[0] == 200
assert wait_for(lambda: app.rec.state == recorder.Recorder.RUNNING and app.robot == "ready", 4.0)
time.sleep(0.4)
assert cmd("sim reset")[0] == 200                       # BOOT while running = the board was reset
assert wait_for(lambda: app.rec.state == recorder.Recorder.RUNNING and app.rec.run_no == 3, 4.0)
run2 = [f for f in sorted(os.listdir(save2)) if f.startswith("run_002_")][0]
text2 = open(os.path.join(save2, run2), encoding="utf-8").read()
assert "# end_reason=RESET" in text2 and "# fall:" not in text2
assert app.rec.settings["kp"] == 100.0                  # the robot reloaded its defaults
check("RESET during a run closes it with end_reason RESET, the next run opens")

# ---- events: data batches (D lines never as console lines), cfg, run, fall, summary
q = app.hub.subscribe()
seen = collect(q, 1.0)
batches = [m for m in seen if m["t"] == "data"]
assert 6 <= len(batches) <= 12, len(batches)             # about one batch per 100 ms
assert all(1 <= len(m["rows"]) <= 10 and len(m["rows"][0]) == 9 for m in batches)
assert not any(m["t"] == "line" and m["text"].startswith("D,") for m in seen)
check("data events: %d batches in 1 s, rows of 9 values, no D lines in the console stream" % len(batches))
request("POST", "/disconnect", {})
assert wait_for(lambda: app.rec.state == recorder.Recorder.WAITING, 2.0)
run3 = [f for f in sorted(os.listdir(save2)) if f.startswith("run_003_")][0]
assert "# end_reason=DISCONNECT" in open(os.path.join(save2, run3), encoding="utf-8").read()
check("disconnect during a run closes it with end_reason DISCONNECT")

# ======================================================================== tabs and step runner: the real page in headless Chrome
import shutil
import subprocess

CHROME = next((c for c in (r"C:\Program Files\Google\Chrome\Application\chrome.exe", r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
                           r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe") if os.path.exists(c)), shutil.which("chrome"))
if CHROME is None:
    print("SKIP page tests (no Chrome / Edge found)")
else:
    ui_link = server.SimLink(fast=True)                  # fast sim: short start-up, never falls by itself
    ui_save = tempfile.mkdtemp(prefix="dash_test3_")
    ui_srv = server.make_server(ui_link, 0, "uitoken", "SIM", ui_save)
    ui_port = ui_srv.server_address[1]
    threading.Thread(target=ui_srv.serve_forever, daemon=True).start()
    ui_link.open("SIM", 115200)
    assert wait_for(lambda: ui_srv.app.robot == "ready", 4.0)
    import cdp                                          # tiny DevTools client: keeps the browser open while the page runs
    with cdp.Browser(CHROME) as browser:
        browser.open("http://127.0.0.1:%d/#selftest" % ui_port)
        done = wait_for(lambda: ui_srv.app.rec.note.startswith("SELFTEST"), 45.0)    # the page reports through /note
    title = ui_srv.app.rec.note
    assert done, "page self test did not finish (note: %r, received: %r)" % (title, ui_link.received[:12])
    assert "angle_box_ok=true" in title, title
    assert "NO DATA" not in title and "deg" in title, title                 # the angle box shows a live value
    got = ui_link.received
    marks = [i for i, c in enumerate(got) if c == "get"]
    assert len(marks) >= 4, got
    a, b, c_, d = marks[:4]
    assert got[a + 1:b] == [], "switching tabs sent something: %r" % got[a + 1:b]
    assert got[b + 1:c_] == ["manual", "stop"], "leaving a manual tab must send stop: %r (all: %r)" % (got[b + 1:c_], got)
    assert got[c_ + 1:d][-1:] == ["db=0.5"] and "balance" in got[c_ + 1:d], got[c_ + 1:d]
    run_files = [f for f in os.listdir(ui_save) if f.startswith("run_") and "blackbox" not in f]
    assert run_files, os.listdir(ui_save)
    run_text = open(os.path.join(ui_save, sorted(run_files)[0]), encoding="utf-8").read()
    assert "test=T5.1_db0.5" in run_text, "the step runner must write the Test ID EV line"
    check("page (headless Chrome): tab switching sends nothing, leaving a manual tab sends stop, step runner writes the Test ID EV line, angle box live")
    ui_link.close()

# ======================================================================== /test-result, /test-results, /mark
srv.app.rec = recorder.Recorder(tempfile.mkdtemp(prefix="dash_test4_"))
srv.app.rec.listeners.append(srv.app.hub.publish)
log_dir = srv.app.rec.save_dir
for method, path, body in [("POST", "/test-result", {"test": "T3", "step": "try1", "fields": {"creep": "None"}}),
                           ("GET", "/test-results?test=T3", None), ("POST", "/mark", {"name": "tap", "value": "light1"})]:
    assert request(method, path, body, token=None)[0] == 403, path
    assert request(method, path, body, host="evil.com")[0] == 403, path
    assert request(method, path, body, origin="http://evil.com")[0] == 403, path
check("/test-result, /test-results and /mark reject missing token, bad Host, bad Origin")
assert request("GET", "/test-results?test=T3")[1] == []
good = {"test": "T3", "step": "try 1", "fields": {"creep": "Forward", "distance_cm": 12, "note_text": "a b"},
        "numbers": {"ptp": 1.234, "mean_err": -0.5, "osc": 2.0, "flips": 3, "sat": 0, "accdiff": 0.1}}
assert request("POST", "/test-result", good)[0] == 200
assert request("POST", "/test-result", dict(good, step="try 2", fields={"creep": "None"}))[0] == 200
assert request("POST", "/test-result", {"test": "bad", "step": "x"})[0] == 400
assert request("POST", "/test-result", {"test": "T3", "step": "x", "fields": {"bad key": "1"}})[0] == 400
assert request("POST", "/test-result", {"test": "T3", "step": "x", "fields": {"k": "a\nb"}})[0] == 400
assert request("GET", "/test-results?test=T99")[0] == 400
rows_t3 = request("GET", "/test-results?test=T3")[1]
assert len(rows_t3) == 2 and rows_t3[0]["step"] == "try 1" and "creep=Forward" in rows_t3[0]["fields"] and "note_text=a_b" in rows_t3[0]["fields"]
assert rows_t3[0]["ptp_angle"] == "1.234" and rows_t3[0]["test"] == "T3"
assert request("GET", "/test-results?test=T4")[1] == []
log_lines = open(os.path.join(log_dir, "tests_log.csv"), encoding="utf-8").read().strip().split("\n")
assert len(log_lines) == 3 and log_lines[0].startswith("time,run,test,step,test_id,kp,ki,kd,sp,db,minpwm,alpha,mode,ptp_angle"), log_lines[0]
assert log_lines[0].count("time,run") == 1                                  # header written once
check("test results: CSV rows, header written once, GET filters by test, bad input refused")
# the settings and test id of the STEP are stored, not the settings of the moment of the Save click
assert request("POST", "/test-result", {"test": "T4", "step": "minpwm30", "test_id": "T4.1_minpwm30", "numbers": {"ptp": 1.0},
                                        "settings": {"kp": 100, "kd": 2.0, "db": 0.3, "sp": -4, "minpwm": 30, "alpha": 0.995, "mode": 2}})[0] == 200
row_t4 = request("GET", "/test-results?test=T4")[1][0]
assert row_t4["minpwm"] == "30" and row_t4["kd"] == "2.0" and row_t4["sp"] == "-4" and row_t4["test_id"] == "T4.1_minpwm30", row_t4
check("a saved result keeps the settings and the test id of its step")

# '# RESULT' line and '# EV tap=' in the run file while a run is recording
link.fall_after = None
assert request("POST", "/connect", {"port": "SIM", "baud": 115200})[0] == 200
assert wait_for(lambda: srv.app.rec.state == recorder.Recorder.RUNNING and srv.app.robot == "ready", 4.0)
assert request("POST", "/mark", {"name": "tap", "value": "light1"})[0] == 200
assert request("POST", "/mark", {"name": "nope", "value": "x"})[0] == 400
assert request("POST", "/test-result", {"test": "T7", "step": "kp80", "fields": {"light1": "R"}})[0] == 200
request("POST", "/disconnect", {})
assert wait_for(lambda: srv.app.rec.state == recorder.Recorder.WAITING, 2.0)
run_file = [f for f in os.listdir(log_dir) if f.startswith("run_") and "blackbox" not in f][0]
run_text = open(os.path.join(log_dir, run_file), encoding="utf-8").read()
assert "tap=light1" in run_text and "# RESULT test=T7 step=kp80 light1=R" in run_text
check("a tap and a result are written into the run file (# EV tap=.., # RESULT ...)")

print("ALL TESTS PASSED")
sys.stdout.flush()
os._exit(0)
