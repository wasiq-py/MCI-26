r"""
shots.py - screenshots of every tab of the page against the simulator (saved in tools/dash/screens/).
Run:   python tools\dash\shots.py
"""
import os
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cdp
import server

CHROME = next(c for c in (r"C:\Program Files\Google\Chrome\Application\chrome.exe", r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe") if os.path.exists(c))
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "screens")
os.makedirs(OUT, exist_ok=True)

link = server.SimLink(fast=True)                         # fast sim: short start-up, never falls by itself
srv = server.make_server(link, 0, "shots", "SIM", tempfile.mkdtemp(prefix="dash_shots_"))
port = srv.server_address[1]
threading.Thread(target=srv.serve_forever, daemon=True).start()
link.open("SIM", 115200)
while srv.app.robot != "ready":
    time.sleep(0.1)
with cdp.Browser(CHROME) as b:
    b.open("http://127.0.0.1:%d/" % port, width=1300, height=900)
    time.sleep(4)
    for tab in ["setup", "T1", "T2", "T3", "T4", "T5", "T6", "T7", "T8", "T9", "runs", "console"]:
        b.evaluate("showTab(%r)" % tab)
        if tab == "T2":                                  # three resets while the page is open: the table fills
            for _ in range(3):
                link.send_line("sim reset")
                time.sleep(1.2)
        if tab == "T5":                                  # start the first step so the countdown and the Test ID show
            b.evaluate("tabCtx.T5.runner.el.querySelector('button').click()")
        if tab == "T7":                                  # one tap
            b.evaluate("document.querySelectorAll('#tab-T7 .tapgrid button')[0].click()")
        time.sleep(3)
        b.screenshot(os.path.join(OUT, tab + ".png"))
        print("saved", tab)
    # narrow screen: the angle box becomes a bar
    b.open("http://127.0.0.1:%d/?narrow#tab=T3" % port, width=480, height=900)
    time.sleep(4)
    b.screenshot(os.path.join(OUT, "narrow_T3.png"))
    print("saved narrow_T3")
os._exit(0)
