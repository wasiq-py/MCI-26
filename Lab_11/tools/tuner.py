r"""
tuner.py - live tuning and automatic run recording for the Lab 11 balancing robot.

What it does
  * Reads the serial lines of the robot (see LAB11_NOTES.md, section "Serial protocol").
  * Every RESET of the board (line BOOT) closes the old run and starts a new CSV in SAVE_DIR.
  * Lets you change the gains live (kp=..., ki=..., ...) and has a KILL button.
  * Shows a live plot and a summary + suggestions of the last run.

Run:   python tools\tuner.py
Needs: pip install pyserial matplotlib numpy     (tkinter comes with Python)

The recording logic (class Recorder) does not need a window or a serial port,
so tools\test_parser.py can test it with recorded lines.
"""
import os
import queue
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "dash"))
from recorder import *          # Recorder, constants, helpers (the recording code lives in tools/dash/recorder.py)
from recorder import SAVE_DIR, LIVE_SECONDS, SETTING_NAMES

PORT = "COM7"
BAUD = 115200

# ------------------------------------------------------------------ serial thread
class SerialReader(threading.Thread):
    """Reads lines in the background. Reconnects every second when the port disappears."""

    def __init__(self, line_queue):
        super().__init__(daemon=True)
        self.line_queue = line_queue
        self.serial = None
        self.running = True
        self.connected = False

    def run(self):
        import serial                     # imported here so the tests do not need pyserial
        while self.running:
            try:
                self.serial = serial.Serial(PORT, BAUD, timeout=0.1)
                self.connected = True
                self.line_queue.put(("connected", ""))
                buffer = b""
                while self.running:
                    buffer += self.serial.read(256)
                    while b"\n" in buffer:
                        raw, buffer = buffer.split(b"\n", 1)
                        self.line_queue.put(("line", raw.decode("ascii", errors="ignore")))
            except Exception:
                pass
            if self.connected:
                self.connected = False
                self.line_queue.put(("disconnected", ""))
            if self.serial is not None:
                try:
                    self.serial.close()
                except Exception:
                    pass
            time.sleep(1.0)

    def send(self, text):
        """Send one command line. Returns False if the port is not open."""
        if self.serial is None or not self.connected:
            return False
        try:
            self.serial.write((text.strip() + "\n").encode("ascii"))
            return True
        except Exception:
            return False


# ------------------------------------------------------------------ GUI
def run_gui():
    import tkinter as tk
    from tkinter import ttk
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

    recorder = Recorder(SAVE_DIR)
    line_queue = queue.Queue()
    reader = SerialReader(line_queue)
    reader.start()

    root = tk.Tk()
    root.title("Lab 11 balancing robot - tuner")

    # --- plot
    figure = Figure(figsize=(8, 6), dpi=90)
    ax1 = figure.add_subplot(3, 1, 1)
    ax2 = figure.add_subplot(3, 1, 2, sharex=ax1)
    ax3 = figure.add_subplot(3, 1, 3, sharex=ax1)
    line_angle, = ax1.plot([], [], label="angle")
    line_acc, = ax1.plot([], [], label="acc_angle", alpha=0.6)
    line_gyro, = ax2.plot([], [], color="tab:green")
    line_out, = ax3.plot([], [], color="tab:red")
    ax1.set_ylabel("angle (deg)")
    ax1.legend(loc="upper left", fontsize=8)
    ax2.set_ylabel("gyro (deg/s)")
    ax3.set_ylabel("output")
    ax3.set_xlabel("time (s)")
    for ax in (ax1, ax2, ax3):
        ax.grid(True, alpha=0.3)
    figure.tight_layout()
    canvas = FigureCanvasTkAgg(figure, master=root)
    canvas.get_tk_widget().grid(row=0, column=0, rowspan=3, sticky="nsew")

    # --- right side
    side = ttk.Frame(root, padding=6)
    side.grid(row=0, column=1, sticky="n")

    status_var = tk.StringVar(value="disconnected")
    info_var = tk.StringVar(value="")
    reply_var = tk.StringVar(value="")
    ttk.Label(side, textvariable=status_var, font=("Segoe UI", 11, "bold"), wraplength=330).pack(anchor="w")
    ttk.Label(side, textvariable=info_var).pack(anchor="w")
    ttk.Label(side, textvariable=reply_var, foreground="#555").pack(anchor="w")

    entries = {}
    box = ttk.LabelFrame(side, text="Settings (shows what the robot uses)", padding=6)
    box.pack(fill="x", pady=6)

    def send_command(command, tries_left=2):
        """Send a command. If the robot does not answer in 0.4 s, send it again (a byte can be lost
        while the control loop runs; the robot throws damaged lines away, so repeating is safe)."""
        if not reader.send(command):
            reply_var.set("not connected")
            return
        recorder.last_reply = ""

        def check():
            if recorder.last_reply:
                reply_var.set("%s -> %s" % (command, recorder.last_reply))
            elif tries_left > 0:
                send_command(command, tries_left - 1)
            else:
                reply_var.set("%s -> no answer" % command)

        root.after(400, check)

    def send_one(name):
        text = entries[name].get().strip()
        if text:
            send_command("%s=%s" % (name, text))

    for index, name in enumerate(SETTING_NAMES):
        ttk.Label(box, text=name, width=7).grid(row=index, column=0, sticky="w")
        entry = ttk.Entry(box, width=10)
        entry.grid(row=index, column=1)
        entry.bind("<Return>", lambda event, n=name: send_one(n))
        ttk.Button(box, text="Send", width=6, command=lambda n=name: send_one(n)).grid(row=index, column=2)
        entries[name] = entry

    def send_all():
        for index, name in enumerate(SETTING_NAMES):
            root.after(index * 600, lambda n=name: send_one(n))      # one after the other

    buttons = ttk.Frame(box)
    buttons.grid(row=len(SETTING_NAMES), column=0, columnspan=3, pady=4)
    ttk.Button(buttons, text="Send all", command=send_all).pack(side="left", padx=2)
    ttk.Button(buttons, text="Get", command=lambda: send_command("get")).pack(side="left", padx=2)

    tk.Button(side, text="KILL", bg="#cc0000", fg="white", font=("Segoe UI", 18, "bold"),
              command=lambda: send_command("kill")).pack(fill="x", pady=6)

    meta = ttk.LabelFrame(side, text="Run info", padding=6)
    meta.pack(fill="x")
    ttk.Label(meta, text="supply (V)").grid(row=0, column=0, sticky="w")
    volts_entry = ttk.Entry(meta, width=12)
    volts_entry.grid(row=0, column=1)
    ttk.Label(meta, text="note").grid(row=1, column=0, sticky="w")
    note_entry = ttk.Entry(meta, width=32)
    note_entry.grid(row=1, column=1)

    def apply_note(event=None):
        recorder.supply = volts_entry.get().strip()
        recorder.edit_note(note_entry.get().strip())
        show_summary()

    ttk.Button(meta, text="Save note", command=apply_note).grid(row=2, column=1, sticky="e")

    last = ttk.LabelFrame(side, text="Last run", padding=6)
    last.pack(fill="x", pady=6)
    summary_var = tk.StringVar(value="no finished run yet")
    ttk.Label(last, textvariable=summary_var, font=("Consolas", 9), justify="left").pack(anchor="w")
    suggestion_var = tk.StringVar(value="")
    ttk.Label(last, textvariable=suggestion_var, foreground="#a05000", wraplength=330,
              justify="left").pack(anchor="w", pady=4)
    ttk.Button(side, text="Open folder",
               command=lambda: os.startfile(SAVE_DIR)).pack(anchor="w")

    def show_summary():
        s = recorder.last_summary
        if not s:
            return

        def g(name, digits=2):
            v = s.get(name, "")
            return ("%.*f" % (digits, v)) if isinstance(v, float) else str(v)

        summary_var.set(
            "run %s  %s s  end=%s\nfall=%s %s tip=%s\nmean=%s std=%s max=%s p2p=%s\n"
            "freq=%s Hz  sat=%s %%  flips=%s /s\nmean|out|=%s  gyro_rms=%s  errors=%s/%s" % (
                s["run"], g("duration_s"), s["end_reason"], s["fall_reason"] or "-", s["fall_direction"],
                g("tip_angle"), g("mean_angle"), g("std_angle"), g("max_abs_angle"), g("p2p_angle"),
                g("osc_freq_hz"), g("pct_saturated", 1), g("sign_flips_per_s", 1),
                g("mean_abs_output", 0), g("gyro_rms", 1), s["errors_gyro"], s["errors_acc"]))
        suggestion_var.set("Suggestion:\n" + "\n".join(recorder.last_suggestions)
                           if recorder.last_suggestions else "Suggestion: none")

    def process_queue():
        previous_state = recorder.state
        while True:
            try:
                kind, text = line_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "line":
                recorder.feed_line(text)
            elif kind == "disconnected":
                recorder.on_disconnect()
            elif kind == "connected":
                recorder.state = Recorder.WAITING if recorder.state != Recorder.RUNNING else recorder.state
        if recorder.state == Recorder.ENDED and previous_state != Recorder.ENDED:
            show_summary()

    def refresh_entries():
        if recorder.settings_changed:
            recorder.settings_changed = False
            focus = root.focus_get()
            for name in SETTING_NAMES:
                value = recorder.settings[name]
                if value is not None and entries[name] is not focus:
                    entries[name].delete(0, "end")
                    entries[name].insert(0, "%g" % value)

    def tick():
        process_queue()
        recorder.supply = volts_entry.get().strip()
        if recorder.state != Recorder.ENDED:
            recorder.note = note_entry.get().strip()

        if not reader.connected:
            status_var.set("disconnected (%s) - retrying" % PORT)
        elif recorder.state == Recorder.WAITING:
            status_var.set("connected - press RESET and hold the robot")
        elif recorder.state == Recorder.CALIBRATING:
            status_var.set("CALIBRATING - hold the robot still")
        elif recorder.state == Recorder.RUNNING:
            status_var.set("RUNNING")
        else:
            status_var.set("ENDED - press RESET for the next run")
        info_var.set("run %s   t = %.1f s" % (recorder.run_no or "-", recorder.last_t_ms / 1000.0))
        refresh_entries()

        if recorder.live:
            data = np.array(recorder.live)
            t = data[:, 0]
            line_angle.set_data(t, data[:, 1])
            line_acc.set_data(t, data[:, 2])
            line_gyro.set_data(t, data[:, 3])
            line_out.set_data(t, data[:, 4])
            ax1.set_xlim(max(0, t[-1] - LIVE_SECONDS), max(LIVE_SECONDS, t[-1]))
            for ax in (ax1, ax2, ax3):
                ax.relim()
                ax.autoscale_view(scalex=False)
            canvas.draw_idle()
        root.after(100, tick)

    root.columnconfigure(0, weight=1)
    root.rowconfigure(0, weight=1)
    tick()

    def on_close():
        reader.running = False
        recorder.on_disconnect()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    run_gui()
