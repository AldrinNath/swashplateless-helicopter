"""Main window: connection bar, state badge, STOP, tabs and console."""

import queue
import time
import tkinter as tk
from tkinter import messagebox, ttk

from .link import SerialLink, list_ports
from .panels import PANELS
from .telemetry import STATE_INFO, Telemetry
from .widgets import BAD, GOOD, OFF, WARN, Lamp, ScrollPage

QUIET_KINDS = {"T", "H", "P", "P_END", "L", "B", "F", "F_END", "GP"}     # not echoed to the console


class HeliApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Heli bring-up")
        # fit the window to the screen (laptops); tabs scroll if content is taller
        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        self.geometry(f"{min(1440, sw - 40)}x{min(920, sh - 90)}+10+10")
        self.minsize(700, 450)
        if sh < 900:
            try:
                self.state("zoomed")              # maximise on small screens (Windows)
            except tk.TclError:
                pass

        self.link = None
        self.tel = Telemetry()
        self.state_name = "-"
        self.last_rx = 0.0

        style = ttk.Style(self)
        if "vista" in style.theme_names():
            style.theme_use("vista")
        style.configure("Stop.TButton", font=("Segoe UI", 12, "bold"), foreground="#b91c1c")

        self._build_top()

        paned = ttk.PanedWindow(self, orient="vertical")
        paned.pack(fill="both", expand=True, padx=6, pady=(0, 6))
        self.notebook = ttk.Notebook(paned)
        self.panels = []
        self.page_panel = {}          # tab page widget name -> panel inside it
        for cls in PANELS:
            page = ScrollPage(self.notebook)       # every tab scrolls on small screens
            panel = cls(page.inner, self)
            panel.pack(fill="both", expand=True)
            self.notebook.add(page, text=cls.title)
            self.page_panel[str(page)] = panel
            self.panels.append(panel)
        paned.add(self.notebook, weight=5)
        paned.add(self._build_console(paned), weight=1)

        self.bind("<Escape>", lambda e: self.stop())
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.refresh_ports()
        self.after(20, self.poll)
        self.after(100, self.refresh)
        self.after(200, self.heartbeat)

    # ---------- layout
    def _build_top(self):
        top = ttk.Frame(self, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=30, state="readonly")
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=4)

        self.badge = tk.Canvas(top, width=26, height=26, highlightthickness=0)
        self.badge_dot = self.badge.create_oval(3, 3, 23, 23, fill=OFF, outline="#374151")
        self.badge.pack(side="left", padx=(20, 4))
        self.state_label = ttk.Label(top, text="DISCONNECTED", font=("Segoe UI", 13, "bold"), width=13)
        self.state_label.pack(side="left")

        self.lamps = {}
        for key, text in (("imu", "IMU"), ("enc", "Encoder"), ("rc", "RC"), ("sd", "SD log")):
            lamp = Lamp(top, text)
            lamp.pack(side="left", padx=6)
            self.lamps[key] = lamp
        self.rpm_label = ttk.Label(top, text="", font=("Consolas", 11))
        self.rpm_label.pack(side="left", padx=10)

        ttk.Button(top, text="STOP (Esc)", style="Stop.TButton", command=self.stop).pack(side="right")
        self.fw_label = ttk.Label(top, text="", foreground="#6b7280")
        self.fw_label.pack(side="right", padx=10)

    def _build_console(self, parent):
        frame = ttk.Frame(parent)
        self.console = tk.Text(frame, height=8, font=("Consolas", 9), wrap="none")
        self.console.tag_configure("err", foreground="#b91c1c")
        self.console.tag_configure("ok", foreground="#15803d")
        self.console.tag_configure("state", foreground="#7c3aed", font=("Consolas", 9, "bold"))
        self.console.tag_configure("me", foreground="#2563eb")
        sb = ttk.Scrollbar(frame, command=self.console.yview)
        self.console.configure(yscrollcommand=sb.set)
        entry_row = ttk.Frame(frame)
        entry_row.pack(side="bottom", fill="x")
        self.cmd_var = tk.StringVar()
        entry = ttk.Entry(entry_row, textvariable=self.cmd_var)
        entry.pack(side="left", fill="x", expand=True)
        entry.bind("<Return>", lambda e: self._send_entry())
        ttk.Button(entry_row, text="Send", command=self._send_entry).pack(side="left", padx=4)
        ttk.Button(entry_row, text="help", command=lambda: self.send("help")).pack(side="left")
        ttk.Button(entry_row, text="status", command=lambda: self.send("status")).pack(side="left", padx=4)
        ttk.Button(entry_row, text="Clear", command=lambda: self.console.delete("1.0", "end")).pack(side="left")
        sb.pack(side="right", fill="y")
        self.console.pack(side="left", fill="both", expand=True)
        return frame

    # ---------- connection
    def refresh_ports(self):
        ports = list_ports()
        self.port_map = {label: dev for dev, label in ports}
        self.port_box["values"] = list(self.port_map)
        if ports and not self.port_var.get():
            teensy = [label for dev, label in ports if "teensy" in label.lower() or "usb serial" in label.lower()]
            self.port_var.set(teensy[0] if teensy else ports[0][1])

    def toggle_connect(self):
        if self.link:
            self.disconnect()
            return
        label = self.port_var.get()
        if not label:
            messagebox.showwarning("Port", "Choose a serial port first")
            return
        try:
            self.link = SerialLink(self.port_map.get(label, label))
        except Exception as exc:
            messagebox.showerror("Connect", str(exc))
            self.link = None
            return
        self.conn_btn.configure(text="Disconnect")
        self.log(f"Connected to {label}", "ok")
        self.send("gui on")
        for p in self.panels:
            p.on_connect(True)

    def disconnect(self):
        if self.link:
            self.link.send("gui off")
            self.link.close()
        self.link = None
        self.conn_btn.configure(text="Connect")
        self.state_label.configure(text="DISCONNECTED")
        self.badge.itemconfigure(self.badge_dot, fill=OFF)
        if self.tel.record_writer:
            self.tel.stop_recording()
        for p in self.panels:
            p.on_connect(False)

    def send(self, cmd):
        if not self.link:
            self.log("Not connected", "err")
            return
        self.link.send(cmd)
        if cmd != "hb":
            self.log("> " + cmd, "me")

    def _send_entry(self):
        cmd = self.cmd_var.get().strip()
        if cmd:
            self.send(cmd)
            self.cmd_var.set("")

    def stop(self):
        if self.link:
            self.link.send("stop")
            self.log("> stop", "err")

    # ---------- loops
    def heartbeat(self):
        if self.link:
            self.link.send("hb")
        self.after(200, self.heartbeat)

    def poll(self):
        if self.link:
            for _ in range(600):
                try:
                    kind, line = self.link.lines.get_nowait()
                except queue.Empty:
                    break
                if kind == "error":
                    self.log(f"Serial error: {line}", "err")
                    self.disconnect()
                    break
                self.handle_line(line)
        self.after(20, self.poll)

    def handle_line(self, line):
        self.last_rx = time.monotonic()
        head, _, rest = line.partition(",")
        if head == "T":
            self.tel.add(rest.split(","))
            return
        fields = rest.split(",") if rest else []
        if head == "H":
            self.tel.set_header(fields)
        elif head == "V" and len(fields) >= 2:
            self.fw_label.configure(text=f"{fields[0]} v{fields[1]}")
        elif head == "E" and fields and fields[0] == "STATE" and len(fields) >= 2:
            self._show_state(fields[1])
            reason = fields[3] if len(fields) > 3 else ""
            self.log(f"STATE -> {fields[1]}  ({reason})", "state")
            if fields[1] == "FAILSAFE":
                self.bell()
        if head not in QUIET_KINDS and not (head == "E" and fields and fields[0] == "STATE"):
            tag = "err" if head in ("ERR",) or ",FAIL," in line or "refused" in line else ("ok" if head == "OK" else None)
            self.log(line, tag)
        for p in self.panels:
            try:
                p.on_line(head, fields, line)
            except Exception as exc:          # one bad panel must not stop the others
                self.log(f"[{p.title}] {exc}", "err")

    def _show_state(self, name):
        self.state_name = name
        color = STATE_INFO.get(name, (OFF,))[0]
        self.badge.itemconfigure(self.badge_dot, fill=color)
        self.state_label.configure(text=name)

    def refresh(self):
        row = self.tel.latest
        if row and self.link:
            name = self.tel.state_name()
            if name != self.state_name:
                self._show_state(name)
            hz = row.get("imuhz", 0)
            self.lamps["imu"].set(GOOD if 900 < hz < 1100 else (WARN if hz > 0 else BAD))
            self.lamps["enc"].set(GOOD if row.get("encerr", 0) == 0 else WARN)
            self.lamps["rc"].set(GOOD if row.get("rcok") else WARN)
            self.lamps["sd"].set(GOOD if row.get("sdlog") else OFF)
            self.rpm_label.configure(text=f"main {row.get('rpm', 0):5.0f} rpm  cmd {row.get('mainc', 0):4.0f}/{row.get('tailc', 0):4.0f}")
            if time.monotonic() - self.last_rx > 1.0:
                self.state_label.configure(text="NO DATA")
        try:
            current = self.page_panel.get(str(self.notebook.select()))
            if current is not None:
                current.refresh()
        except Exception as exc:
            self.log(f"refresh: {exc}", "err")
        self.after(100, self.refresh)

    def log(self, text, tag=None):
        self.console.insert("end", text + "\n", tag or ())
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 2000:
            self.console.delete("1.0", f"{lines - 2000}.0")
        self.console.see("end")

    def on_close(self):
        if self.tel.record_writer:
            self.tel.stop_recording()
        if self.link:
            self.link.send("stop")
            self.disconnect()
        self.destroy()


def main():
    app = HeliApp()
    app.mainloop()
