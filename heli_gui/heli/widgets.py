"""Reusable widgets: live matplotlib plot, value readouts, status lamps."""

import math
import tkinter as tk
from tkinter import ttk

import matplotlib

matplotlib.use("TkAgg")

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

COLORS = ["#2563eb", "#dc2626", "#16a34a", "#9333ea", "#ea580c", "#0891b2"]


class ScrollColumn(ttk.Frame):
    """Vertical scrolling column: put widgets in .inner. Mouse wheel scrolls it while the cursor is over it."""

    def __init__(self, parent, **kw):
        super().__init__(parent, **kw)
        self.canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0)
        self.bar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.bar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.bar.pack(side="right", fill="y")
        self.inner.bind("<Configure>", self._fit)
        self.canvas.bind("<Configure>", self._fit)
        self.bind_all("<MouseWheel>", self._wheel, add="+")

    def _fit(self, _event=None):
        # canvas as wide as the content, scroll region = content height
        self.canvas.configure(width=self.inner.winfo_reqwidth(), scrollregion=self.canvas.bbox("all"))
        self.canvas.itemconfigure(self._win, width=max(self.inner.winfo_reqwidth(), self.canvas.winfo_width()))

    def _wheel(self, event):
        # only when the cursor is over this column (or anything inside it)
        try:
            w = self.winfo_containing(event.x_root, event.y_root)
        except (KeyError, tk.TclError):
            return
        while w is not None and w is not self:
            w = w.master
        if w is self and self.inner.winfo_reqheight() > self.canvas.winfo_height():
            self.canvas.yview_scroll(int(-event.delta / 120), "units")


class ScrollPage(ttk.Frame):
    """A whole tab that scrolls both ways when the window is smaller than its content.

    Put the content in .inner (pack it with fill="both", expand=True). On a big
    screen the content is stretched to the window exactly as before; on a small
    one scroll bars appear. Mouse wheel = vertical, Shift + wheel = horizontal.
    The wheel is left alone over widgets that scroll themselves (text boxes,
    lists, tables, inner ScrollColumns).
    """

    _SELF_SCROLLING = (tk.Text, tk.Listbox, ttk.Treeview)

    def __init__(self, parent, **kw):
        super().__init__(parent, **kw)
        self.canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0,
                                yscrollincrement=20, xscrollincrement=20)
        self.vbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.hbar = ttk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
        self.inner = ttk.Frame(self.canvas)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.vbar.set, xscrollcommand=self.hbar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self._last = None
        self._vshown = self._hshown = False
        self.canvas.bind("<Configure>", lambda e: self._fit())
        self.bind_all("<MouseWheel>", self._wheel, add="+")
        self.bind_all("<Shift-MouseWheel>", self._hwheel, add="+")
        self._poll()

    def _poll(self):
        # the content's requested size can change at any time (rows added, text grows)
        if self.winfo_ismapped():
            self._fit()
        self.after(300, self._poll)

    def _fit(self):
        rw, rh = self.inner.winfo_reqwidth(), self.inner.winfo_reqheight()
        cw, ch = self.canvas.winfo_width(), self.canvas.winfo_height()
        if cw <= 1 or ch <= 1:
            return
        key = (rw, rh, cw, ch)
        if key == self._last:
            return
        self._last = key
        w, h = max(rw, cw), max(rh, ch)
        self.canvas.itemconfigure(self._win, width=w, height=h)
        self.canvas.configure(scrollregion=(0, 0, w, h))
        self._show(self.vbar, "_vshown", rh > ch, row=0, column=1, sticky="ns")
        self._show(self.hbar, "_hshown", rw > cw, row=1, column=0, sticky="ew")
        if rh <= ch:
            self.canvas.yview_moveto(0)
        if rw <= cw:
            self.canvas.xview_moveto(0)

    def _show(self, bar, attr, need, **grid):
        if need and not getattr(self, attr):
            bar.grid(**grid)
        elif not need and getattr(self, attr):
            bar.grid_remove()
        setattr(self, attr, need)

    def _target(self, event):
        """True if the wheel event is over this page and not over something that scrolls itself."""
        if not self.winfo_ismapped():
            return False
        try:
            w = self.winfo_containing(event.x_root, event.y_root)
        except (KeyError, tk.TclError):
            return False
        while w is not None and w is not self:
            if isinstance(w, self._SELF_SCROLLING):
                return False
            if isinstance(w, ScrollColumn) and w.inner.winfo_reqheight() > w.canvas.winfo_height():
                return False
            w = w.master
        return w is self

    def _wheel(self, event):
        if self._vshown and self._target(event):
            self.canvas.yview_scroll(int(-event.delta / 120) * 3, "units")

    def _hwheel(self, event):
        if self._hshown and self._target(event):
            self.canvas.xview_scroll(int(-event.delta / 120) * 3, "units")


class LivePlot(ttk.Frame):
    """Stacked time plots. groups = [(title, [(field, label), ...]), ...]"""

    def __init__(self, parent, telemetry, groups, window_s=10.0, height=4.0):
        super().__init__(parent)
        self.tel = telemetry
        self.groups = groups
        self.window_s = window_s
        self.fig = Figure(figsize=(6, height), dpi=90)
        self.fig.subplots_adjust(left=0.1, right=0.98, top=0.95, bottom=0.08, hspace=0.35)
        self.lines = []
        self.axes = []
        for i, (title, series) in enumerate(groups):
            ax = self.fig.add_subplot(len(groups), 1, i + 1)
            ax.set_title(title, fontsize=9, loc="left")
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            for k, (fname, label) in enumerate(series):
                (line,) = ax.plot([], [], color=COLORS[k % len(COLORS)], lw=1.2, label=label)
                self.lines.append((ax, line, fname))
            if len(series) > 1:
                ax.legend(fontsize=7, loc="upper left", ncol=len(series))
            self.axes.append(ax)
        self.canvas = FigureCanvasTkAgg(self.fig, master=self)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

    def update_plot(self):
        t = list(self.tel.history.get("t", []))
        if len(t) < 2:
            return
        t_end = t[-1]
        start = 0
        while start < len(t) and t[start] < t_end - self.window_s:
            start += 1
        ts = [x - t_end for x in t[start:]]
        for ax, line, fname in self.lines:
            ys = list(self.tel.history.get(fname, []))[start:]
            if len(ys) == len(ts):
                line.set_data(ts, ys)
        for ax in self.axes:
            ax.relim()
            ax.autoscale_view()
            ax.set_xlim(-self.window_s, 0)
        self.canvas.draw_idle()


class Readouts(ttk.Frame):
    """Grid of label: value pairs. items = [(key, label, fmt), ...]"""

    def __init__(self, parent, items, columns=2, big=False):
        super().__init__(parent)
        self.vars = {}
        self.fmts = {}
        font = ("Segoe UI", 14, "bold") if big else ("Consolas", 10)
        for i, (key, label, fmt) in enumerate(items):
            r, c = divmod(i, columns)
            ttk.Label(self, text=label).grid(row=r, column=2 * c, sticky="w", padx=(4, 2), pady=1)
            var = tk.StringVar(value="-")
            ttk.Label(self, textvariable=var, font=font, width=12, anchor="e").grid(
                row=r, column=2 * c + 1, sticky="e", padx=(2, 12), pady=1)
            self.vars[key] = var
            self.fmts[key] = fmt

    def set(self, key, value):
        if key not in self.vars:
            return
        try:
            self.vars[key].set(self.fmts[key].format(value))
        except (ValueError, TypeError):
            self.vars[key].set(str(value))

    def update_from(self, row):
        for key in self.vars:
            if key in row:
                self.set(key, row[key])


class Lamp(ttk.Frame):
    """Small coloured dot + text."""

    def __init__(self, parent, text):
        super().__init__(parent)
        self.canvas = tk.Canvas(self, width=14, height=14, highlightthickness=0)
        self.dot = self.canvas.create_oval(2, 2, 12, 12, fill="#9ca3af", outline="")
        self.canvas.pack(side="left")
        self.label = ttk.Label(self, text=text)
        self.label.pack(side="left", padx=(3, 0))

    def set(self, color, text=None):
        self.canvas.itemconfigure(self.dot, fill=color)
        if text is not None:
            self.label.configure(text=text)


GOOD, WARN, BAD, OFF = "#22c55e", "#eab308", "#ef4444", "#9ca3af"


class Horizon(tk.Canvas):
    """Artificial horizon (roll, pitch) with a yaw heading strip."""

    def __init__(self, parent, size=240):
        super().__init__(parent, width=size, height=size + 30, bg="#111827", highlightthickness=0)
        self.size = size

    def draw(self, roll, pitch, yaw):
        s = self.size
        c = s / 2
        self.delete("all")
        px_per_deg = s / 90.0
        r = math.radians(roll)
        # screen y points down: rolling right turns the horizon anticlockwise,
        # pitching up moves it down (towards the ground normal n)
        dx, dy = math.cos(r), -math.sin(r)
        nx, ny = math.sin(r), math.cos(r)
        off = pitch * px_per_deg
        cx, cy = c + nx * off, c + ny * off
        far = s * 2
        a = (cx - dx * far, cy - dy * far)
        b = (cx + dx * far, cy + dy * far)
        ground = [a, b, (b[0] + nx * far, b[1] + ny * far), (a[0] + nx * far, a[1] + ny * far)]
        self.create_rectangle(0, 0, s, s, fill="#38bdf8", outline="")
        self.create_polygon(*[v for pt in ground for v in pt], fill="#a16207", outline="")
        self.create_line(*a, *b, fill="white", width=2)
        # pitch ladder
        for deg in (-20, -10, 10, 20):
            o = (pitch - deg) * px_per_deg
            lx, ly = c + nx * o, c + ny * o
            self.create_line(lx - dx * 25, ly - dy * 25, lx + dx * 25, ly + dy * 25, fill="white")
            self.create_text(lx + dx * 38, ly + dy * 38, text=str(deg), fill="white", font=("Segoe UI", 7))
        # aircraft symbol
        self.create_line(c - 50, c, c - 15, c, fill="#facc15", width=4)
        self.create_line(c + 15, c, c + 50, c, fill="#facc15", width=4)
        self.create_oval(c - 4, c - 4, c + 4, c + 4, fill="#facc15", outline="")
        self.create_text(6, 6, anchor="nw", fill="white", font=("Consolas", 9),
                         text=f"roll {roll:+6.1f}\npitch {pitch:+5.1f}")
        # heading strip
        y0 = s
        self.create_rectangle(0, y0, s, y0 + 30, fill="#1f2937", outline="")
        for d in range(-60, 61, 10):
            hd = (round(yaw / 10) * 10 + d)
            x = c + (hd - yaw) * 2
            if 0 <= x <= s:
                self.create_line(x, y0, x, y0 + (10 if hd % 30 == 0 else 5), fill="white")
                if hd % 30 == 0:
                    self.create_text(x, y0 + 20, text=str(int(hd % 360)), fill="white", font=("Segoe UI", 8))
        self.create_polygon(c - 6, y0, c + 6, y0, c, y0 + 8, fill="#facc15")


class Gauge(tk.Canvas):
    """Round dial (e.g. encoder angle) with a needle."""

    def __init__(self, parent, size=150, label=""):
        super().__init__(parent, width=size, height=size, highlightthickness=0)
        self.size = size
        self.label = label

    def draw(self, angle_deg, text):
        s = self.size
        c = s / 2
        r = s / 2 - 8
        self.delete("all")
        self.create_oval(c - r, c - r, c + r, c + r, outline="#6b7280", width=2)
        for d in range(0, 360, 30):
            a = math.radians(d - 90)
            self.create_line(c + math.cos(a) * (r - 6), c + math.sin(a) * (r - 6),
                             c + math.cos(a) * r, c + math.sin(a) * r, fill="#6b7280")
        a = math.radians(angle_deg - 90)
        self.create_line(c, c, c + math.cos(a) * (r - 10), c + math.sin(a) * (r - 10), fill="#dc2626", width=3)
        self.create_text(c, c + r / 2, text=text, font=("Segoe UI", 10, "bold"))
        self.create_text(c, c - r / 2, text=self.label, font=("Segoe UI", 8))
