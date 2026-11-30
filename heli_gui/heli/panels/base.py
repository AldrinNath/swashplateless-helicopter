"""Base class for a GUI tab. To add a tab: subclass Panel, then list it in panels/__init__.py."""

from tkinter import ttk


class Panel(ttk.Frame):
    title = "Panel"

    def __init__(self, parent, app):
        super().__init__(parent, padding=6)
        self.app = app
        self.tel = app.tel

    def send(self, cmd):
        self.app.send(cmd)

    # Hooks (all optional)
    def on_line(self, kind, fields, raw):
        """Every non-telemetry line from the firmware. kind = text before the first comma."""

    def on_connect(self, connected):
        """Port opened / closed."""

    def refresh(self):
        """~10 Hz while this tab is visible: update readouts and plots from self.tel."""
