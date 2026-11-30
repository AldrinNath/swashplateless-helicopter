"""Serial link to the Teensy: a reader thread puts lines on a queue."""

import queue
import threading
import time
from pathlib import Path

try:
    import serial
    import serial.tools.list_ports
except ImportError:          # the GUI still opens and says what is missing
    serial = None


def list_ports():
    if serial is None:
        return []
    ports = []
    for p in serial.tools.list_ports.comports():
        label = p.device
        if p.description and p.description != "n/a":
            label += f"  ({p.description})"
        ports.append((p.device, label))
    return ports


class SerialLink:
    def __init__(self, port, baud=115200):
        if serial is None:
            raise RuntimeError("pyserial is not installed:  pip install pyserial")
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.lines = queue.Queue()
        self._lock = threading.Lock()
        self._running = True
        self.download_dir = None        # set by download(); file lines go straight to disk
        self._dl = None                 # [file, path, lines, bytes, size, last_progress_time]
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def download(self, name, dest_dir):
        """Ask the Teensy for an SD file; progress arrives as GP / GE / GERR lines."""
        self.download_dir = Path(dest_dir)
        self.send(f"sd get {name}")

    def _download_line(self, raw):
        """Handles the GB / G / GE lines of a file transfer. True = consumed."""
        if raw.startswith(b"G,") and self._dl:
            data = raw[2:].rstrip(b"\r") + b"\n"
            self._dl[0].write(data)
            self._dl[2] += 1
            self._dl[3] += len(data)
            if time.time() - self._dl[5] > 0.2:
                self._dl[5] = time.time()
                self.lines.put(("line", f"GP,{self._dl[1].name},{self._dl[3]},{self._dl[4]}"))
            return True
        if raw.startswith(b"GB,"):
            parts = raw.decode("ascii", "replace").strip().split(",")
            name, size = parts[1], int(parts[2]) if len(parts) > 2 else 0
            folder = self.download_dir or Path.home() / "Downloads"
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / name
            k = 1
            while path.exists():                      # never overwrite an earlier download
                path = folder / f"{Path(name).stem}_{k}{Path(name).suffix}"
                k += 1
            self._dl = [open(path, "wb"), path, 0, 0, size, time.time()]
            self.lines.put(("line", f"GP,{path.name},0,{size}"))
            return True
        if raw.startswith(b"GE,") and self._dl:
            self._dl[0].close()
            self.lines.put(("line", f"GDONE,{self._dl[1]},{self._dl[2]},{self._dl[3]}"))
            self._dl = None
            return True
        return False

    def _reader(self):
        buf = b""
        while self._running:
            try:
                chunk = self.ser.read(65536)
            except Exception as exc:                       # cable pulled
                self.lines.put(("error", str(exc)))
                self._running = False
                break
            if not chunk:
                continue
            buf += chunk
            lines = buf.split(b"\n")
            buf = lines.pop()
            for raw in lines:
                if raw[:1] == b"G" and self._download_line(raw):
                    continue
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.lines.put(("line", line))
        if self._dl:
            self._dl[0].close()
            self._dl = None

    def send(self, cmd):
        with self._lock:
            try:
                self.ser.write((cmd.strip() + "\n").encode("ascii"))
            except Exception as exc:
                self.lines.put(("error", str(exc)))

    def close(self):
        self._running = False
        time.sleep(0.1)
        try:
            self.ser.close()
        except Exception:
            pass
