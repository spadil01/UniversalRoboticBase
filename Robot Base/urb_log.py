"""
Status log for the URB robot: every status change is written to a text file,
so a whole session can be read afterwards.

Files go in the logs/ folder next to this file, one per run, e.g.
    logs/2026-12-03_14-02-11_web.log

Each line is one change, with the time:
    14:02:15.482  forward (speeding up) | lift: stopped | source: web

The control scripts start this automatically. Logging problems (e.g. a full
disk) are reported once and never stop the robot.
"""

import datetime
import os
import threading

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


class StatusLog:
    def __init__(self, robot, name, details=""):
        os.makedirs(LOG_DIR, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.path = os.path.join(LOG_DIR, f"{stamp}_{name}.log")
        self._lock = threading.Lock()
        self._last = None
        self._failed = False
        self._file = open(self.path, "a", buffering=1)   # line-buffered: each line saved at once
        self.note(f"=== {name} started {datetime.datetime.now():%Y-%m-%d %H:%M:%S} {details}".rstrip())
        self._write_status(robot.status())
        robot.on_change(self._write_status)

    def _line(self, text):
        with self._lock:
            if self._file is None:
                return
            try:
                self._file.write(f"{datetime.datetime.now():%H:%M:%S.%f}"[:-3] + "  " + text + "\n")
            except OSError as exc:
                if not self._failed:
                    self._failed = True
                    print(f"\nStatus log: can't write to {self.path} ({exc}); continuing without it.")

    def _write_status(self, status):
        text = f"{status['motion']} ({status['phase']}) | lift: {status['lift']} | source: {status['source'] or 'none'}"
        if status.get("estop"):
            text = f"EMERGENCY STOP ({status.get('estop_source') or 'unknown'}) | " + text
        if status.get("estop_button") == "pressed":
            text += " | physical button: PRESSED"
        if text != self._last:                 # only real changes
            self._last = text
            self._line(text)

    def note(self, text):
        """Write a free-text line (e.g. start/stop) to the log."""
        self._line(text)

    def close(self):
        self.note("=== stopped")
        with self._lock:
            f, self._file = self._file, None
        if f is not None:
            try:
                f.close()
            except OSError:
                pass


def start_status_log(robot, name, details=""):
    """Start logging status changes to logs/<date>_<time>_<name>.log.
    Returns the StatusLog (call .close() at the end), or None if the file
    can't be created (the robot works fine without it)."""
    try:
        log = StatusLog(robot, name, details)
    except OSError as exc:
        print(f"Status log could not start ({exc}): running without it.")
        return None
    print(f"Logging status changes to {log.path}")
    return log
