"""Live progress line on stderr, redrawn every second from a thread (a sim attempt blocks for minutes):
done/total, %, rate, ETA and the current item. Pure stdlib."""
import sys
import threading
import time


class Progress:
    def __init__(self, total, label="", every_s=1.0, stream=sys.stderr):
        self.total, self.label, self.every_s, self.stream = max(0, int(total)), label, every_s, stream
        self.done, self.note, self.t0 = 0, "", time.time()
        self.paused = False
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def line(self):
        el = time.time() - self.t0
        rate = self.done / el if el > 0 else 0.0
        pct = 100.0 * self.done / self.total if self.total else 100.0
        eta = (self.total - self.done) / rate if rate > 0 else float("nan")
        eta_s = "--:--" if eta != eta else time.strftime("%H:%M:%S", time.gmtime(eta))
        return (f"{self.label} {self.done}/{self.total} {pct:5.1f}% | {rate * 3600:6.1f}/h | "
                f"elapsed {time.strftime('%H:%M:%S', time.gmtime(el))} | ETA {eta_s} | {self.note}")

    def _loop(self):
        while not self._stop.wait(self.every_s):
            if self.paused:      # an input() prompt is on screen
                continue
            self.stream.write("\r\033[K" + self.line()); self.stream.flush()

    def step(self, n=1, note=None):
        self.done += n
        if note is not None:
            self.note = note

    def set_note(self, note):
        self.note = note

    def close(self):
        self._stop.set(); self._th.join(timeout=2)
        self.stream.write("\r\033[K" + self.line() + "\n"); self.stream.flush()
