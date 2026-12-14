"""Ansteuerung des echten Petoi ueber die serielle Schnittstelle (OpenCat).

USB-Kabel oder Bluetooth (erscheint ebenfalls als serieller Port).
Ohne Port laeuft der DryRunRobot, der die Befehle nur ausgibt.
"""
import threading
import time


class PetoiRobot:
    def __init__(self, cfg, port):
        import serial  # pyserial
        self.cfg = cfg
        self.ser = serial.Serial(port, cfg.PETOI_BAUD, timeout=0.1)
        time.sleep(2.0)            # Petoi startet nach dem Verbinden neu
        self.ser.reset_input_buffer()
        self.current = None
        self._busy = False
        self._lock = threading.Lock()
        self.send(cfg.PETOI_COMMANDS["stop"])

    def send(self, token):
        with self._lock:
            self.ser.write((token + "\n").encode())
            self.ser.flush()

    def set_motion(self, cmd):
        if self._busy or cmd == self.current:
            return
        self.current = cmd
        self.send(self.cfg.PETOI_COMMANDS[cmd])

    def start_action(self, name):
        seq = {"grip": self.cfg.GRIP_SEQUENCE, "release": self.cfg.RELEASE_SEQUENCE}[name]
        self._busy = True
        self.current = None

        def run():
            for token, wait in seq:
                self.send(token)
                time.sleep(wait)
            self._busy = False

        threading.Thread(target=run, daemon=True).start()

    def busy(self):
        return self._busy

    def close(self):
        try:
            self.send(self.cfg.PETOI_COMMANDS["stop"])
            time.sleep(0.2)
            self.send("d")         # Ruheposition
        finally:
            self.ser.close()


class DryRunRobot:
    """Gibt die Befehle nur aus (zum Testen der Kamera ohne Petoi)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.current = None
        self._busy_until = 0.0

    def set_motion(self, cmd):
        if cmd != self.current and not self.busy():
            self.current = cmd
            print(f"[DRY-RUN] {cmd} -> {self.cfg.PETOI_COMMANDS[cmd]}")

    def start_action(self, name):
        print(f"[DRY-RUN] Aktion {name}")
        self._busy_until = time.time() + 2.0
        self.current = None

    def busy(self):
        return time.time() < self._busy_until

    def close(self):
        pass
