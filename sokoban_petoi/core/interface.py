"""Schnittstelle zum Taiwan-Team: Positionen als JSON ueber UDP senden.

Nachrichtenformat (eine Nachricht pro Sendung):
{
  "t": 1734000000.12,                # Unix-Zeit in s
  "frame": "field_cm",               # Ursprung = Eckmarker 40, Einheit cm
  "objects": [
     {"id": 1,  "type": "petoi",     "x": 50.2, "y": 30.1, "theta": 90.0},
     {"id": 10, "type": "pocketbot", "x": 85.2, "y": 40.1, "theta": 0.0},
     ...
  ],
  "petoi_path": [[x, y], ...],       # aktuell geplanter Pfad des Petoi
  "task_state": "NAV_PICK"
}

Optional kann das Taiwan-Team seinen geplanten Pocketbot-Pfad schicken:
{"id": 10, "path": [[x, y], ...]}   an UDP_LISTEN_PORT
"""
import json
import socket
import time


class UdpPublisher:
    def __init__(self, cfg):
        self.cfg = cfg
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.last = 0.0

    def publish(self, tracker, task, t_sim, now=None):
        now = time.time() if now is None else now
        if now - self.last < 1.0 / self.cfg.UDP_RATE_HZ:
            return
        self.last = now
        objs = [
            {"id": o.id, "type": o.type, "x": round(o.x, 1), "y": round(o.y, 1),
             "theta": round(o.theta, 1), "age": round(t_sim - o.t_seen, 2)}
            for o in tracker.objects.values()
        ]
        msg = {
            "t": round(now, 3),
            "frame": "field_cm",
            "objects": objs,
            "petoi_path": [[round(x, 1), round(y, 1)] for x, y in task.path],
            "task_state": task.state,
        }
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.cfg.UDP_TARGET)
        except OSError:
            pass


class UdpPlanReceiver:
    """Empfaengt optional den geplanten Pfad des Pocketbot (nicht blockierend)."""

    def __init__(self, cfg):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", cfg.UDP_LISTEN_PORT))
        self.sock.setblocking(False)
        self.pocketbot_path = []

    def poll(self):
        try:
            while True:
                data, _ = self.sock.recvfrom(65535)
                msg = json.loads(data.decode())
                if "path" in msg:
                    self.pocketbot_path = [tuple(p) for p in msg["path"]]
        except (BlockingIOError, ValueError):
            pass
        return self.pocketbot_path
