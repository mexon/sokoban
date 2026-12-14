"""
Petoi manuell testen (ohne Kamera) - zum Herausfinden der richtigen Befehle.

    python tools/test_petoi.py --port COM5

Eingaben:
  w / s / a / d   vorwaerts / rueckwaerts / links / rechts (aus config.PETOI_COMMANDS)
  x               stop
  g / r           Greif- / Abstell-Sequenz aus config
  alles andere    wird direkt an den Petoi geschickt (z.B. kwkF, ksit, d, i 0 30)
  q               Ende

Tipp: Messt hier auch die echte Laufgeschwindigkeit und Drehrate
(z.B. 5 s vorwaerts und Strecke messen) und tragt sie in die Evaluation ein.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config as cfg
from robot.petoi import PetoiRobot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=cfg.PETOI_PORT, required=cfg.PETOI_PORT is None)
    args = ap.parse_args()
    robot = PetoiRobot(cfg, args.port)
    keys = {"w": "forward", "s": "backward", "a": "left", "d": "right", "x": "stop"}
    print(__doc__)
    try:
        while True:
            cmd = input("> ").strip()
            if cmd == "q":
                break
            if cmd in keys:
                robot.current = None
                robot.set_motion(keys[cmd])
            elif cmd == "g":
                robot.start_action("grip")
            elif cmd == "r":
                robot.start_action("release")
            elif cmd:
                robot.send(cmd)
            time.sleep(0.1)
            if robot.ser.in_waiting:
                print(robot.ser.read(robot.ser.in_waiting).decode(errors="ignore"))
    finally:
        robot.close()


if __name__ == "__main__":
    main()
