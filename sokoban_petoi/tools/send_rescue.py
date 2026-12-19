"""
Example client for the solver: ask the Petoi to rescue a cylinder.

    python tools/send_rescue.py --from 0,0 --to 2,1
    python tools/send_rescue.py --cylinder 20 --to 2,1 --host 192.168.0.12
    python tools/send_rescue.py --ping

The Petoi side runs:  python petoi_rescue.py --server  (or --sim --server)
The reply is printed as JSON, e.g. {"status": "SUCCESS", "cylinder": 20, ...}
"""
import argparse
import json
import os
import socket
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import config as cfg


def send(msg, host="127.0.0.1", timeout=400.0):
    """Send one command and wait for the reply (rescue can take a few minutes)."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 0))
    sock.settimeout(timeout)
    sock.sendto(json.dumps(msg).encode(), (host, cfg.RESCUE_CMD_PORT))
    data, _ = sock.recvfrom(65535)
    return json.loads(data.decode())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--from", dest="src")
    ap.add_argument("--cylinder", type=int)
    ap.add_argument("--to")
    ap.add_argument("--ping", action="store_true")
    a = ap.parse_args()
    if a.ping:
        msg = {"cmd": "ping"}
    else:
        msg = {"cmd": "rescue", "to": [int(v) for v in a.to.split(",")]}
        if a.src:
            msg["from"] = [int(v) for v in a.src.split(",")]
        if a.cylinder is not None:
            msg["cylinder"] = a.cylinder
    print("->", msg)
    print("<-", send(msg, a.host))


if __name__ == "__main__":
    main()
