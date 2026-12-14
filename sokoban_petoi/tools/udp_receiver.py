"""
Empfaengt die JSON-Nachrichten unserer Kamera (Test der Schnittstelle).
Kann auch an das Taiwan-Team geschickt werden als Beispiel-Empfaenger.

    python tools/udp_receiver.py --port 5005
"""
import argparse
import json
import socket


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5005)
    args = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    print(f"Warte auf Daten an Port {args.port} ... (Strg+C = Ende)")
    while True:
        data, addr = sock.recvfrom(65535)
        msg = json.loads(data.decode())
        objs = ", ".join(f"{o['type']}#{o['id']}=({o['x']:.0f},{o['y']:.0f})" for o in msg["objects"])
        print(f"[{msg['task_state']:>14}] {objs}")


if __name__ == "__main__":
    main()
