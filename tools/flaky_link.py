#!/usr/bin/env python
"""A TCP relay that can be cut, standing in for a telemetry radio.

Point the GCS at this instead of at SITL and the link can be broken and
restored while the vehicle keeps flying - which is the situation a radio fade
actually creates, and the one thing killing SITL cannot reproduce, because
that stops the aircraft too.

    python tools/flaky_link.py --listen 5799 --target 5762 --cut-after 60 --cut-for 20

Cuts once by default; --repeat cuts every --cut-after seconds. Writes each
transition to stdout so a test can line it up against what the GCS did.
"""
import argparse
import socket
import threading
import time

STATE = {"cut": False, "conns": []}


def pump(src, dst, tag):
    try:
        while True:
            data = src.recv(4096)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.close()
            except OSError:
                pass


def serve(listen_port, target_port):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", listen_port))
    srv.listen(5)
    print(f"[link] relaying 127.0.0.1:{listen_port} -> :{target_port}",
          flush=True)
    while True:
        client, _ = srv.accept()
        if STATE["cut"]:
            client.close()          # link is down: refuse, like a dead radio
            continue
        try:
            up = socket.create_connection(("127.0.0.1", target_port), 5)
        except OSError as e:
            print(f"[link] upstream refused: {e}", flush=True)
            client.close()
            continue
        STATE["conns"] = [c for c in STATE["conns"] if c.fileno() != -1]
        STATE["conns"] += [client, up]
        threading.Thread(target=pump, args=(client, up, "up"),
                         daemon=True).start()
        threading.Thread(target=pump, args=(up, client, "down"),
                         daemon=True).start()
        print("[link] client connected", flush=True)


def cut(seconds):
    STATE["cut"] = True
    print(f"[link] CUT for {seconds}s", flush=True)
    for c in STATE["conns"]:
        try:
            c.close()
        except OSError:
            pass
    STATE["conns"] = []
    time.sleep(seconds)
    STATE["cut"] = False
    print("[link] RESTORED", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--listen", type=int, default=5799)
    ap.add_argument("--target", type=int, default=5762)
    ap.add_argument("--cut-after", type=float, default=0,
                    help="seconds before cutting (0 = never)")
    ap.add_argument("--cut-for", type=float, default=20)
    ap.add_argument("--repeat", action="store_true")
    args = ap.parse_args()

    threading.Thread(target=serve, args=(args.listen, args.target),
                     daemon=True).start()
    if args.cut_after:
        while True:
            time.sleep(args.cut_after)
            cut(args.cut_for)
            if not args.repeat:
                break
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()
