#!/usr/bin/env python3
"""Subscribe to the kitbot on NT4 and forward snapshots to A* Studio over loopback only."""
import argparse
import base64
from http.client import HTTPConnection, HTTPException
import json
import os
from pathlib import Path
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/Kitbot/StudioV1"


def nt_library():
    try:
        import ntcore
    except ImportError as exc:
        python = ROOT.parent / 'Custom-Vision/.venv/bin/python'
        if python.exists() and str(python)!=sys.executable and not os.getenv("STUDIO_REEXEC"):
            os.execve(str(python), [str(python), str(Path(__file__).resolve()), *sys.argv[1:]],
                      dict(os.environ, STUDIO_REEXEC='1'))
        raise SystemExit(f'{exc}. Use a Python environment with pyntcore installed, e.g. ../Custom-Vision/.venv/bin/python')
    return ntcore


def current(sample, offset, local_time):
    packet = bytes(sample.value)
    if offset is None or not 34 <= len(packet) <= 2048:
        return None
    magic, stamp = struct.unpack_from('>IQ',packet)
    # The publisher sets the NT timestamp to the exact same FPGA time as the payload.
    if magic!=0x41313031 or not stamp or abs(sample.serverTime-stamp)>2000:
        return None
    age = local_time + offset - stamp
    if age < 0 or age>=240_000:
        return None
    return stamp, {"ageUs":age, "packet":base64.b64encode(packet).decode("ascii")}


def send(conn, payload):
    conn.request("POST", "/api/studio/ingest", json.dumps(payload).encode(),
                 {"Content-Type":"application/json"})
    reply = conn.getresponse()
    reply.read(4096)
    conn.close()  # The HTTP server may close an exchange after replying.
    if reply.status != 200:
        raise ValueError(f"Studio rejected snapshot (HTTP {reply.status})")


def run(server, port):
    nt = nt_library()
    instance = nt.NetworkTableInstance.create()
    subscriber = instance.getRawTopic(TOPIC).subscribe("raw", b"", nt.PubSubOptions(periodic=.02))
    instance.setServer(server)
    instance.startClient4("1086-AStar-Viewer")
    conn = HTTPConnection("127.0.0.1", port, timeout=.25)
    last, connected, retry = 0, False, False
    print(f"Listening to {TOPIC} on {server} for http://127.0.0.1:{port}/studio", flush=True)
    try:
        while True:
            try:
                frame = (current(subscriber.getAtomic(), instance.getServerTimeOffset(), nt._now())
                         if instance.isConnected() else None)
                if frame is None:
                    if connected:
                        send(conn, {"clear":True})
                        print("Signal lost or stale. Display cleared.", flush=True)
                    last, connected = 0, False
                elif frame[0]!=last:
                    send(conn, frame[1])
                    if not connected or retry:
                        print("Receiving fresh read-only snapshots.", flush=True)
                    last, connected, retry = frame[0], True, False
            except (OSError, ValueError, HTTPException) as exc:
                conn.close()
                if not retry:
                    print(f"{exc}. Retrying the local viewer.",file=sys.stderr,flush=True)
                retry = True
                time.sleep(.3)
            time.sleep(.01)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if connected:
                send(conn, {"clear":True})
        except Exception:
            pass
        conn.close()
        subscriber.close()
        instance.stopClient()
        nt.NetworkTableInstance.destroy(instance)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--server',required=True,help='NT server, e.g. 10.10.86.2')
    parser.add_argument('--port',type=int,default=8086,help='Studio loopback HTTP port')
    args=parser.parse_args()
    if not 1<=args.port<=65535:
        parser.error('Invalid port')
    run(args.server,args.port)
