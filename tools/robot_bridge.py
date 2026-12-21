#!/usr/bin/env python3
"""Subscribe to the kitbot on NT4 and forward snapshots to A* Studio over loopback only."""
import argparse
import base64
from http.client import HTTPConnection, HTTPException
import json
import math
import os
from pathlib import Path
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
TOPIC = "/Kitbot/StudioV1"
DETAIL = "/Kitbot/StudioV2"
FIELD_POSE = "/SmartDashboard/Home/PracticeField/Robot"
V1, V2 = 0x41313031, 0x41313032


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


def current(sample, offset, local_time, pose=None, expected=V1):
    packet = bytes(sample.value)
    if offset is None or not 34 <= len(packet) <= (32768 if expected==V2 else 2048):
        return None
    magic, stamp = struct.unpack_from('>IQ',packet)
    # The publisher sets the NT timestamp to the exact same FPGA time as the payload.
    if magic!=expected or not stamp or abs(sample.serverTime-stamp)>2000:
        return None
    age = local_time + offset - stamp
    if age < 0 or age>=240_000:
        return None
    payload = {"ageUs":age, "packet":base64.b64encode(packet).decode("ascii")}
    if (magic==V1 and packet[20]==1 and packet[21]&1 and pose is not None
            and 0 < pose.serverTime and 0 <= local_time + offset - pose.serverTime < 240_000
            and len(pose.value)==3 and all(math.isfinite(v) for v in pose.value)):
        x,y,deg = pose.value
        if max(abs(x),abs(y))<=10000 and abs(math.radians(deg))<=1e6:
            payload["local"] = {"stamp":pose.serverTime,"x":x,"y":y,"a":math.radians(deg)}
    return stamp, payload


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
    details = instance.getRawTopic(DETAIL)
    rich = details.subscribe("raw", b"", nt.PubSubOptions(periodic=.02))
    local = instance.getDoubleArrayTopic(FIELD_POSE).subscribe([], nt.PubSubOptions(periodic=.05))
    instance.setServer(server)
    instance.startClient4("1086-AStar-Viewer")
    conn = HTTPConnection("127.0.0.1", port, timeout=.25)
    last, connected, retry = 0, False, False
    print(f"Listening to {DETAIL} or {TOPIC} on {server} for http://127.0.0.1:{port}/studio", flush=True)
    try:
        while True:
            try:
                frame = None
                if instance.isConnected():
                    # Do not silently substitute older V1 data if an announced V2 feed goes stale.
                    use_detail = details.exists()
                    sample = (rich if use_detail else subscriber).getAtomic()
                    pose = None if use_detail else local.getAtomic()
                    frame = current(sample, instance.getServerTimeOffset(), nt._now(), pose,
                                    V2 if use_detail else V1)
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
        local.close()
        rich.close()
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
