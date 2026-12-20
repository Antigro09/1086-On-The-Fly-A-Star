#!/usr/bin/env python3
"""Local-only end-to-end diagnostic. Requires a Studio server and StudioWireTest WPILOG."""
import argparse
import http.client
import json
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import time
import ntcore
from wpiutil.log import DataLogReader

from robot_bridge import TOPIC


def extract(path):
    reader=DataLogReader(str(path))
    assert reader.isValid()
    topics=set()
    for row in reader:
        if row.isStart():
            topic=row.getStartData()
            if topic.name==TOPIC:
                topics.add(topic.entry)
        elif not row.isControl() and row.getEntry() in topics:
            data=bytearray(row.getRaw())
            if data[21]&32:
                return data
    raise RuntimeError("Expected a real encoded plan fixture")


def run(log, port):
    raw=extract(log)
    client=http.client.HTTPConnection('127.0.0.1',port,timeout=1)
    def poll():
        client.request('GET','/api/studio/robot',headers={"Connection":"close"})
        response=client.getresponse()
        assert response.status==200
        data=json.loads(response.read())
        client.close()
        return data
    assert not poll()['connected'], "Use an isolated local Studio port"
    with tempfile.TemporaryDirectory() as temp:
        nt=ntcore.NetworkTableInstance.create()
        nt.startServer(str(Path(temp)/'isolated.json'),'127.0.0.1')
        pub=nt.getRawTopic(TOPIC).publish("raw",ntcore.PubSubOptions(periodic=.01))
        process=subprocess.Popen([sys.executable, str(Path(__file__).with_name('robot_bridge.py')),
                                  '--server','127.0.0.1','--port',str(port)])
        try:
            for _ in range(160):
                now=ntcore._now()
                struct.pack_into('>QQ',raw,4,now,now+105_000)
                pub.set(bytes(raw),now)
                nt.flush()
                time.sleep(.026)
                state=poll()
                if state['connected'] and state.get('path'):
                    break
            assert state['connected'] and state['mode']=='AUTO' and state['count']==3, state
            assert len(state['path'])>=3 and len(state['balls'])==3, state
            assert abs(state['blocks'][0]['r']-.15)<.001
            time.sleep(.13)
            assert not poll().get('path'), "expired plan remained visible"
            time.sleep(.20)
            assert not poll()['connected'], "lost connection left ghost telemetry"
            # Re-publishing an old packet with a NEW NetworkTables timestamp must not make it fresh.
            pub.set(bytes(raw),ntcore._now())
            nt.flush()
            time.sleep(.1)
            assert not poll()['connected']
            print("PASS local WPILOG → NT4 → loopback → pose, plan, expiry, disconnect, replay rejection.")
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=3)
            pub.close()
            nt.stopServer()
            ntcore.NetworkTableInstance.destroy(nt)
            client.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file',type=Path)
    parser.add_argument('--port',type=int,required=True)
    args=parser.parse_args()
    run(args.file,args.port)
