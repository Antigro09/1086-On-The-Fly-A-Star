#!/usr/bin/env python3
"""Local-only end-to-end diagnostic. Requires a Studio server and StudioWireTest WPILOG."""
import argparse
import http.client
import json
from pathlib import Path
from types import SimpleNamespace
import signal
import struct
import subprocess
import sys
import tempfile
import time
import ntcore
from wpiutil.log import DataLogReader

from robot_bridge import TOPIC, DETAIL, FIELD_POSE, V1, V2, current


def extract(path, name):
    reader=DataLogReader(str(path))
    assert reader.isValid()
    topics=set()
    for row in reader:
        if row.isStart():
            topic=row.getStartData()
            if topic.name==name:
                topics.add(topic.entry)
        elif not row.isControl() and row.getEntry() in topics:
            data=bytearray(row.getRaw())
            if data[21]&32:
                return data
    raise RuntimeError("Expected a StudioWireTest log containing " + name)


def manual(stamp):
    return struct.pack('>IQQBBBBffB8s',V1,stamp,0,1,1,0,0,0,0,8,b'DISARMED')


def check_clock():
    frame=SimpleNamespace(serverTime=900_000,value=manual(900_000))
    local=SimpleNamespace(serverTime=870_000,value=(.7,-.1,90))
    assert current(frame,None,950_000,local) is None
    assert current(frame,0,899_999,local) is None
    assert current(frame,0,1_140_000,local) is None
    assert current(frame,0,950_000,local,expected=V2) is None
    assert abs(current(frame,0,950_000,local)[1]["local"]["a"]-1.5707963)<.00001
    for ts in (690_000,970_000):
        local.serverTime=ts
        assert "local" not in current(frame,0,950_000,local)[1]
    local.serverTime=900_000
    local.value=(float('nan'),0,1)
    assert "local" not in current(frame,0,950_000,local)[1]
    frame.serverTime+=3000
    assert current(frame,0,950_000) is None


def run(log, port):
    check_clock()
    raw=extract(log,TOPIC)
    rich=extract(log,DETAIL)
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
        pose=nt.getDoubleArrayTopic(FIELD_POSE).publish(ntcore.PubSubOptions(periodic=.01))
        detail=None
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
            for _ in range(40):
                now=ntcore._now()
                pose.set([.25,-.50,90],now)
                pub.set(manual(now),now)
                nt.flush()
                time.sleep(.025)
                state=poll()
                if state.get('odom'):
                    break
            assert state['mode']=='MANUAL' and state['version']==1 and not state['origin']
            assert 'start' not in state and not state['path'] and state['odom']['x']==.25
            assert abs(state['odom']['a']-1.5707963)<.00001
            detail=nt.getRawTopic(DETAIL).publish("raw",ntcore.PubSubOptions(periodic=.01))
            for _ in range(80):
                now=ntcore._now()
                struct.pack_into('>QQ',rich,4,now,now+105_000)
                detail.set(bytes(rich),now)
                pub.set(manual(now),now)
                nt.flush()
                time.sleep(.025)
                state=poll()
                if state.get('comparison'):
                    break
            assert state['version']==2 and state['mode']=='AUTO' and 'odom' not in state
            winner=next(c for c in state['comparison'] if c['id']==state['id'])
            assert winner['status']=='CHECKED' and winner['count']==3 and set(winner['members'])=={1,2,3}
            # An announced but stale V2 must not fall back to a fresh legacy packet.
            for i in range(16):
                now=ntcore._now()
                pub.set(manual(now),now)
                nt.flush()
                time.sleep(.025)
                state=poll()
                if i>=5:
                    assert 'comparison' not in state and not state.get('path')
                if i>=11:
                    assert not state['connected'], state
            print("PASS local WPILOG → NT4 → Studio. V1 odometry, V2 takeover, rankings, expiry, stale replay and disconnect.")
        finally:
            process.send_signal(signal.SIGINT)
            process.wait(timeout=3)
            pub.close()
            pose.close()
            if detail is not None:
                detail.close()
            nt.stopServer()
            ntcore.NetworkTableInstance.destroy(nt)
            client.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file',type=Path)
    parser.add_argument('--port',type=int,required=True)
    args=parser.parse_args()
    run(args.file,args.port)
