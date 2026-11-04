"""Measure the real dual service using simulated feedback and motors only."""
import asyncio
import argparse
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
from aiohttp.test_utils import TestClient, TestServer
from backend.dual import create_dual_app
from backend.hardware import HardwareBridge
from unittest.mock import patch


def quaternion(matrix):
    r=matrix[:3,:3]
    # Pick a stable quaternion component, including orientations near pi.
    candidates=np.array([1+r[0,0]-r[1,1]-r[2,2],1-r[0,0]+r[1,1]-r[2,2],
                         1-r[0,0]-r[1,1]+r[2,2],1+np.trace(r)])
    i=int(np.argmax(candidates));v=np.sqrt(candidates[i])/2;d=4*v
    if i==0:q=[v,(r[0,1]+r[1,0])/d,(r[0,2]+r[2,0])/d,(r[2,1]-r[1,2])/d]
    elif i==1:q=[(r[0,1]+r[1,0])/d,v,(r[1,2]+r[2,1])/d,(r[0,2]-r[2,0])/d]
    elif i==2:q=[(r[0,2]+r[2,0])/d,(r[1,2]+r[2,1])/d,v,(r[1,0]-r[0,1])/d]
    else:q=[(r[2,1]-r[1,2])/d,(r[0,2]-r[2,0])/d,(r[1,0]-r[0,1])/d,v]
    return q


class Feedback:
    def __init__(self,q): self.q=np.array(q,dtype=float)
    def snapshot(self):
        return dict(q=self.q.copy(),joint_age=np.zeros(7),driver_age=np.zeros(7),
            driver_flags=np.full(7,0x40),status_age=0.,
            status=dict(control_mode=1,arm_status=0,motion_mode=1,errors=0),
            gripper=dict(width_m=.08,force_n=0,flags=0x40,mode='width'),gripper_age=0.)
    def start(self): pass
    def close(self): pass


class Motor:
    def __init__(self,bridge): self.bridge=bridge;self.times=[];self.connected=False
    def connect(self): self.connected=True
    def disconnect(self): self.connected=False
    def is_connected(self): return self.connected
    def init_effector(self,name): return self
    def get_firmware(self,**kw):return {'software_version':'1.22'}
    def get_joint_angle_vel_limits(self,joint,**kw):
        v=self.bridge.config['queried_joint_limits'][joint-1]
        return SimpleNamespace(msg=SimpleNamespace(min_angle_limit=v['lower'],max_angle_limit=v['upper']))
    def set_speed_percent(self,x):pass
    def move_j(self,q):
        delay=self.bridge.config.get('benchmark_send_delay_ms',0)/1000
        if delay:time.sleep(delay)
        self.times.append(time.monotonic());self.bridge.feedback.q=np.array(q)
    def move_gripper_m(self,**kw):pass
    def electronic_emergency_stop(self):raise RuntimeError('Simulated emergency stop')


async def run(duration=3, real_identity=False, uncached_identity=False, control_hz=None, moving=False,
              ik_hz=None,input_hz=60,send_delay_ms=0):
    bridges={}
    def start(bridge):
        # Deliberately never start HardwareBridge/PassiveNero or acquire CAN.
        bridge.feedback=Feedback(bridge.config['reset_pose'])
        if control_hz is not None:bridge.config['control_hz']=control_hz
        if ik_hz is not None:bridge.config['ik_hz']=ik_hz
        bridge.config['benchmark_send_delay_ms']=send_delay_ms
        bridge.diagnostics.path=None
        if not real_identity:bridge.identity_issue=lambda:None
        if uncached_identity:
            def identity():
                device=(Path('/sys/class/net')/bridge.config['can_interface']/'device').resolve()
                serials=[(p/'serial').read_text().strip() for p in (device,*device.parents) if (p/'serial').exists()]
                return None if bridge.config['usb_adapter_serial'] in serials else 'Wrong adapter'
            bridge.identity_issue=identity
        bridge.sdk_factory=lambda:Motor(bridge)
        bridges[bridge.side]=bridge
    with patch.object(HardwareBridge,'start',start): app=create_dual_app(allow_motion=True)
    client=TestClient(TestServer(app));await client.start_server()
    sockets={};tasks=[];states={}
    async def drain(ws,side=None):
        async for message in ws:
            if side is not None:
                try:states[side]=message.json()
                except (TypeError,ValueError):pass
    try:
        for side in bridges:
            ws=await client.ws_connect('/ws/'+side);await ws.receive_json();sockets[side]=ws
            await ws.send_json(dict(type='arm',epoch=1,seq=1))
            while not (await ws.receive_json()).get('hardware',{}).get('owned_by_this_client'):pass
            tasks.append(asyncio.create_task(drain(ws,side)))
            observer=await client.ws_connect('/ws/'+side);tasks.append(asyncio.create_task(drain(observer)))
        async def targets():
            seq=1;begin=time.monotonic()
            while time.monotonic()-begin<duration:
                seq+=1
                for side,ws in sockets.items():
                    b=bridges[side]
                    if moving:
                        t=time.monotonic()-begin;wave=np.sin(t*1.5)
                        reference=np.array(b.config['reset_pose'])+np.array([
                            .10*wave,.03*(1-np.cos(t)),.05*wave,-.03*(1-np.cos(t)),
                            .05*wave,.03*wave,-.05*(1-np.cos(t))])
                        target=b.solver.fk(reference)
                    else:
                        target=b.solver.fk(b.feedback.q)
                        target[0,3]+=.0002*np.sin((time.monotonic()-begin)*2)
                    await ws.send_json(dict(type='target',epoch=1,seq=seq,
                        position=target[:3,3].tolist(),quaternion=quaternion(target)))
                await asyncio.sleep(1/input_hz)
        await targets()
        report={}
        for side,b in bridges.items():
            dt=np.diff(b.sdk.times[2:])
            report[side]={'commands':len(dt)+1,'mean_hz':float(1/np.mean(dt)),
                'median_gap_ms':float(np.median(dt)*1000),'p95_gap_ms':float(np.percentile(dt,95)*1000),
                'max_gap_ms':float(np.max(dt)*1000),'stopped':b.last_stop,
                'last_control_metrics':states.get(side,{}).get('control_metrics')}
        print(json.dumps(report,indent=2),flush=True)
    finally:
        for ws in sockets.values():await ws.close()
        for t in tasks:t.cancel()
        await asyncio.gather(*tasks,return_exceptions=True)
        await client.close()

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--real-identity',action='store_true',help='Read host adapter identity; motor commands remain simulated')
    parser.add_argument('--uncached-identity',action='store_true')
    parser.add_argument('--control-hz',type=int)
    parser.add_argument('--ik-hz',type=int)
    parser.add_argument('--input-hz',type=int,default=60)
    parser.add_argument('--send-delay-ms',type=float,default=0)
    parser.add_argument('--moving',action='store_true',help='Use a sustained, reachable moving target')
    parser.add_argument('--duration',type=float,default=3)
    args=parser.parse_args()
    asyncio.run(run(duration=args.duration,real_identity=args.real_identity,uncached_identity=args.uncached_identity,
                    control_hz=args.control_hz,moving=args.moving,ik_hz=args.ik_hz,input_hz=args.input_hz,
                    send_delay_ms=args.send_delay_ms))
