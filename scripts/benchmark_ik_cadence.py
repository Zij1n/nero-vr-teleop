"""Offline actual-service/actual-IK benchmark; fake motors, in-memory sockets."""
import argparse
import asyncio
import json
import math
import pathlib
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

ROOT=pathlib.Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT/'tests'),str(ROOT/'scripts')]
import numpy as np
from backend.real_service import RealMotionService
from backend.solver import NeroSolver
from benchmark_dual_control import quaternion
from test_direct_teleop import PipeWebSocket
from test_hardware import make_bridge

async def run(args):
    # This sandbox blocks the event loop's cross-thread socket wakeup. Keep
    # timers active so real worker completions are collected within 1 ms.
    async def wake_loop():
        while True: await asyncio.sleep(.001)
    wake=asyncio.create_task(wake_loop())
    sockets=[];tasks=[];drains=[];records={};bridges=[];times={};source_times=[]
    request=SimpleNamespace(headers={},scheme='http',host='localhost',
                            transport=SimpleNamespace(is_closing=lambda:False))
    for side in ('left','right'):
        solver=NeroSolver();bridge,feedback,sdk=make_bridge(solver)
        bridge.config.update(control_hz=60,ik_hz=args.ik_hz,speed_percent=100)
        seed=np.array([-.13,-1.3,.05,1.8,.05,.25,1.3])
        feedback.q=seed.copy();times[side]=[];records[side]=[]
        def move(q,f=feedback,name=side):
            time.sleep(.0012)
            f.q=np.array(q)
            times[name].append(time.monotonic())
        sdk.move_j=move
        ws=PipeWebSocket();service=RealMotionService(solver,bridge)
        if args.ik_delay_ms:
            original_solve=service.solve
            def delayed_solve(*values,solve=original_solve):
                started=time.perf_counter()
                result=solve(*values)
                time.sleep(max(0,args.ik_delay_ms/1000-(time.perf_counter()-started)))
                result['solve_ms']=1000*(time.perf_counter()-started)
                return result
            service.solve=delayed_solve
        with patch('backend.real_service.web.WebSocketResponse',return_value=ws):
            task=asyncio.create_task(service.websocket(request))
            await ws.state()
        await ws.send('arm');await ws.state(lambda s:s['hardware']['armed'])
        sockets.append((side,ws,solver,seed));tasks.append(task);bridges.append(bridge)
        async def drain(name,socket):
            while not socket.closed:
                state=await socket.outgoing.get()
                if state.get('type')=='error':raise RuntimeError(state)
                if state.get('active'):records[name].append(state)
        drains.append(asyncio.create_task(drain(side,ws)))
    begin=time.monotonic();deadline=begin;seq=1
    while time.monotonic()-begin<args.duration:
        seq+=1;t=time.monotonic()-begin;source_times.append(time.monotonic())
        for side,ws,solver,seed in sockets:
            wave=math.sin(t*1.5)
            q=seed+np.array([.10*wave,.03*(1-math.cos(t)),.05*wave,-.03*(1-math.cos(t)),
                             .05*wave,.03*wave,-.05*(1-math.cos(t))])
            target=solver.fk(q)
            await ws.send('target',seq=seq,position=target[:3,3].tolist(),quaternion=quaternion(target))
        deadline+=1/args.input_hz
        await asyncio.sleep(max(0,deadline-time.monotonic()))
    report={'configured_ik_hz':args.ik_hz,'input_hz':args.input_hz,'duration_s':args.duration,
            'minimum_solve_ms':args.ik_delay_ms,'arms':{}}
    for side,ws,solver,seed in sockets:
        states=records[side];last=states[-1]
        gaps=np.diff(times[side][2:])*1000
        report['arms'][side]={'control_metrics':last['control_metrics'],
          'command_gap_p95_ms':float(np.percentile(gaps,95)),
          'tcp_error_mm':last['position_error']*1000,'states':len(states)}
        await ws.close()
    await asyncio.gather(*tasks)
    for task in drains:task.cancel()
    await asyncio.gather(*drains,return_exceptions=True)
    print(json.dumps(report,indent=2),flush=True)
    if args.output:pathlib.Path(args.output).write_text(json.dumps(report,indent=2)+'\n')
    wake.cancel()
    await asyncio.gather(wake,return_exceptions=True)

parser=argparse.ArgumentParser()
parser.add_argument('--ik-hz',type=int,default=30)
parser.add_argument('--input-hz',type=int,default=45)
parser.add_argument('--duration',type=float,default=6)
parser.add_argument('--ik-delay-ms',type=float,default=0)
parser.add_argument('--output')
args=parser.parse_args()
loop=asyncio.new_event_loop()
asyncio.set_event_loop(loop)
try:loop.run_until_complete(run(args))
finally:
    if loop._default_executor is not None:loop._default_executor.shutdown(wait=True)
    loop.close()
