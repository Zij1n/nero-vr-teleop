"""Review then execute the existing bounded recovery for two NERO arms in sequence."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace
from urllib.request import urlopen

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
from backend.dual import PairGuard, DualHardwareBridge, load_station
from backend.solver import NeroSolver
from scripts.recover_joint_limits import make_plan, run_recovery

PLAN=Path('/tmp/nero_dual_recovery_reviewed.json')
RESULT=Path('/tmp/nero_dual_recovery_result.json')
COMMAND=[str(ROOT/'.venv/bin/python'),'serve.py','--mode','real','--port','8445','--allow-motion','--dual']


def health():
    with urlopen('http://127.0.0.1:8445/health',timeout=2) as r:return json.load(r)


def validate_sequence(station, bridges, plans):
    guard=PairGuard(station)
    class FixedFeedback:
        def __init__(self,q):self.q=np.array(q)
        def snapshot(self):return {'q':self.q.copy(),'joint_age':np.zeros(7),
                                  'driver_age':np.zeros(7),'status_age':0}
    for side in ('left','right'):
        guard.bridges[side]=SimpleNamespace(solver=bridges[side].solver,
            feedback=FixedFeedback(plans[side]['q_start']),owner=None,last_command=None)
    for side in ('right','left'):
        plan=plans[side];solver=bridges[side].solver
        if (not set(plan['moving_joints']).issubset({2,4,7}) or
                max(abs(x) for x in plan['change_degrees'])>10):
            raise RuntimeError('Recovery exceeds the previously reviewed movement bounds')
        for q in (np.clip(plan['q_start'],solver.lower,solver.upper),plan['q_goal']):
            reasons=guard.reasons(side,q)
            if reasons:raise RuntimeError('; '.join(reasons))
        guard.bridges[side].feedback.q=np.array(plan['q_goal'])


def stop_server(pid):
    state=health()
    if not state.get('dual') or any(a['armed'] or a['drives_enabled'] is not False or
            not a['feedback_fresh'] for a in state['arms'].values()):
        raise RuntimeError('Both arms must be disarmed, disabled and reporting fresh feedback')
    actual=[x.decode() for x in Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0') if x]
    if actual!=COMMAND:raise RuntimeError('Server identity changed')
    os.kill(pid,signal.SIGTERM)
    deadline=time.monotonic()+8
    while True:
        p=Path(f'/proc/{pid}/stat')
        if not p.exists() or p.read_text().split()[2]=='Z':return
        if time.monotonic()>deadline:raise RuntimeError('Server did not release CAN control')
        time.sleep(.1)


def restore_server():
    with (ROOT/'logs/serve.log').open('ab',buffering=0) as log:
        process=subprocess.Popen(COMMAND,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline:
        if process.poll() is not None:raise RuntimeError('Dual server exited during restart')
        try:
            state=health()
            if state.get('dual') and all(a['feedback_fresh'] for a in state['arms'].values()):
                print(json.dumps({'server_restored':True,'pid':process.pid,'arms':{
                    side:{k:a[k] for k in ('armed','drives_enabled','start_blockers')}
                    for side,a in state['arms'].items()}}),flush=True)
                return
        except OSError:pass
        time.sleep(.2)
    raise RuntimeError('Dual server restart did not become healthy')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--area-clear-and-supervised',action='store_true')
    parser.add_argument('--server-pid',type=int)
    args=parser.parse_args()
    if args.execute and (not args.area_clear_and_supervised or not args.server_pid):
        parser.error('Execution requires a clear supervised area and the current server PID')
    station,configs=load_station()
    approved=json.loads(PLAN.read_text()) if args.execute else None
    if approved and approved['station']!=station:raise RuntimeError('Base configuration changed after review')
    guard=PairGuard(station);bridges={};stopped=False
    report={'completed':False,'executed':args.execute,'arm_order':['right','left'],'gripper_commands':0}
    try:
        if args.execute:
            stop_server(args.server_pid);stopped=True
        for side in ('left','right'):
            config={**configs[side],'home_on_start':True,'speed_percent':1}
            solver=NeroSolver()
            for i,v in enumerate(config['queried_joint_limits']):
                solver.lower[i]=max(solver.lower[i],v['lower']);solver.upper[i]=min(solver.upper[i],v['upper'])
            bridge=DualHardwareBridge(config,solver,allow_motion=True,side=side,pair_guard=guard)
            bridges[side]=bridge
            if args.execute:bridge.start()
            else:bridge.feedback.start()
        deadline=time.monotonic()+3
        while any(b.blockers(allow_disabled=True,allow_recovery=True) for b in bridges.values()):
            if time.monotonic()>deadline:raise RuntimeError('Recovery feedback readiness failed')
            time.sleep(.02)
        first={s:b.feedback.snapshot()['q'] for s,b in bridges.items()};time.sleep(.3)
        plans={}
        for side,bridge in bridges.items():
            q=bridge.feedback.snapshot()['q']
            if np.max(abs(q-first[side]))>.003:raise RuntimeError('Arm is moving; recovery cancelled')
            if args.execute and np.max(abs(q-np.array(approved['plans'][side]['q_start'])))>.005:
                raise RuntimeError('Pose changed after review; recovery cancelled')
            plans[side]=make_plan(bridge.solver,q)
        validate_sequence(station,bridges,plans)
        report['plans']=plans
        if not args.execute:
            PLAN.write_text(json.dumps({'station':station,'plans':plans,'order':['right','left']},indent=2)+'\n')
            print(json.dumps(report,indent=2),flush=True)
            return 0
        report['results']={}
        for side in ('right','left'):
            print(json.dumps({'recovering_arm':side}),flush=True)
            report['results'][side]=run_recovery(bridges[side],plans[side])
        report['completed']=True
        print(json.dumps({'completed':True,'arms':{s:{k:v[k] for k in ('armed','drives_enabled','start_blockers')}
                                                 for s,v in report['results'].items()}}),flush=True)
        return 0
    except Exception as error:
        report['error']=str(error);print(json.dumps({'error':str(error)}),flush=True)
        return 1
    finally:
        for bridge in bridges.values():bridge.close()
        if args.execute:RESULT.write_text(json.dumps(report,indent=2)+'\n')
        if stopped:restore_server()


if __name__=='__main__':raise SystemExit(main())
