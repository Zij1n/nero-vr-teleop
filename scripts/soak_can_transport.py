#!/usr/bin/env python3
"""Exercise CAN request/reply traffic only; never enable, reset, or move motors.

Stop the web server first: this uses its exclusive CAN lease. The physical
E-stop may remain engaged throughout the test.
"""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from backend.hardware import HardwareBridge
from backend.solver import NeroSolver


def query_loop(sdk, feedback, seconds, hz):
    started = next_query = last_report = time.monotonic()
    count, total_latency, maximum_latency = 0, 0.0, 0.0
    while time.monotonic()-started < seconds:
        before = time.monotonic()
        result = sdk.get_joint_angle_vel_limits(count % 7 + 1, timeout=.15)
        latency = time.monotonic()-before
        if result is None:
            raise RuntimeError(f'No CAN query reply after {count} successful queries')
        state = feedback.snapshot()
        if max(state['joint_age']) > .15 or state['status_age'] > .15 or max(state['driver_age']) > .3:
            raise RuntimeError(f'Feedback became stale after {count} successful queries')
        count += 1
        total_latency += latency
        maximum_latency = max(maximum_latency, latency)
        now = time.monotonic()
        if now-last_report >= 10:
            print(json.dumps({'elapsed_s':round(now-started,1),'successful_queries':count,
                              'max_reply_latency_s':maximum_latency}),flush=True)
            last_report = now
        next_query = max(next_query+1/hz, now)
        time.sleep(max(0, next_query-time.monotonic()))
    elapsed = time.monotonic()-started
    return {'successful_queries':count,'elapsed_s':elapsed,
            'actual_queries_per_s':count/elapsed,
            'mean_reply_latency_s':total_latency/max(count,1),
            'max_reply_latency_s':maximum_latency}


def burst_query_loop(sdk, feedback, seconds, hz, burst_size):
    """Exercise USB TX bursts using read requests, never motion commands.

    Nonblocking queries let the send rate exceed individual reply latency.
    Every joint must continue returning limits, as must normal arm feedback.
    """
    started = next_query = last_report = time.monotonic()
    last_reply = [started] * 7
    reply_count = [0] * 7
    sent = received = 0
    max_reply_gap = 0.0
    while time.monotonic() - started < seconds:
        for _ in range(burst_size):
            joint = sent % 7
            result = sdk.get_joint_angle_vel_limits(joint + 1, timeout=0, min_interval=0)
            sent += 1
            now = time.monotonic()
            if result is not None:
                max_reply_gap = max(max_reply_gap, now - last_reply[joint])
                last_reply[joint] = now
                reply_count[joint] += 1
                received += 1
        state = feedback.snapshot()
        if max(state['joint_age']) > .15 or state['status_age'] > .15 or max(state['driver_age']) > .3:
            raise RuntimeError(f'Feedback became stale after {sent} burst read requests')
        now = time.monotonic()
        if max(now - reply for reply in last_reply) > .3:
            raise RuntimeError(f'Joint-limit replies stopped during burst test after {sent} requests')
        if now - last_report >= 10:
            print(json.dumps({'elapsed_s':round(now-started,1), 'read_requests_sent':sent,
                              'query_results_received':received, 'max_reply_gap_s':max_reply_gap}), flush=True)
            last_report = now
        next_query = max(next_query + 1 / hz, now)
        time.sleep(max(0, next_query - time.monotonic()))
    elapsed = time.monotonic() - started
    if not all(reply_count):
        raise RuntimeError('Test ended before all seven joints returned limits')
    return {'read_requests_sent':sent, 'query_results_received':received,
            'query_results_per_joint':reply_count, 'elapsed_s':elapsed,
            'actual_requests_per_s':sent/elapsed, 'max_reply_gap_s':max_reply_gap}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=60)
    parser.add_argument('--hz',type=float,default=50)
    parser.add_argument('--requests-per-burst',type=int,default=1,
                        help='1 waits for each reply; 2..7 send read-only bursts at --hz')
    parser.add_argument('--output',type=Path,default=ROOT/'artifacts/can-transport-soak.json')
    args = parser.parse_args()
    if not .1 <= args.seconds <= 3600 or not 1 <= args.hz <= 100 or not 1 <= args.requests_per_burst <= 7:
        parser.error('Use 0.1..3600 seconds, 1..100 Hz, and 1..7 requests per burst')
    config = json.loads((ROOT/'config/nero_real.json').read_text())
    solver = NeroSolver()
    bridge = HardwareBridge(config,solver,allow_motion=False)
    report = {'read_queries_only':True,'can_interface':config['can_interface'],
              'adapter_serial':config['usb_adapter_serial'],
              'requested_seconds':args.seconds,'requested_hz':args.hz,
              'requests_per_burst':args.requests_per_burst,'passed':False}
    try:
        bridge.start()
        if bridge.identity_issue():
            raise RuntimeError(bridge.identity_issue())
        bridge._connect_sdk()  # verified firmware and limit queries only
        deadline = time.monotonic()+2
        while not bridge.snapshot()['feedback_fresh']:
            if time.monotonic()>deadline:
                raise RuntimeError('No fresh feedback before test')
            time.sleep(.02)
        if args.requests_per_burst == 1:
            report.update(query_loop(bridge.sdk,bridge.feedback,args.seconds,args.hz))
        else:
            report.update(burst_query_loop(bridge.sdk,bridge.feedback,args.seconds,args.hz,args.requests_per_burst))
        report['passed'] = True
    except Exception as error:
        report['error'] = str(error)
    finally:
        report['final_state'] = bridge.snapshot()
        bridge.close()
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
