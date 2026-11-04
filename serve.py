#!/usr/bin/env python3
"""NERO direct VR teleop server with CasADi/IPOPT IK."""
import argparse
import os
from pathlib import Path
import ssl
import sys
import json

ROOT = Path(__file__).resolve().parent
if __name__ == '__main__' and (ROOT / '.venv/bin/python').exists() and Path(sys.prefix).resolve() != (ROOT / '.venv').resolve():
    os.execv(str(ROOT / '.venv/bin/python'), [str(ROOT / '.venv/bin/python'), str(Path(__file__).resolve()), *sys.argv[1:]])

from aiohttp import web
from backend.solver import NeroSolver, SOLVER_VERSION
from backend.service import MotionService


@web.middleware
async def headers(request, handler):
    response = await handler(request)
    if not response.prepared:
        response.headers['X-Content-Type-Options'] = 'nosniff'
        response.headers['Permissions-Policy'] = 'xr-spatial-tracking=(self)'
        response.headers['Cache-Control'] = 'no-store'
    return response


def create_app(mode='simulation', hardware_config=None, allow_motion=False, dual=False):
    if dual:
        if mode != 'real':
            raise ValueError('Dual control requires real mode')
        from backend.dual import create_dual_app
        return create_dual_app(hardware_config, allow_motion, headers)
    solver = NeroSolver()
    hardware = None
    if mode == 'real':
        from backend.hardware import HardwareBridge
        from backend.real_service import RealMotionService
        config = json.loads(Path(hardware_config or ROOT / 'config/nero_real.json').read_text())
        config.setdefault('event_log_path', str(ROOT / 'logs/real-arm-events.jsonl'))
        firmware_limits = config['queried_joint_limits']
        for i, limits in enumerate(firmware_limits):
            solver.lower[i] = max(solver.lower[i], limits['lower'])
            solver.upper[i] = min(solver.upper[i], limits['upper'])
        hardware = HardwareBridge(config, solver, allow_motion=allow_motion)
        hardware.start()
        service = RealMotionService(solver, hardware)
    else:
        service = MotionService(solver)
    app = web.Application(middlewares=[headers])
    async def health(request):
        info = {'mode': mode, 'hardware_connected': False,
                'solver': SOLVER_VERSION, 'model_revision': solver.model['revision']}
        if hardware:
            info['hardware'] = hardware.snapshot()
            info['hardware_connected'] = info['hardware']['feedback_fresh']
        return web.json_response(info)
    async def index(request):
        return web.FileResponse(ROOT / 'web/index.html')
    async def guide(request):
        return web.Response(text=(ROOT / 'README.md').read_text(), content_type='text/plain')
    app.router.add_get('/health', health)
    if hardware:
        async def cleanup(application):
            hardware.close()
        app.on_cleanup.append(cleanup)
        async def hardware_status(request):
            return web.json_response(hardware.snapshot())
        app.router.add_get('/real-status', hardware_status)
    app.router.add_get('/guide', guide)
    app.router.add_get('/ws', service.websocket)
    app.router.add_get('/', index)
    app.router.add_static('/', ROOT / 'web', show_index=False, follow_symlinks=False)
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8443)
    parser.add_argument('--cert', type=Path)
    parser.add_argument('--key', type=Path)
    parser.add_argument('--mode', choices=('simulation', 'real'), default='simulation')
    parser.add_argument('--hardware-config', type=Path)
    parser.add_argument('--allow-motion', action='store_true',
                        help='Expose real-arm arming; still requires a browser arm action and passing readiness checks')
    parser.add_argument('--dual', action='store_true', help='Independent left/right NERO arm control')
    args = parser.parse_args()
    if bool(args.cert) != bool(args.key):
        parser.error('--cert and --key must be supplied together')
    context = None
    if args.cert:
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(args.cert, args.key)
    if args.allow_motion and args.mode != 'real':
        parser.error('--allow-motion requires --mode real')
    print(f'NERO {SOLVER_VERSION}: {args.mode}; motion permission={args.allow_motion}', flush=True)
    web.run_app(create_app(args.mode, args.hardware_config, args.allow_motion, args.dual), host=args.host, port=args.port, ssl_context=context)


if __name__ == '__main__':
    main()
