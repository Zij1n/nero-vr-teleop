#!/usr/bin/env bash
# Start dual-arm NERO teleop and open its page on a USB-connected Quest.
set -euo pipefail

nero_script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
nero_project="${NERO_TELEOP_DIR:-$(dirname -- "$nero_script_dir")}"
nero_server_port=8445
nero_quest_port=18081
nero_server_pid=''
nero_server_log="$nero_project/logs/launcher.log"
nero_restart=0
case "${1:-}" in
  '') ;;
  --restart) nero_restart=1 ;;
  --help|-h)
    echo "Usage: $0 [--restart]"
    echo 'Start direct NERO teleop and open Quest Browser. --restart replaces the existing NERO server.'
    exit 0 ;;
  *) echo "Usage: $0 [--restart]" >&2; exit 2 ;;
esac

if [[ ! -f "$nero_project/serve.py" || ! -f "$nero_project/scripts/quest_usb.sh" ]]; then
  echo "NERO teleop project not found at $nero_project" >&2
  exit 1
fi


nero_python="$nero_project/.venv/bin/python"
if [[ ! -x "$nero_python" ]]; then
  echo "Python environment not found at $nero_python" >&2
  exit 1
fi

nero_expected_solver="$("$nero_python" - "$nero_project/backend/solver.py" <<'PY'
import ast,sys
from pathlib import Path
for node in ast.parse(Path(sys.argv[1]).read_text()).body:
    if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='SOLVER_VERSION' for t in node.targets):
        print(ast.literal_eval(node.value));break
else:raise SystemExit('SOLVER_VERSION was not found')
PY
)"


nero_adb="${ADB:-}"
if [[ -z "$nero_adb" ]]; then
  nero_adb="$(command -v adb || true)"
fi
if [[ -z "$nero_adb" ]]; then
  nero_adb="${XDG_DATA_HOME:-$HOME/.local/share}/android-platform-tools/platform-tools/adb"
fi
if [[ ! -x "$nero_adb" ]]; then
  echo 'ADB was not found. Install Android platform-tools or set ADB to its executable path.' >&2
  exit 1
fi
if ! "$nero_adb" get-state >/dev/null; then
  echo 'Connect and unlock the Quest, then accept USB debugging and run this again.' >&2
  echo 'If several Android devices are connected, set ANDROID_SERIAL to the Quest serial.' >&2
  exit 1
fi

if [[ "$nero_restart" == 1 ]]; then
  "$nero_python" - "$nero_project" "$nero_server_port" <<'PY'
import os,signal,sys,time
from pathlib import Path
allowed={Path(sys.argv[1]).resolve(),Path('/home/gl/vr_teleop').resolve()}
port=sys.argv[2]
stopping=[]
for entry in Path('/proc').iterdir():
    if not entry.name.isdigit() or int(entry.name)==os.getpid():continue
    try:
        args=[x.decode() for x in (entry/'cmdline').read_bytes().split(b'\0') if x]
        if len(args)<2 or not Path(args[0]).name.startswith('python'):continue
        script=Path(args[1])
        if not script.is_absolute():script=(entry/'cwd').resolve()/script
        if script.name!='serve.py' or script.parent.resolve() not in allowed:continue
        if '--port' not in args or args[args.index('--port')+1]!=port:continue
        pid=int(entry.name);os.kill(pid,signal.SIGTERM);stopping.append(pid)
    except (OSError,ValueError,IndexError):continue
deadline=time.monotonic()+8
for pid in stopping:
    while True:
        try:
            if Path(f'/proc/{pid}/stat').read_text().split()[2]=='Z':break
        except OSError:break
        if time.monotonic()>deadline:raise SystemExit(f'NERO server {pid} did not exit')
        time.sleep(.1)
if stopping:print('Stopped previous NERO server:',', '.join(map(str,stopping)))
PY
fi

nero_health() {
  "$nero_python" - "$nero_server_port" "$nero_expected_solver" <<'PY'
import json
import sys
import urllib.error
import urllib.request

try:
    with urllib.request.urlopen(f'http://127.0.0.1:{sys.argv[1]}/health', timeout=2) as response:
        state = json.load(response)
except (OSError, ValueError):
    sys.exit(1)
arms = state.get('arms', {})
if (state.get('mode') != 'real' or state.get('dual') is not True
        or state.get('solver') != sys.argv[2]
        or set(arms) != {'left', 'right'}
        or not all(arm.get('allow_motion') is True for arm in arms.values())):
    print('A different teleop server is running. Run this launcher with --restart.', file=sys.stderr)
    sys.exit(2)
PY
}

nero_cleanup() {
  if [[ -n "$nero_server_pid" ]] && kill -0 "$nero_server_pid" 2>/dev/null; then
    echo 'Stopping the NERO server started by this launcher...'
    kill -TERM "$nero_server_pid" 2>/dev/null || true
    wait "$nero_server_pid" || true
  fi
}
trap nero_cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if nero_health; then
  echo "Using the running dual-arm server on port $nero_server_port."
else
  nero_health_status=$?
  if [[ "$nero_health_status" == 2 ]]; then
    exit 1
  fi
  mkdir -p "$nero_project/logs"
  echo "Starting dual-arm NERO teleop; log: $nero_server_log"
  "$nero_python" "$nero_project/serve.py" --mode real --dual \
    --port "$nero_server_port" --allow-motion >"$nero_server_log" 2>&1 &
  nero_server_pid=$!
  nero_start_deadline=$((SECONDS + 30))
  nero_ready=0
  while (( SECONDS < nero_start_deadline )); do
    if ! kill -0 "$nero_server_pid" 2>/dev/null; then
      echo 'NERO server exited during startup:' >&2
      tail -n 30 "$nero_server_log" >&2
      exit 1
    fi
    if nero_health; then
      nero_ready=1
      break
    else
      nero_health_status=$?
      if [[ "$nero_health_status" == 2 ]]; then
        exit 1
      fi
    fi
    sleep 0.5
  done
  if [[ "$nero_ready" != 1 ]]; then
    echo 'NERO server did not become ready within 30 seconds:' >&2
    tail -n 30 "$nero_server_log" >&2
    exit 1
  fi
fi

ADB="$nero_adb" bash "$nero_project/scripts/quest_usb.sh" \
  "$nero_server_port" "$nero_quest_port" --dual

echo 'Choose Enter passthrough in Quest Browser.'
if [[ -n "$nero_server_pid" ]]; then
  echo 'Keep this terminal open. Press Ctrl+C to stop the server.'
  wait "$nero_server_pid"
else
  echo 'The existing server continues running in its original terminal.'
fi
