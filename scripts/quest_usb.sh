#!/usr/bin/env bash
set -euo pipefail
# Run on the computer physically connected to the Quest, with serve.py already running.
# For multiple ADB devices set ANDROID_SERIAL first.
port="${1:-8443}"
quest_port="${2:-18080}"
expected_mode=simulation
expected_dual=0
if [[ "${3:-}" == '--real' ]]; then
  expected_mode=real
elif [[ "${3:-}" == '--dual' ]]; then
  expected_mode=real
  expected_dual=1
elif [[ -n "${3:-}" ]]; then
  echo 'Usage: scripts/quest_usb.sh [server-port] [quest-port] [--real|--dual]' >&2
  exit 2
fi
for value in "$port" "$quest_port"; do
  if ! [[ "$value" =~ ^[0-9]+$ ]] || (( value < 1 || value > 65535 )); then
    echo 'Usage: scripts/quest_usb.sh [server-port 1..65535] [quest-port 1..65535]' >&2
    exit 2
  fi
done
adb_bin="${ADB:-}"
if [[ -z "$adb_bin" ]]; then
  adb_bin="$(command -v adb || true)"
fi
if [[ -z "$adb_bin" ]]; then
  local_adb="${XDG_DATA_HOME:-$HOME/.local/share}/android-platform-tools/platform-tools/adb"
  if [[ -x "$local_adb" ]]; then
    adb_bin="$local_adb"
  else
    echo 'ADB not found. Install Android platform-tools or set ADB to its executable path.' >&2
    exit 1
  fi
fi
python3 - "$port" "$expected_mode" "$expected_dual" <<'PY'
import json
import sys
import urllib.request

try:
    with urllib.request.urlopen(f'http://127.0.0.1:{sys.argv[1]}/health', timeout=3) as response:
        state = json.load(response)
    if state.get('mode') != sys.argv[2]:
        raise ValueError(f'expected {sys.argv[2]} server; add --real only for the real-arm monitor')
    if sys.argv[3] == '1' and state.get('dual') is not True:
        raise ValueError('expected dual-arm server; start serve.py --mode real --dual')
except Exception as error:
    raise SystemExit(f'NERO server check failed: {error}. Start python3 serve.py first.')
PY
"$adb_bin" get-state >/dev/null
"$adb_bin" reverse "tcp:$quest_port" "tcp:$port"
if [[ "$expected_dual" == '1' && "$quest_port" != '8443' ]]; then
  # Existing Quest home-screen shortcuts use the original local app address.
  "$adb_bin" reverse tcp:8443 "tcp:$port"
fi
url="http://127.0.0.1:$quest_port/?nero=1"
if [[ "$expected_dual" == '1' ]]; then
  url="$url&dual=1"
fi
# Explicitly select Quest Browser; the system VIEW handler can restore an old tab.
"$adb_bin" shell am start -n com.oculus.browser/.BrowserActivity \
  -a android.intent.action.VIEW -d "'$url'"
echo "Quest Browser opened at $url. Choose Enter passthrough."
echo "Remove this tunnel later with: $adb_bin reverse --remove tcp:$quest_port"
