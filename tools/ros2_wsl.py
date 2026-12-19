"""Stream Windows loopback telemetry to the ROS 2 Jazzy workspace in WSL."""
import argparse
import json
from pathlib import Path
import subprocess
import time
from urllib.request import urlopen


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', type=int, default=8775)
    ap.add_argument('--distro', default='Ubuntu')
    ap.add_argument('--domain', type=int, default=61)
    ap.add_argument('--seconds', type=float, default=0, help='0 — до Ctrl+C')
    ap.add_argument('--clock', action='store_true')
    args = ap.parse_args()
    if not (0 <= args.domain <= 101 and 1 <= args.port <= 65535 and args.seconds >= 0):
        ap.error('Проверьте номер домена, порт и длительность.')
    root = Path(__file__).resolve().parent
    # WSL inherits this working directory. The bridge accepts NDJSON on stdin
    # and the simulator remains bound solely to Windows loopback.
    script = """
set -e
envroot="$HOME/.local/share/twin-ros-grip-9788"
export MAMBA_ROOT_PREFIX="$envroot/deps"
export ROS_DOMAIN_ID="$1" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
shift
exec "$envroot/bin/micromamba" run -n ros python -B ros2_bridge.py --stdin "$@"
"""
    cmd = ['wsl.exe', '-d', args.distro, '--exec', 'bash', '-c', script, 'bridge', str(args.domain)]
    if args.clock:
        cmd.append('--clock')
    url = f'http://127.0.0.1:{args.port}/snapshot'
    with subprocess.Popen(cmd, cwd=root, stdin=subprocess.PIPE) as child:
        count = 0
        try:
            start = time.monotonic()
            while child.poll() is None and (not args.seconds or time.monotonic() - start < args.seconds):
                tick = time.monotonic()
                with urlopen(url, timeout=4) as response:
                    state = json.load(response)
                if state.get('stand'):
                    child.stdin.write(json.dumps(state, separators=(',',':')).encode() + b'\n')
                    child.stdin.flush()
                    count += 1
                time.sleep(max(0., .05 - (time.monotonic()-tick)))
        except (KeyboardInterrupt, BrokenPipeError):
            pass
        finally:
            child.stdin.close()
        code = child.wait()
        print('Передано снимков', count)
        return code or int(count == 0)


if __name__ == '__main__':
    raise SystemExit(main())
