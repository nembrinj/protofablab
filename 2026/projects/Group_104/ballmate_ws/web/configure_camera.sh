#!/usr/bin/env bash
# Change only the existing BallMate camera's capture rate. Stop robot motion first.
set -euo pipefail
IP="${1:-192.168.1.104}"
FPS="${2:-15}"
case "$FPS" in 10|15|30) ;; *) echo 'Choose 10, 15 or 30 FPS.'; exit 1;; esac
PY=$(cat <<'PYCODE'
import pathlib, re, shutil, subprocess, sys, time

path = pathlib.Path('/usr/local/bin/ballmate-camera.sh')
service = 'ballmate-camera.service'
fps = sys.argv[1]
original = path.read_text()
pattern = r'(?<=framerate:=)\d+(?:\.\d+)?(?![\d.])'
new, count = re.subn(pattern, fps + '.0', original)
if count != 1 or 'usb_cam_node_exe' not in original:
    sys.exit('Unexpected camera script; no changes made. Inspect it with: sudo cat /usr/local/bin/ballmate-camera.sh')
backup = path.with_name(path.name + '.ballmate-backup')
if not backup.exists():
    shutil.copy2(path, backup)

def restart():
    subprocess.run(['systemctl', 'restart', service], check=True)
    time.sleep(6)
    subprocess.run(['systemctl', 'is-active', '--quiet', service], check=True)
    result = subprocess.run(['pgrep', '-af', '/lib/usb_cam/usb_cam_node_exe'], text=True, capture_output=True)
    lines = [line for line in result.stdout.splitlines() if re.search(r'^\d+\s+\S*/lib/usb_cam/usb_cam_node_exe(?:\s|$)', line)]
    if len(lines) != 1:
        raise RuntimeError('Expected exactly one camera process')
    return lines[0]

try:
    path.write_text(new)
    process = restart()
    if not re.search(r'framerate:=' + re.escape(fps) + r'\.0(?:\s|$)', process):
        raise RuntimeError('Camera process does not show the requested rate')
except Exception as exc:
    path.write_text(original)
    subprocess.run(['systemctl', 'restart', service], check=False)
    sys.exit(f'Camera update failed; previous script restored: {exc}')
print('Camera running:', process)
print('Original backup:', backup)
print('Requested capture rate:', fps, 'FPS (measure actual rate in dashboard)')
PYCODE
)
# Shell-quote the remote command; SSH/sudo prompt for passwords, no stored secrets.
printf -v COMMAND 'sudo python3 -c %q %q' "$PY" "$FPS"
ssh -t "ubuntu@$IP" "$COMMAND"
