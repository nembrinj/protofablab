#!/usr/bin/env python3
"""Run on laptop before Bringup/SLAM. Password is not saved to disk or Git."""
import argparse
import getpass
import os
import shlex
import subprocess
import tempfile
import time
from pathlib import Path

REMOTE = r'''
set -e
IFS= read -r password
printf '%s\n' "$password" | sudo -S -p '' -v
# Do not change a live ROS clock. The user must stop laptop SLAM as well.
if pgrep -x turtlebot3_ros >/dev/null || pgrep -x turtlebot3_node >/dev/null; then
    echo RUNNING
    exit 1
fi
printf '%s\n' "$password" | sudo -S -p '' timedatectl set-ntp false
echo READY
IFS= read -r stamp
printf '%s\n' "$password" | sudo -S -p '' date -u -s "@$stamp" >/dev/null
unset password
echo SET
for i in 1 2 3 4 5; do
    IFS= read -r probe
    date +%s.%N
done
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ip', nargs='?', default='192.168.1.104')
    parser.add_argument('--user', default='ubuntu')
    args = parser.parse_args()
    password = os.environ.get('BALLMATE_ROBOT_PASSWORD') or getpass.getpass('Robot SSH/sudo password: ')
    with tempfile.TemporaryDirectory() as folder:
        askpass = Path(folder) / 'askpass'
        askpass.write_text('#!/bin/sh\nprintf "%s\\n" "$ROBOT_PASSWORD"\n')
        askpass.chmod(0o700)
        env = dict(os.environ, ROBOT_PASSWORD=password, SSH_ASKPASS=str(askpass),
                   SSH_ASKPASS_REQUIRE='force', DISPLAY=':0')
        with subprocess.Popen(['ssh', '-T', '-o', 'StrictHostKeyChecking=accept-new',
                               '-o', 'ConnectTimeout=10', '-o', 'ServerAliveInterval=5',
                               '-o', 'ServerAliveCountMax=2', '-o', 'NumberOfPasswordPrompts=1',
                               f'{args.user}@{args.ip}', 'bash -c '+shlex.quote(REMOTE)],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                              env=env, start_new_session=True) as process:
            def send(value):
                process.stdin.write(str(value)+'\n')
                process.stdin.flush()
            try:
                send(password)
                ready = process.stdout.readline().strip()
                if ready == 'RUNNING':
                    raise RuntimeError('Stop TurtleBot Bringup first (Ctrl+C).')
                if ready != 'READY':
                    raise RuntimeError('SSH or sudo failed.')
                send(f'{time.time():.9f}')
                if process.stdout.readline().strip() != 'SET':
                    raise RuntimeError('Clock setting failed.')
                measurements = []
                for _ in range(5):
                    start = time.time()
                    send('probe')
                    robot = float(process.stdout.readline())
                    end = time.time()
                    measurements.append((end-start, robot-(start+end)/2))
                delay, offset = min(measurements)
                print(f'Estimated robot clock offset: {offset*1000:+.1f} ms (RTT {delay*1000:.1f} ms)')
                # Conservative bound on the offset under ordinary clock conditions.
                if abs(offset)+delay/2 > .1:
                    raise RuntimeError('Clock offset uncertain or above 100 ms; run again.')
                print('SUCCESS: clocks synchronized. You can start Bringup now.')
            finally:
                process.stdin.close()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, ValueError) as exc:
        raise SystemExit(f'ERROR: {exc}')
