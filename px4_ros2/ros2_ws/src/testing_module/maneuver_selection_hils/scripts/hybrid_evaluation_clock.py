#!/usr/bin/env python3
"""Map the remote HILS OS clock to the PC running the five DDS agents.

Use a dedicated SSH stream, independent of ROS traffic. Each quick round trip
bounds remote-minus-PC time. Only publish the intersection of recent bounds.
Neither system clock is adjusted. The worker expires missing updates itself.
"""
import argparse
import select
import shlex
import signal
import subprocess
import time

REMOTE = """
import os, sys, time
path = sys.argv[1]
try:
    for line in sys.stdin:
        if line.strip() == '?':
            print(time.time_ns(), time.monotonic_ns(), flush=True)
        else:
            values = list(map(int, line.split()))
            if len(values) != 4:
                raise ValueError('invalid clock record')
            with open(path + '.tmp', 'w') as f:
                print(*values, file=f)
            os.replace(path + '.tmp', path)
finally:
    for p in (path, path + '.tmp'):
        try:
            os.unlink(p)
        except FileNotFoundError:
            pass
"""


def estimate(samples):
    # Each sample is (PC send, remote wall, remote monotonic, PC receive), in ns.
    if len(samples) < 3 or any(end < start for start, _, _, end in samples):
        return None
    lower = max(wall - end for start, wall, _, end in samples)
    upper = min(wall - start for start, wall, _, end in samples)
    if lower > upper or samples[-1][3] - samples[0][0] > 250_000_000:
        return None
    center_us = (lower + upper) // 2000
    error_us = (max(upper - center_us * 1000, center_us * 1000 - lower) + 999) // 1000
    if error_us > 2500:
        return None
    _, wall, steady, _ = samples[-1]
    return wall // 1000, steady // 1000, center_us, error_us


def serve(target, container, path):
    command = shlex.join(['docker', 'exec', '-i', container, 'python3', '-u', '-c', REMOTE, path])
    with subprocess.Popen(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4',
                           target, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True) as proc:
        try:
            while True:
                samples = []
                for _ in range(8):
                    start = time.time_ns()
                    proc.stdin.write('?\n')
                    proc.stdin.flush()
                    if not select.select([proc.stdout], [], [], 2)[0]:
                        raise TimeoutError('clock probe timed out')
                    line = proc.stdout.readline()
                    end = time.time_ns()
                    if not line:
                        raise EOFError('clock probe disconnected')
                    wall, steady = map(int, line.split())
                    samples.append((start, wall, steady, end))
                record = estimate(samples)
                if record:
                    print(*record, file=proc.stdin, flush=True)
                    print(*record, flush=True)
                else:
                    print('unqualified clock probe', flush=True)
                time.sleep(0.5)
        finally:
            proc.stdin.close()
            try:
                proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                proc.kill()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target')
    parser.add_argument('container')
    parser.add_argument('path')
    args = parser.parse_args()
    if not args.path.startswith('/dev/shm/amac-clock-') or '/' in args.path[9:]:
        parser.error('expected a per-run clock file in /dev/shm')
    signal.signal(signal.SIGTERM, lambda *_: exit(0))
    while True:
        try:
            serve(args.target, args.container, args.path)
        except (OSError, EOFError, ValueError) as e:
            print(e, flush=True)
            time.sleep(0.5)


if __name__ == '__main__':
    main()
