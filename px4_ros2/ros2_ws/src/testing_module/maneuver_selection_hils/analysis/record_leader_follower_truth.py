"""Record all five model origins from a single Gazebo physics timestamp per row."""
import csv
import math
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

output = Path(sys.argv[1])
with_headings = '--headings' in sys.argv[2:]
stamp = re.compile(r'^time \{ sec: (\d+) nsec: (\d+) \}')
pose = re.compile(r'pose \{ name: "standard_vtol_([0-4])" id: \d+ position \{ x: ([^ ]+) y: ([^ ]+) z: ([^ ]+) \}')
body_pose = re.compile(pose.pattern + r' orientation \{ x: ([^ ]+) y: ([^ ]+) z: ([^ ]+) w: ([^ ]+) \}')
with output.open('x', buffering=1) as handle, subprocess.Popen(
    ['stdbuf', '-oL', 'gz', 'topic', '-e', '/gazebo/default/pose/info', '-u'],
    stdout=subprocess.PIPE, text=True) as subscriber:
    writer = csv.writer(handle)
    writer.writerow(['receive_wall_ns','sim_s'] +
                    [f'{axis}{i}' for i in range(5) for axis in ('north','east','down')] +
                    ([f'nose_yaw_enu_rad{i}' for i in range(5)] if with_headings else []))
    previous = -1.0
    try:
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
        for line in subscriber.stdout:
            receive = time.time_ns()
            match = stamp.match(line)
            if not match:
                continue
            t = int(match[1]) + 1.e-9 * int(match[2])
            if t < previous + 0.04:
                continue
            positions = {int(i):(float(y),float(x),-float(z)) for i,x,y,z in pose.findall(line)}
            headings = []
            if with_headings:
                aircraft = {}
                for i, _, _, _, qx, qy, qz, qw in body_pose.findall(line):
                    x,y,z,w = map(float,(qx,qy,qz,qw))
                    aircraft[int(i)] = math.atan2(2*(w*z+x*y),w*w+x*x-y*y-z*z)
                if len(aircraft)!=5:
                    continue
                headings = [aircraft[i] for i in range(5)]
            if len(positions) == 5:
                writer.writerow([receive, f'{t:.9f}'] + [v for i in range(5) for v in positions[i]] + headings)
                previous = t
    finally:
        # Gazebo Classic's topic CLI handles SIGINT and can ignore SIGTERM.
        subscriber.send_signal(signal.SIGINT)
        try:
            subscriber.wait(timeout=2)
        except subprocess.TimeoutExpired:
            subscriber.kill()
