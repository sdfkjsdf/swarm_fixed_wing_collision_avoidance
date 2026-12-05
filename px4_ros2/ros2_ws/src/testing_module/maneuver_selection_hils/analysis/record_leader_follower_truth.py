"""Record all five model origins from a single Gazebo physics timestamp per row."""
import csv
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

output = Path(sys.argv[1])
stamp = re.compile(r'^time \{ sec: (\d+) nsec: (\d+) \}')
pose = re.compile(r'pose \{ name: "standard_vtol_([0-4])" id: \d+ position \{ x: ([^ ]+) y: ([^ ]+) z: ([^ ]+) \}')
with output.open('x', buffering=1) as handle, subprocess.Popen(
    ['stdbuf', '-oL', 'gz', 'topic', '-e', '/gazebo/default/pose/info', '-u'],
    stdout=subprocess.PIPE, text=True) as subscriber:
    signal.signal(signal.SIGTERM, lambda *_: subscriber.terminate())
    writer = csv.writer(handle)
    writer.writerow(['receive_wall_ns','sim_s'] +
                    [f'{axis}{i}' for i in range(5) for axis in ('north','east','down')])
    previous = -1.0
    try:
        for line in subscriber.stdout:
            receive = time.time_ns()
            match = stamp.match(line)
            if not match:
                continue
            t = int(match[1]) + 1.e-9 * int(match[2])
            if t < previous + 0.04:
                continue
            positions = {int(i):(float(y),float(x),-float(z)) for i,x,y,z in pose.findall(line)}
            if len(positions) == 5:
                writer.writerow([receive, f'{t:.9f}'] + [v for i in range(5) for v in positions[i]])
                previous = t
    finally:
        subscriber.terminate()
