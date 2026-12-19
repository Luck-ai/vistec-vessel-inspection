"""Measure the live ROS launch tree during one simulated length weld."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import psutil
import rclpy
from std_msgs.msg import String


def measure(launch):
    node = rclpy.create_node('inspection_benchmark')
    states = []
    node.create_subscription(String, 'inspection/status', lambda m: states.append(m.data), 10)
    request = node.create_publisher(String, 'inspection/request', 10)
    deadline = time.monotonic() + 30
    while not (states and states[-1] == 'Ready' and request.get_subscription_count()):
        rclpy.spin_once(node, timeout_sec=.25)
        if time.monotonic() > deadline:
            raise RuntimeError('Simulator did not become ready')
    root = psutil.Process(launch.pid)
    processes = [root] + root.children(recursive=True)
    for proc in processes:
        proc.cpu_percent()
    samples = []
    start = time.monotonic()
    request.publish(String(data='length'))
    while True:
        until = time.monotonic() + 1
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=max(0., until-time.monotonic()))
        elapsed = time.monotonic() - start
        cpu = sum(proc.cpu_percent() for proc in processes)
        mem = [proc.memory_full_info() for proc in processes]
        samples.append([round(elapsed, 3), round(cpu, 2),
                        round(sum(m.pss for m in mem)/2**20, 2),
                        round(sum(m.rss for m in mem)/2**20, 2), states[-1]])
        print(samples[-1], flush=True)
        if states[-1] == 'Weld complete':
            break
        if elapsed > 250 or states[-1].startswith('Stopped') or (
                elapsed > 8 and states[-1] == 'Ready'):
            raise RuntimeError(states[-1])
    node.destroy_node()
    result = dict(cpu_model=next(line.split(':')[1].strip() for line in
                  Path('/proc/cpuinfo').read_text().splitlines() if line.startswith('model name')),
                  logical_cpus=psutil.cpu_count(), processes=[p.name() for p in processes],
                  columns=['elapsed_s', 'cpu_percent_one_core', 'pss_MiB', 'rss_MiB', 'status'],
                  samples=samples)
    for i, name in enumerate(result['columns'][1:4], 1):
        values = [s[i] for s in samples]
        result[name] = dict(mean=round(sum(values)/len(values), 2), peak=max(values))
    Path('results/benchmark.json').write_text(json.dumps(result, indent=2)+'\n')


if __name__ == '__main__':
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or not os.getenv('ROS_DOMAIN_ID'):
        raise SystemExit('Use a dedicated local ROS domain as shown in the README')
    rclpy.init()
    with tempfile.TemporaryDirectory() as directory:
        launch = subprocess.Popen(['ros2', 'launch', 'inspection_bringup', 'inspection.launch.py'],
                                  env=dict(os.environ, HOME=directory, QT_QPA_PLATFORM='offscreen'),
                                  start_new_session=True)
        try:
            measure(launch)
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                launch.wait(timeout=15)
            rclpy.shutdown()
