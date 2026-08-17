#!/usr/bin/env python3
"""Read-only deployment smoke test for the Ackermann runtime.

Run on the robot after a build. It never launches, stops or moves the robot.
"""

import json
import subprocess
import sys


def run(*command):
    completed = subprocess.run(
        command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, timeout=12, check=False)
    return completed.returncode, completed.stdout.strip()


def main():
    failures = []
    checks = []

    code, nodes = run('ros2', 'node', 'list')
    manager_present = code == 0 and '/r3plus_manager' in nodes.splitlines()
    checks.append(('manager node', manager_present, nodes))
    if not manager_present:
        failures.append('r3plus_manager node is unavailable')

    code, services = run('ros2', 'service', 'list')
    required_services = ('/stop_all', '/start_navigation', '/start_slam',
                         '/start_voice', '/ensure_base')
    present = code == 0 and all(item in services.splitlines() for item in required_services)
    checks.append(('manager services', present, services))
    if not present:
        failures.append('one or more manager services are unavailable')

    code, runtime = run('ros2', 'topic', 'echo', '/r3plus/runtime_status',
                        'std_msgs/msg/String', '--once')
    runtime_ok = code == 0 and 'features' in runtime
    checks.append(('runtime readiness topic', runtime_ok, runtime))
    if not runtime_ok:
        failures.append('runtime readiness topic did not publish')

    for label, passed, detail in checks:
        print(('[PASS] ' if passed else '[FAIL] ') + label)
        if not passed and detail:
            print(detail[:1200])

    if failures:
        print(json.dumps({'ok': False, 'failures': failures}, ensure_ascii=False))
        return 1
    print(json.dumps({'ok': True}, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
