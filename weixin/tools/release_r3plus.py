#!/usr/bin/env python3
"""Controlled Ackermann release and rollback utility.

Set R3PLUS_SSH_PASSWORD before using this on a trusted development machine.
The tool only updates the documented source-of-truth files, creates a remote
backup first, builds both packages, restarts the manager and runs a read-only
health check. A failed build or health check restores the backup automatically.
"""

import argparse
import os
import posixpath
import shlex
import sys
import time

import paramiko


LOCAL_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REMOTE_ROOT = '/home/sunrise/ros_car'
FILES = (
    ('r3plus_manager/r3plus_manager/r3plus_manager_node.py',
     REMOTE_ROOT + '/src/r3plus_manager/r3plus_manager/r3plus_manager_node.py'),
    ('ros_car_core/all_sensors.launch.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/launch/all_sensors.launch.py'),
    ('ros_car_core/person_follow.launch.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/launch/person_follow.launch.py'),
    ('ros_car_core/person_follow_nodriver.launch.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/launch/person_follow_nodriver.launch.py'),
    ('ros_car_core/person_follow_overlay.launch.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/launch/person_follow_overlay.launch.py'),
    ('ros_car_core/navigation_human_monitor.launch.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/launch/navigation_human_monitor.launch.py'),
    ('ros_car_core/person_follower_node.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/yahboomcar_ctrl/person_follower_node.py'),
    ('ros_car_core/person_follow_params.yaml',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/config/person_follow_params.yaml'),
    ('ros_car_core/voice_control_node.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/yahboomcar_ctrl/voice_control_node.py'),
    ('ros_car_core/mic_asr_node.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/yahboomcar_ctrl/mic_asr_node.py'),
    ('ros_car_core/voice_control.launch.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/launch/voice_control.launch.py'),
    ('ros_car_core/exhibit_vision_node.py',
     REMOTE_ROOT + '/src/yahboomcar_ctrl/yahboomcar_ctrl/exhibit_vision_node.py'),
    ('start_manager.sh', '/home/sunrise/start_manager.sh'),
    ('tools/verify_r3plus_runtime.py', REMOTE_ROOT + '/tools/verify_r3plus_runtime.py'),
    ('RELEASE_MANIFEST.md', REMOTE_ROOT + '/RELEASE_MANIFEST.md'),
)


def run(ssh, command, timeout=180):
    _, stdout, stderr = ssh.exec_command(command, timeout=timeout)
    output = stdout.read().decode(errors='replace')
    error = stderr.read().decode(errors='replace')
    code = stdout.channel.recv_exit_status()
    if code:
        raise RuntimeError(output + error)
    return output


def backup(ssh):
    stamp = time.strftime('%Y%m%d_%H%M%S')
    target = REMOTE_ROOT + '/backups/stability_' + stamp
    run(ssh, 'mkdir -p {0} {1}/tools && '
             'cp -a {1}/src/r3plus_manager/r3plus_manager/r3plus_manager_node.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/launch/all_sensors.launch.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/launch/person_follow.launch.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/launch/person_follow_nodriver.launch.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/launch/person_follow_overlay.launch.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/launch/navigation_human_monitor.launch.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/person_follower_node.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/config/person_follow_params.yaml {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/voice_control_node.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/mic_asr_node.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/launch/voice_control.launch.py {0}/ && '
             'cp -a {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/exhibit_vision_node.py {0}/ && '
             'cp -a /home/sunrise/start_manager.sh {0}/start_manager.sh'.format(target, REMOTE_ROOT))
    return target


def restore(ssh, target, password):
    run(ssh, 'cp -a {0}/r3plus_manager_node.py {1}/src/r3plus_manager/r3plus_manager/r3plus_manager_node.py && '
             'cp -a {0}/all_sensors.launch.py {1}/src/yahboomcar_ctrl/launch/all_sensors.launch.py && '
             'cp -a {0}/person_follow.launch.py {1}/src/yahboomcar_ctrl/launch/person_follow.launch.py && '
             'cp -a {0}/person_follow_nodriver.launch.py {1}/src/yahboomcar_ctrl/launch/person_follow_nodriver.launch.py && '
             'cp -a {0}/person_follow_overlay.launch.py {1}/src/yahboomcar_ctrl/launch/person_follow_overlay.launch.py && '
             'cp -a {0}/navigation_human_monitor.launch.py {1}/src/yahboomcar_ctrl/launch/navigation_human_monitor.launch.py && '
             'cp -a {0}/person_follower_node.py {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/person_follower_node.py && '
             'cp -a {0}/person_follow_params.yaml {1}/src/yahboomcar_ctrl/config/person_follow_params.yaml && '
             'cp -a {0}/voice_control_node.py {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/voice_control_node.py && '
             'cp -a {0}/mic_asr_node.py {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/mic_asr_node.py && '
             'cp -a {0}/voice_control.launch.py {1}/src/yahboomcar_ctrl/launch/voice_control.launch.py && '
             'cp -a {0}/exhibit_vision_node.py {1}/src/yahboomcar_ctrl/yahboomcar_ctrl/exhibit_vision_node.py && '
             'cp -a {0}/start_manager.sh /home/sunrise/start_manager.sh && '
             'chmod 755 /home/sunrise/start_manager.sh'.format(target, REMOTE_ROOT))
    build_and_verify(ssh, password)


def build_and_verify(ssh, password):
    run(ssh, 'source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && '
             'cd {0} && colcon build --packages-select r3plus_manager yahboomcar_ctrl --symlink-install'.format(REMOTE_ROOT))
    run(ssh, ('printf %s\\n {0} | sudo -S systemctl restart r3plus-manager && sleep 4 && '
              'systemctl is-active r3plus-manager').format(shlex.quote(password)))
    return run(ssh, 'source /opt/ros/humble/setup.bash && source /opt/tros/humble/setup.bash && '
                    'source {0}/install/setup.bash && python3 {0}/tools/verify_r3plus_runtime.py'.format(REMOTE_ROOT))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='192.168.3.183')
    parser.add_argument('--rollback', metavar='BACKUP')
    args = parser.parse_args()
    password = os.environ.get('R3PLUS_SSH_PASSWORD')
    if not password:
        parser.error('R3PLUS_SSH_PASSWORD is required')

    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(args.host, username='sunrise', password=password, timeout=12)
    try:
        if args.rollback:
            restore(ssh, args.rollback, password)
            print('Rolled back:', args.rollback)
            return

        target = backup(ssh)
        sftp = ssh.open_sftp()
        try:
            for relative, remote in FILES:
                sftp.put(os.path.join(LOCAL_ROOT, relative), remote)
            sftp.chmod('/home/sunrise/start_manager.sh', 0o755)
        finally:
            sftp.close()
        try:
            print(build_and_verify(ssh, password), end='')
            print('Release backup:', target)
        except Exception:
            restore(ssh, target, password)
            raise
    finally:
        ssh.close()


if __name__ == '__main__':
    main()
