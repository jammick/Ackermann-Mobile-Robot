"""Run following on the visual runtime already owned by navigation.

Navigation owns the Astra camera, shared-memory codec, body detector, OCR and
motion arbiter.  Starting those resources a second time here caused BPU and
camera contention, and a second arbiter could override valid follow commands.
This overlay deliberately adds only the follow controller.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    tros_lib = '/opt/tros/humble/lib'
    ld_path = os.environ.get('LD_LIBRARY_PATH', '')
    if tros_lib not in ld_path:
        ld_path = tros_lib + ':' + ld_path
    package_dir = get_package_share_directory('yahboomcar_ctrl')

    return LaunchDescription([
        SetEnvironmentVariable(name='LD_LIBRARY_PATH', value=ld_path),
        SetEnvironmentVariable(
            name='FASTRTPS_DEFAULT_PROFILES_FILE',
            value=tros_lib + '/hobot_shm/config/shm_fastdds.xml'),
        SetEnvironmentVariable(name='RMW_FASTRTPS_USE_QOS_FROM_XML', value='1'),
        Node(
            package='yahboomcar_ctrl', executable='person_follower',
            name='person_follower', output='screen', parameters=[
                os.path.join(package_dir, 'config', 'person_follow_params.yaml'),
                {
                    'detection_topic': '/perception/detection/navigation_body',
                    # Detection boxes are generated from navigation's resized
                    # 960x544 stream.  Reuse that exact RGB frame for the
                    # appearance descriptor; the former /follow stream only
                    # exists in the standalone follow launch.
                    'rgb_topic': '/navigation/color/image_raw',
                },
            ]),
    ])
