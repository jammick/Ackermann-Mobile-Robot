from setuptools import setup
from glob import glob
import os

package_name = 'yahboomcar_ctrl'
config_files = [path for path in glob('config/*') if os.path.isfile(path)]

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', config_files),
        ('share/' + package_name + '/config/hobot_audio',
         glob('config/hobot_audio/*')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'keyboard_teleop = yahboomcar_ctrl.keyboard_teleop:main',
            'wall_escape_server = yahboomcar_ctrl.wall_escape_server:main',
            'person_follower = yahboomcar_ctrl.person_follower_node:main',
            'lidar_person_follower = yahboomcar_ctrl.lidar_person_follower_node:main',
            'voice_control = yahboomcar_ctrl.voice_control_node:main',
            'tts_player = yahboomcar_ctrl.tts_player_node:main',
            'music_player = yahboomcar_ctrl.music_player_node:main',
            'tour_guide = yahboomcar_ctrl.tour_guide_node:main',
            'map_pose_bridge = yahboomcar_ctrl.map_pose_bridge_node:main',
            'image_to_compressed = yahboomcar_ctrl.image_to_compressed_node:main',
            'mic_asr = yahboomcar_ctrl.mic_asr_node:main',
            'hobot_asr_bridge = yahboomcar_ctrl.hobot_asr_bridge_node:main',
            'gesture_remap = yahboomcar_ctrl.gesture_remap_node:main',
            'motion_arbiter = yahboomcar_ctrl.motion_arbiter_node:main',
            'follow_image_gate = yahboomcar_ctrl.follow_image_gate_node:main',
            'exhibit_vision = yahboomcar_ctrl.exhibit_vision_node:main',
            'navigation_human_monitor = yahboomcar_ctrl.navigation_human_monitor_node:main',
        ],
    },
)

