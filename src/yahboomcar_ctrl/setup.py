from setuptools import setup
from glob import glob

package_name = 'yahboomcar_ctrl'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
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
            'voice_control = yahboomcar_ctrl.voice_control_node:main',
            'tts_player = yahboomcar_ctrl.tts_player_node:main',
            'image_to_compressed = yahboomcar_ctrl.image_to_compressed_node:main',
            'mic_asr = yahboomcar_ctrl.mic_asr_node:main',
        ],
    },
)

