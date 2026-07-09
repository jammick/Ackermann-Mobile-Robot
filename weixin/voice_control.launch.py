#!/usr/bin/env python3
"""
voice_control.launch.py - 语音交互模式 (唤醒词+离线+在线)

架构:
  r3plus_bringup → 底盘驱动
  mic_asr_node → Newmine USB 麦克风采集 + 火山引擎在线ASR → /asr_text
  voice_control_node → 命令词/唤醒词/LLM → /cmd_vel + /tts_text
  tts_player → 豆包 TTS V3 WebSocket → 3.5mm 音响

mic_asr_node 使用 arecord 采集 16kHz PCM，定时分片发送到火山引擎云端 ASR，
识别结果发布到 /asr_text topic，voice_control_node 订阅该 topic。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    declare_mic = DeclareLaunchArgument(
        'mic_name', default_value='plughw:CARD=Newmine,DEV=0',
        description='ALSA microphone device name (Newmine USB mic, card 2)'
    )

    declare_asr_key = DeclareLaunchArgument(
        'asr_api_key', default_value='bd865836-3f8e-4dfb-864d-41ba7ed875e6',
        description='Volcano Engine ASR API key (same as TTS key)'
    )

    declare_llm_key = DeclareLaunchArgument(
        'llm_api_key', default_value='ark-d6fd0c04-1191-4fb7-bea7-94d7f5ba83be-f0bf2',
        description='Volcano Engine LLM API key'
    )

    declare_tts_key = DeclareLaunchArgument(
        'tts_api_key', default_value='bd865836-3f8e-4dfb-864d-41ba7ed875e6',
        description='Doubao TTS API Key (X-Api-Key)'
    )

    declare_personality = DeclareLaunchArgument(
        'llm_personality', default_value='friendly',
        description='LLM personality: friendly / professional / cute / calm'
    )

    declare_language = DeclareLaunchArgument(
        'llm_language', default_value='zh',
        description='LLM response language: zh / en / ja'
    )

    declare_wakeup_enabled = DeclareLaunchArgument(
        'wakeup_enabled', default_value='false',
        description='Enable wakeup word mode'
    )

    declare_wakeup_word = DeclareLaunchArgument(
        'wakeup_word', default_value='你好小车',
        description='Wakeup word phrase'
    )

    # ---- 0. 底盘驱动 ----
    r3plus_bringup_dir = get_package_share_directory('r3plus_bringup')
    r3plus_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(r3plus_bringup_dir, 'launch', 'bringup.launch.py')
        ),
        launch_arguments={'use_rviz': 'false'}.items()
    )

    # ---- 1. 麦克风 ASR 节点 (火山引擎在线) ----
    mic_asr_node = Node(
        package='yahboomcar_ctrl',
        executable='mic_asr',
        output='screen',
        parameters=[
            {'mic_device': LaunchConfiguration('mic_name')},
            {'asr_api_key': LaunchConfiguration('asr_api_key')},
            {'chunk_sec': 2.0},
            {'asr_timeout': 20.0},
            {'asr_cooldown': 1.0},
            {'debug_vad': True},
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    # ---- 2. 语音控制节点 ----
    voice_ctrl_node = Node(
        package='yahboomcar_ctrl',
        executable='voice_control',
        output='screen',
        parameters=[
            {'vx': 0.3},
            {'wz': 0.5},
            {'cmd_duration': 2.0},
            {'mic_name': LaunchConfiguration('mic_name')},
            {'llm_api_key': LaunchConfiguration('llm_api_key')},
            {'llm_model': 'doubao-seed-evolving'},
            {'llm_personality': LaunchConfiguration('llm_personality')},
            {'llm_language': LaunchConfiguration('llm_language')},
            {'wakeup_enabled': LaunchConfiguration('wakeup_enabled')},
            {'wakeup_word': LaunchConfiguration('wakeup_word')},
            {'debug': True},
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    # ---- 3. TTS 播报节点 ----
    tts_node = Node(
        package='yahboomcar_ctrl',
        executable='tts_player',
        output='screen',
        parameters=[
            {'tts_api_key': LaunchConfiguration('tts_api_key')},
            {'tts_speaker': 'zh_female_vv_uranus_bigtts'},
            {'tts_resource_id': 'seed-tts-2.0'},
            {'tts_format': 'wav'},
            {'tts_speed': 0},
            {'tts_volume': 0},
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    return LaunchDescription([
        declare_mic,
        declare_asr_key,
        declare_llm_key,
        declare_tts_key,
        declare_personality,
        declare_language,
        declare_wakeup_enabled,
        declare_wakeup_word,
        r3plus_launch,
        mic_asr_node,
        voice_ctrl_node,
        tts_node,
    ])
