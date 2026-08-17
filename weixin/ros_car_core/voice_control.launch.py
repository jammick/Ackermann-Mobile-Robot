#!/usr/bin/env python3
"""
voice_control.launch.py - 语音交互模式 (唤醒词+离线+在线)

架构:
  r3plus_bringup → 底盘驱动
  mic_asr_node → Newmine USB 麦克风采集 + 火山引擎在线ASR → /asr/raw_text
  voice_control_node → 命令词/唤醒词/LLM → /cmd_vel + /tts_text
  tts_player → 豆包 TTS V3 WebSocket → 3.5mm 音响

mic_asr_node 使用 arecord 采集 16kHz PCM，定时分片发送到火山引擎云端 ASR，
原始识别只发布到 /asr/raw_text，voice_control_node 过滤后再公开。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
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
        'llm_api_key', default_value=EnvironmentVariable('ARK_API_KEY', default_value=''),
        description='Volcano Engine LLM API key'
    )

    declare_llm_model = DeclareLaunchArgument(
        'llm_model', default_value='doubao-seed-evolving',
        description='Volcano Engine Responses API model or endpoint ID'
    )

    declare_web_search = DeclareLaunchArgument(
        'web_search_enabled', default_value='true',
        description='Enable Volcano Engine web_search tool'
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

    declare_start_tts = DeclareLaunchArgument(
        'start_tts', default_value='true',
        description='Start the TTS player in this launch (manager uses a shared singleton)'
    )

    hobot_audio_config = PathJoinSubstitution([
        get_package_share_directory('yahboomcar_ctrl'), 'config', 'hobot_audio'])

    # ---- 0. Newmine capture + Horizon BPU ASR ----
    hobot_audio_node = Node(
        package='hobot_audio',
        executable='hobot_audio',
        output='screen',
        parameters=[
            {'config_path': hobot_audio_config},
            {'audio_pub_topic_name': '/hobot_audio/smart'},
            {'asr_pub_topic_name': '/hobot_audio/asr'},
        ],
        arguments=['--ros-args', '--log-level', 'info'],
    )

    hobot_asr_bridge_node = Node(
        package='yahboomcar_ctrl',
        executable='hobot_asr_bridge',
        output='screen',
        parameters=[{
            'input_topic': '/hobot_audio/asr',
            # Keep the post-playback echo filter short. The controller still
            # rejects TTS text, while a real wake word should be accepted at
            # the start of the next turn instead of being silently muted.
            'post_tts_guard_sec': 0.25,
            'asr_debounce_sec': 0.18,
        }],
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
            {'llm_model': LaunchConfiguration('llm_model')},
            {'web_search_enabled': LaunchConfiguration('web_search_enabled')},
            {'llm_personality': LaunchConfiguration('llm_personality')},
            {'llm_language': LaunchConfiguration('llm_language')},
            {'wakeup_enabled': LaunchConfiguration('wakeup_enabled')},
            {'wakeup_word': LaunchConfiguration('wakeup_word')},
            {'debug': False},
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
            {'tts_format': 'pcm'},
            {'tts_speed': 0},
            {'tts_volume': 0},
        ],
        arguments=['--ros-args', '--log-level', 'info'],
        condition=IfCondition(LaunchConfiguration('start_tts')),
    )

    return LaunchDescription([
        declare_mic,
        declare_asr_key,
        declare_llm_key,
        declare_llm_model,
        declare_web_search,
        declare_tts_key,
        declare_personality,
        declare_language,
        declare_wakeup_enabled,
        declare_wakeup_word,
        declare_start_tts,
        hobot_audio_node,
        hobot_asr_bridge_node,
        voice_ctrl_node,
        tts_node,
    ])
