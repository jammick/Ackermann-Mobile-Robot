#!/usr/bin/env python3
"""
voice_control_node.py - 离线+在线语音交互控制节点

功能：
  - 离线命令词 + 模糊匹配
  - 火山方舟 Responses API + Web Search + Function Calling
  - 强制唤醒词门禁
  - 用户遥控优先级 (/user_control)
  - 固定对话 / 音乐控制 / 当前地图内的导航与导览
  - 时间和日期使用 Asia/Shanghai 时区在车端直接回答

修复记录:
  - 所有语音业务必须先通过唤醒词，未唤醒文本不会进入业务链路
  - TTS 播放期间屏蔽扬声器回声
  - TTS 播放结束后增加静音缓冲期，防止 ASR 录入自己的回声
  - LLM 查询增加超时保护，防止 _llm_busy 永久卡住
  - _on_voice_config 中 wakeup_enabled 类型安全处理
"""

import json
import random
import re
from difflib import SequenceMatcher
import subprocess
import math
import os
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from collections import deque
from datetime import datetime
from zoneinfo import ZoneInfo

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger, SetBool

# 离线命令词 + 语音应答
CMD_CONFIG = {
    "向前走": ("forward", "好的，向前走"),
    "向后退": ("backward", "好的，向后退"),
    "向左转": ("forward_left", "好的，向左前方走"),
    "向右转": ("forward_right", "好的，向右前方走"),
    "停止运动": ("stop", "好的，停车"),
    "前进": ("forward", "前进"),
    "后退": ("backward", "后退"),
    "左转": ("forward_left", "左前方走"),
    "右转": ("forward_right", "右前方走"),
    "停车": ("stop", "好的，停车"),
    "跟着我": ("follow", "好的，跟随模式"),
    "快一点": ("faster", "好的，加速"),
    "慢一点": ("slower", "好的，减速"),
    "往前走": ("forward", "往前走"),
    "往后退": ("backward", "往后退"),
    "过来": ("forward", "我过来了"),
    "回来": ("backward", "我回来了"),
    "向左走": ("forward_left", "向左走"),
    "向右走": ("forward_right", "向右走"),
    "你好": ("greet", "我在"),
    "你是谁": ("greet", "我是智能小车"),
    "你好小车": ("greet", "我在"),
    "开过来": ("forward", "我过来了"),
    "走开": ("backward", "好的，我退后"),
    "跟随": ("follow", "好的，跟随模式"),
    "跟着我走": ("follow", "好的，跟随模式"),
    "手势控制": ("gesture", "好的，手势模式"),
    "手势模式": ("gesture", "好的，手势模式"),
    "开启手势模式": ("gesture", ""),
    "打开手势模式": ("gesture", ""),
    "启动手势模式": ("gesture", ""),
    "进入手势模式": ("gesture", ""),
    "开始手势控制": ("gesture", ""),
    "用手势控制": ("gesture", ""),
    "视觉识别": ("vision", "好的，视觉识别"),
    "看一看看": ("vision", "好的，视觉识别"),
    "识别展牌": ("vision", ""),
    "读取展牌": ("vision", ""),
    "介绍展牌": ("vision", ""),
    "回家": ("navigate_to", "回家"),
    "回原点": ("navigate_to", "原点"),
}

FUZZY_FORWARD = {"过来", "靠近", "走近", "往前", "过来点", "走过来", "过来嘛", "到我这里来", "朝我走"}
FUZZY_BACK = {"退后", "往后", "退远", "走开", "走远", "离开", "往后退", "退后点", "离我远点", "回来"}
FUZZY_LEFT = {"往左", "左拐", "转左", "向左", "左边走", "往左边", "左转转", "左转弯", "左边转", "往左拐"}
FUZZY_RIGHT = {"往右", "右拐", "转右", "向右", "右边走", "往右边", "右转转", "右转弯", "右边转", "往右拐"}
FUZZY_STOP = {"停", "停下", "别动", "等待", "等等", "站住", "不要动", "停一下", "暂停", "停下来", "别走了", "不动"}
FUZZY_GREET = {"你好", "在吗", "小车", "哈喽", "喂", "嘿", "在不在"}
FUZZY_FASTER = {"快", "加速", "跑", "快点", "快一点", "再快", "提速"}
FUZZY_SLOWER = {"慢", "减速", "慢点", "慢一点", "再慢", "降速"}
RESTRICTED_MAPPING_PHRASES = {"建图", "开始建图", "创建地图", "画地图", "扫描建图", "扫图"}
RESTRICTED_MAP_SWITCH_PHRASES = {
    "导航", "带路", "引路", "开始导航", "开启导航",
    "加载地图", "切换地图", "打开地图", "换地图",
}
FUZZY_NAV = {"导航", "带路", "引路", "指路", "去哪里"}
FUZZY_FOLLOW = {"跟随", "跟着", "跟着我", "跟着走", "跟我走"}
FUZZY_GESTURE = {
    "手势", "比划", "手势控制", "开启手势", "打开手势",
    "启动手势", "进入手势", "开始手势", "用手势控制",
}
FUZZY_VISION = {
    "展牌", "铭牌", "展签", "视觉", "识别", "看一看看", "看到了什么", "看前面",
    "介绍眼前展品", "介绍这个展品", "识别眼前展品", "识别这个展品",
    "识别展牌", "读一下展牌", "读取展牌", "介绍这个展牌", "讲解这个展牌",
    "识别站牌", "读取站牌", "介绍站牌", "讲解站牌", "识别展台", "介绍展台",
}

GUIDE_CONFIRM_YES = (
    "是", "是的", "要", "要去", "去", "前往", "好", "好的", "可以", "继续",
    "继续走", "去下一站", "前往下一站", "下一站", "走", "走吧", "出发")
GUIDE_CONFIRM_NO = (
    "不", "不用", "不用了", "不要", "不去", "不去了", "不前往", "不了", "否",
    "不好", "结束", "结束导览", "停止", "停止导览", "到这里", "到这里吧")
GUIDE_RETRY_WORDS = ("重试", "再试一次", "重新导航", "再来一次")
STOP_ALL_PHRASES = (
    "停止全部功能", "关闭全部功能", "关闭所有功能",
    "停止所有功能", "全部停止", "全部停下")
STOP_ALL_CONFIRM_YES = ("确认", "确定", "是", "是的", "好的", "好", "执行")
STOP_ALL_CONFIRM_NO = ("取消", "不要", "不用", "不", "否", "算了")

WAKEUP_WAITING = 'wakeup'
WAKEUP_ACTIVE = 'active'
WAKEUP_TIMEOUT = 10.0
GUIDE_CONFIRM_TIMEOUT = 10.0
DEFAULT_LLM_MODEL = "doubao-seed-evolving"
WAKEUP_HOMOPHONE_GROUPS = (
    (
        "嘻", "西", "希", "熙", "吸", "溪", "茜", "细", "嘿",
        "喜", "洗", "兮", "夕", "惜", "析", "悉", "稀", "熄",
        "嬉", "晞", "犀", "席", "习", "锡", "膝", "曦", "谢",
    ),
    ("你", "您", "妮", "尼", "泥", "拟", "倪"),
    ("好", "号", "浩", "豪", "皓", "郝"),
    ("小", "晓", "校", "肖", "笑", "消", "萧", "孝"),
    ("车", "彻", "撤", "扯", "澈"),
)
XIXI_WAKEUP_ALIASES = (
    "嘻嘻", "西西", "希希", "熙熙", "吸吸", "溪溪", "茜茜",
    "细细", "嘿嘿", "喜喜", "洗洗", "兮兮", "夕夕", "惜惜",
    "悉悉", "稀稀", "嬉嬉", "习习", "曦曦", "谢谢",
    "西希", "希西", "嘻西", "西嘻", "嘿嘻", "嘻嘿", "嘿西",
    "西嘿", "星星", "醒醒", "欣欣", "心心", "新新",
    "七夕", "七喜", "栖息", "气息", "信息", "嬉戏", "嘻戏",
    "西戏", "细戏", "西夕", "希夕", "喜夕", "西熙", "希熙",
    "熙希", "息息", "七七", "琪琪", "奇奇", "齐齐", "祺祺",
    "期期", "西起", "喜气", "稀奇", "清晰",
    "嘻嘻小车", "西西小车", "希希小车", "嘿嘿小车",
    "xixi", "cici", "sisi", "heihei", "qiqi", "qixi", "cc", "c c",
)
WAKEUP_HOMOPHONE_MAP = {
    character: group[0]
    for group in WAKEUP_HOMOPHONE_GROUPS
    for character in group
}

# LLM 查询超时（秒）— 超时后自动恢复 _llm_busy
LLM_TIMEOUT = 90.0
# TTS playback needs different echo guards for the two audio paths. AEC keeps
# the microphone active, while direct speaker playback needs a short recovery.
ASR_MUTE_AFTER_TTS_AEC = 0.25
ASR_MUTE_AFTER_TTS_DIRECT = 0.80

# SenseVoice 输出解析正则
RE_ASR = re.compile(r'asr msg:\s*(.+?)[,\s]*$')
RE_CMD = re.compile(r'recv cmd word:\s*(.+?)\s*$')

MODE_LIST = ['slam', 'navigation', 'follow', 'gesture', 'voice', 'vision', 'music']


def _to_bool(val):
    """安全地将各种类型转为 bool，处理字符串 'false'/'0' 等情况"""
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        return val != 0
    if isinstance(val, str):
        return val.lower() not in ('false', '0', 'no', 'off', '')
    return bool(val)


def _matches_guide_reply(text, phrases):
    normalized = re.sub(r"[\s，。！？、,.!?]", "", str(text or ""))
    for phrase in phrases:
        if len(phrase) == 1 and normalized == phrase:
            return True
        if len(phrase) == 2 and (
                normalized == phrase or
                (normalized.startswith(phrase) and len(normalized) <= len(phrase) + 3)):
            return True
        if len(phrase) >= 3 and phrase in normalized:
            return True
    return False


class EmptyResponsesResult(RuntimeError):
    def __init__(self, result):
        self.status = str(result.get("status", ""))
        self.incomplete_details = result.get("incomplete_details") or {}
        self.output_types = [
            str(item.get("type", "")) for item in result.get("output", []) or []
            if isinstance(item, dict)
        ]
        super().__init__(
            "Responses API returned no text or function call "
            "(status=%s, output_types=%s, incomplete=%s)" % (
                self.status, self.output_types, self.incomplete_details))


class UnauthorizedActionResult(RuntimeError):
    pass


class VoiceControlNode(Node):

    def __init__(self):
        super().__init__("voice_control")

        self.declare_parameter("vx", 0.3)
        self.declare_parameter("wz", 0.5)
        self.declare_parameter("cmd_duration", 2.0)
        self.declare_parameter("llm_api_key", "")
        self.declare_parameter("llm_model", DEFAULT_LLM_MODEL)
        self.declare_parameter("web_search_enabled", True)
        self.declare_parameter("llm_personality", "friendly")
        self.declare_parameter("llm_language", "zh")
        self.declare_parameter("wakeup_enabled", True)
        self.declare_parameter("wakeup_word", "你好小车")
        self.declare_parameter("wakeup_aliases", "")
        self.declare_parameter("debug", True)
        self.declare_parameter("mic_name", "plughw:0,0")

        self._vx = self.get_parameter("vx").value
        self._wz = self.get_parameter("wz").value
        self._cmd_dur = self.get_parameter("cmd_duration").value
        self._llm_key = str(self.get_parameter("llm_api_key").value or os.environ.get("ARK_API_KEY", "")).strip()
        configured_model = str(self.get_parameter("llm_model").value or "").strip()
        self._llm_model = configured_model or DEFAULT_LLM_MODEL
        self._web_search_enabled = _to_bool(self.get_parameter("web_search_enabled").value)
        self._web_search_available = None
        self._llm_personality = self.get_parameter("llm_personality").value
        self._llm_language = self.get_parameter("llm_language").value
        self._llm_enabled = bool(self._llm_key)
        self._debug = self.get_parameter("debug").value
        self._mic_name = self.get_parameter("mic_name").value

        self._wakeup_enabled = _to_bool(
            self.get_parameter("wakeup_enabled").value)
        self._wakeup_word = self.get_parameter("wakeup_word").value
        self._wakeup_aliases = self._parse_wakeup_aliases(
            self.get_parameter("wakeup_aliases").value)
        self._wakeup_state = (
            WAKEUP_WAITING if self._wakeup_enabled else WAKEUP_ACTIVE)
        self._wakeup_timer = None
        self._wakeup_deadline = 0.0
        self._music_conversation_active = False
        self._release_music_after_tts = False
        self._runtime_state = (
            "waiting_wakeup" if self._wakeup_enabled else "listening")
        self._runtime_message = "等待语音输入"
        self._runtime_error_code = ""
        self._instance_id = "voice_" + uuid.uuid4().hex
        self._config_revision = 0
        self._conversation_session_id = ""
        self._conversation_sequence = 0
        self._capture_state = "listening"
        # SenseVoice publishes its final text and a trailing `recognizing`
        # status on separate ROS topics.  Topic delivery order is not global,
        # so remember the text hand-off and ignore that stale status below.
        self._last_asr_raw_at = 0.0
        self._audio_mode = "unavailable"
        self._audio_status = {}

        self._fixed_dialogues = []
        self._user_active = False
        self._user_pause_timer = None
        self._waypoints = []
        self._tour_routes = []
        self._guide_configs = {}
        self._guide_context = {}
        self._catalog_map_name = ""
        self._catalog_session_id = ""
        self._pending_waypoint_catalog = None
        self._pending_route_catalog = None
        self._catalog_waypoints_ready = False
        self._catalog_routes_ready = False
        self._guide_status = {}
        self._guide_runtime_at = 0.0
        self._guide_nav_ready = False
        self._gesture_status_at = 0.0
        self._gesture_launch_pending = False
        self._gesture_launch_started_at = 0.0
        self._follow_status_at = 0.0
        self._follow_launch_pending = False
        self._follow_launch_started_at = 0.0
        self._exhibit_pending_request_id = ''
        self._exhibit_pending_timer = None
        self._exhibit_status = {}
        self._exhibit_status_at = 0.0
        self._guide_dialog_state = "idle"
        self._guide_prompt_key = ""
        self._guide_confirmation_timer = None
        self._guide_confirmation_deadline = 0.0
        self._guide_confirmation_focus = False
        self._follow_confirmation_timer = None
        self._follow_confirmation_deadline = 0.0
        self._follow_confirmation_key = ""
        self._follow_confirmation_prompt = ""
        self._follow_confirmation_armed = False
        self._guide_start_generation = 0
        self._guide_lock = threading.RLock()
        self._map_pose = None
        self._map_pose_received_at = 0.0
        self._previous_response_id = ""
        self._llm_lock = threading.Lock()
        self._llm_state_lock = threading.Lock()
        self._llm_generation = 0
        self._voice_config_ready = True
        self._tts_config_ready = True
        self._config_ready = True
        self._voice_config_id = ""
        self._tts_config_id = ""
        self._pending_speech = None
        self._pending_speech_meta = {}
        self._pending_speech_at = 0.0
        self._config_lock = threading.RLock()
        self._music_status = {}
        self._music_library = []
        self._music_focus_timer = None
        self._pending_stop_all = False
        self._pending_stop_all_timer = None
        self._post_tts_action = None

        self._start_clients = {}
        self._stop_clients = {}
        for mode in MODE_LIST:
            if mode not in ('slam', 'navigation'):
                self._start_clients[mode] = self.create_client(Trigger, '/start_' + mode)
            self._stop_clients[mode] = self.create_client(Trigger, '/stop_' + mode)
        # base 不在 MODE_LIST 中但需要用到（确保底盘驱动在运行）
        self._start_clients['base'] = self.create_client(Trigger, '/start_base')
        self._stop_clients['base'] = self.create_client(Trigger, '/stop_base')
        self._start_clients['guide'] = self.create_client(Trigger, '/start_guide')

        self._status_client = self.create_client(Trigger, '/r3plus/status')
        self._stop_all_client = self.create_client(Trigger, '/stop_all')
        self._music_focus_client = self.create_client(SetBool, '/music/audio_focus')

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel_voice", 10)
        self._tts_pub = self.create_publisher(String, "/tts_text", 10)
        self._tts_stop_pub = self.create_publisher(Empty, "/tts_stop", 10)
        self._tts_interrupt_pub = self.create_publisher(
            String, "/tts_interrupt", 10)
        self._voice_pub = self.create_publisher(String, "/voice_select", 10)
        self._asr_pub = self.create_publisher(String, "/asr_text", 10)
        self._status_pub = self.create_publisher(String, "/feature_status", 10)
        self._goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self._guide_pub = self.create_publisher(String, "/guide/command", 10)
        self._guide_catalog_status_pub = self.create_publisher(
            String, "/guide/catalog_status", 10)
        self._follow_pub = self.create_publisher(String, "/follow/command", 10)
        self._exhibit_pub = self.create_publisher(String, "/exhibit/command", 10)
        self._music_pub = self.create_publisher(String, "/music/command", 10)
        self._llm_status_pub = self.create_publisher(String, "/llm_status", 10)
        self._llm_response_pub = self.create_publisher(String, "/llm_response", 10)
        self._voice_runtime_pub = self.create_publisher(
            String, "/voice/runtime_status", 10)
        self._conversation_pub = self.create_publisher(
            String, "/conversation/event", 10)
        self._audio_focus_pub = self.create_publisher(
            String, "/audio/focus", 10)

        cached_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._config_sub = self.create_subscription(
            String, "/voice_config", self._on_voice_config, 10)
        self._cached_config_sub = self.create_subscription(
            String, "/voice/config_cached", self._on_voice_config, cached_qos)
        self._tts_config_observer = self.create_subscription(
            String, "/tts_config", self._on_tts_config_observed, 10)
        self._cached_tts_config_observer = self.create_subscription(
            String, "/tts/config_cached", self._on_tts_config_observed, cached_qos)
        self._user_control_sub = self.create_subscription(
            String, "/user_control", self._on_user_control, 10)
        self._waypoints_sub = self.create_subscription(
            String, "/waypoints", self._on_waypoints, 10)
        self._tour_routes_sub = self.create_subscription(
            String, "/tour_routes", self._on_tour_routes, 10)
        self._guide_configs_sub = self.create_subscription(
            String, "/guide_configs", self._on_guide_configs, 10)
        self._guide_context_sub = self.create_subscription(
            String, "/guide_context", self._on_guide_context, 10)
        self._guide_status_sub = self.create_subscription(
            String, "/guide/status", self._on_guide_status, 10)
        self.create_subscription(
            String, "/gesture/status", self._on_gesture_status, 10)
        self._follow_status_sub = self.create_subscription(
            String, "/follow/status", self._on_follow_status, 10)
        self.create_subscription(
            String, '/exhibit/status', self._on_exhibit_status, 10)
        self._map_pose_sub = self.create_subscription(
            PoseStamped, "/map_pose", self._on_map_pose, 10)
        self.create_subscription(String, '/music/status', self._on_music_status, 10)
        self.create_subscription(String, '/music/library', self._on_music_library, 10)
        self.create_subscription(String, '/llm/test', self._on_llm_test, 10)
        self.create_subscription(String, '/audio/status', self._on_audio_status, 10)

        self._cmd_timer = None
        self._repeat_timer = None
        self._llm_busy = False
        self._llm_busy_time = 0.0  # LLM 开始忙碌的时间戳，用于超时保护
        self._running = True
        self._sensevoice_proc = None
        self._sub_proc = None
        self._sub_mode = None
        self._last_text = ""
        self._last_time = 0.0
        self._current_cmd = None
        self._tts_active = False
        self._tts_pending = False
        self._current_tts_text = ""
        self._last_tts_text = ""
        self._last_tts_finished_at = 0.0
        self._recent_tts_texts = deque(maxlen=4)
        self._tts_timer = None  # TTS 兜底 Timer（/tts_done 到达时取消）
        self._tts_done_time = 0.0  # TTS 播放结束的时间戳
        self._nav_active = False
        self._nav_active_timer = None  # 60s watchdog for nav_active

        self.create_subscription(String, '/tts_done', self._on_tts_done, 10)
        self.create_subscription(String, '/tts_started', self._on_tts_started, 10)
        # The player always reports a terminal playback state, including
        # output-device and network failures.  /tts_done alone cannot express
        # that distinction and used to leave the dialogue state speaking.
        self.create_subscription(
            String, '/tts/playback_state', self._on_tts_playback_state, 10)
        self.create_subscription(String, '/nav_status', self._on_nav_status, 10)
        self.create_subscription(String, '/asr_status', self._on_asr_status, 10)
        # Raw ASR is private to the voice controller. Only accepted utterances
        # are republished on /asr_text and /conversation/event.
        self.create_subscription(String, '/asr/raw_text', self._on_asr_raw_text, 10)
        self._start_sensevoice()
        self._status_timer = self.create_timer(2.0, self._publish_status)
        self._voice_runtime_timer = self.create_timer(
            1.0, self._publish_voice_runtime_status)

        status = "离线命令词"
        if self._llm_enabled:
            status += " + 在线LLM(火山引擎)"
        wakeup_status = "唤醒词=" + self._wakeup_word if self._wakeup_enabled else "无唤醒(直接对话)"
        self.get_logger().info("VoiceControl ready: %s, %s, vx=%s, wz=%s" % (status, wakeup_status, self._vx, self._wz))
        self._build_system_prompt()
        self._check_system_time_sync()

    def _check_system_time_sync(self):
        try:
            result = subprocess.run(
                ["timedatectl", "show", "-p", "NTPSynchronized", "--value"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=2)
            synchronized = result.returncode == 0 and result.stdout.strip().lower() == "yes"
            if synchronized:
                self.get_logger().info("System clock synchronized; local time zone=Asia/Shanghai")
            else:
                self.get_logger().warn("System clock is not NTP synchronized; time answers may be inaccurate")
        except Exception as exc:
            self.get_logger().warn("Unable to check system clock synchronization: %s" % exc)

    # ============ 点位管理 ============

    def _on_waypoints(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                map_name = str(data.get("mapName", ""))
                session_id = str(data.get("sessionId", ""))
                items = data.get("items", [])
                if not isinstance(items, list):
                    self.get_logger().warn("Rejected invalid waypoint catalog")
                    return
                if not self._catalog_matches_context(map_name, session_id):
                    self._pending_waypoint_catalog = (
                        map_name, session_id, items)
                    self.get_logger().info(
                        "Buffered waypoint catalog until map context is ready")
                    return
                data = items
                self._catalog_map_name = map_name
                self._catalog_session_id = session_id
            elif isinstance(data, list):
                map_name = str(self._guide_context.get("mapName", ""))
                session_id = str(self._guide_context.get("sessionId", ""))
                if not self._catalog_matches_context(map_name, session_id):
                    return
                if any(str(item.get("mapName", "")) != map_name for item in data):
                    self.get_logger().warn("Rejected mixed-map legacy waypoint catalog")
                    return
                self._catalog_map_name = map_name
                self._catalog_session_id = session_id
            else:
                return
            self._waypoints = data
            self._catalog_waypoints_ready = True
            names = [w.get("name", "?") for w in data]
            self.get_logger().info("Waypoints updated: %d points — %s" % (len(data), ", ".join(names[:5])))
            self._build_system_prompt()
            self._publish_catalog_status()
        except Exception as e:
            self.get_logger().warn("Waypoints parse error: %s" % e)

    def _find_waypoint(self, name):
        if not self._waypoints:
            return None, 0
        name = name.strip()
        best = None
        best_score = 0
        for wp in self._waypoints:
            wp_name = wp.get("name", "")
            if name == wp_name:
                return wp, 100
            if name in wp_name or wp_name in name:
                score = min(len(name), len(wp_name)) * 10
                if score > best_score:
                    best = wp
                    best_score = score
        return best, best_score

    def _on_tour_routes(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                map_name = str(data.get("mapName", ""))
                session_id = str(data.get("sessionId", ""))
                items = data.get("items", [])
                if not isinstance(items, list):
                    self.get_logger().warn("Rejected invalid route catalog")
                    return
                if not self._catalog_matches_context(map_name, session_id):
                    self._pending_route_catalog = (
                        map_name, session_id, items)
                    self.get_logger().info(
                        "Buffered route catalog until map context is ready")
                    return
                data = items
            elif isinstance(data, list):
                map_name = str(self._guide_context.get("mapName", ""))
                session_id = str(self._guide_context.get("sessionId", ""))
                if not self._catalog_matches_context(map_name, session_id):
                    return
                if any(str(item.get("mapName", "")) != map_name for item in data):
                    self.get_logger().warn("Rejected mixed-map legacy route catalog")
                    return
            else:
                return
            self._tour_routes = data
            self._catalog_routes_ready = True
            self.get_logger().info("Tour routes updated: %d" % len(data))
            self._build_system_prompt()
            self._publish_catalog_status()
        except Exception as e:
            self.get_logger().warn("Tour routes parse error: %s" % e)

    def _on_guide_configs(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self._guide_configs = data
                self.get_logger().info("Guide configs updated: %d maps" % len(data))
        except Exception as e:
            self.get_logger().warn("Guide configs parse error: %s" % e)

    def _on_guide_context(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError("context must be an object")
            pose = data.get("localizationPose")
            if pose is not None and not isinstance(pose, dict):
                raise ValueError("localizationPose must be an object")
            previous = (
                str(self._guide_context.get("mapName", "")),
                str(self._guide_context.get("sessionId", "")),
            )
            current = (str(data.get("mapName", "")), str(data.get("sessionId", "")))
            self._guide_context = data
            if previous != current or not self._context_is_ready():
                self._waypoints = []
                self._tour_routes = []
                self._catalog_map_name = ""
                self._catalog_session_id = ""
                self._catalog_waypoints_ready = False
                self._catalog_routes_ready = False
                self._build_system_prompt()
            self._apply_pending_guide_catalogs()
            self._publish_catalog_status()
            self.get_logger().info(
                "Guide context updated: map=%s default_route=%s" % (
                    data.get("mapName", ""), data.get("defaultRouteId", "")))
        except Exception as e:
            self.get_logger().warn("Guide context parse error: %s" % e)

    def _context_is_ready(self):
        return bool(
            self._guide_context.get("mapLoaded") is True and
            self._guide_context.get("localizationReady") is True and
            str(self._guide_context.get("mapName", "")) and
            str(self._guide_context.get("sessionId", ""))
        )

    def _catalog_matches_context(self, map_name, session_id):
        return bool(
            self._context_is_ready() and
            str(map_name) == str(self._guide_context.get("mapName", "")) and
            str(session_id) == str(self._guide_context.get("sessionId", ""))
        )

    def _publish_catalog_status(self):
        map_name = str(self._guide_context.get("mapName", ""))
        session_id = str(self._guide_context.get("sessionId", ""))
        accepted = bool(
            self._catalog_matches_context(map_name, session_id) and
            self._catalog_waypoints_ready and self._catalog_routes_ready)
        message = String()
        message.data = json.dumps({
            "mapName": map_name,
            "sessionId": session_id,
            "accepted": accepted,
            "waypointCount": len(self._waypoints) if accepted else 0,
            "routeCount": len(self._tour_routes) if accepted else 0,
            "at": int(time.time() * 1000),
        }, ensure_ascii=False)
        self._guide_catalog_status_pub.publish(message)

    def _apply_pending_guide_catalogs(self):
        changed = False
        pending = self._pending_waypoint_catalog
        if pending and self._catalog_matches_context(pending[0], pending[1]):
            self._waypoints = pending[2]
            self._catalog_map_name = pending[0]
            self._catalog_session_id = pending[1]
            self._pending_waypoint_catalog = None
            self._catalog_waypoints_ready = True
            names = [str(item.get("name", "?")) for item in self._waypoints]
            self.get_logger().info(
                "Applied buffered waypoints: %d points — %s" % (
                    len(self._waypoints), ", ".join(names[:5])))
            changed = True

        pending = self._pending_route_catalog
        if pending and self._catalog_matches_context(pending[0], pending[1]):
            self._tour_routes = pending[2]
            self._pending_route_catalog = None
            self._catalog_routes_ready = True
            self.get_logger().info(
                "Applied buffered tour routes: %d" % len(self._tour_routes))
            changed = True

        if changed:
            self._build_system_prompt()
            self._publish_catalog_status()

    def _on_map_pose(self, msg):
        try:
            orientation = msg.pose.orientation
            yaw = math.atan2(
                2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
            )
            self._map_pose = {
                "x": float(msg.pose.position.x),
                "y": float(msg.pose.position.y),
                "yaw": yaw,
            }
            self._map_pose_received_at = time.time()
        except Exception:
            pass

    def _guide_config_for_map(self, map_name):
        config = self._guide_configs.get(str(map_name or ""), {})
        advance_mode = str(config.get("advanceMode", "")).strip().lower()
        if advance_mode not in ("auto", "voice_confirm", "manual"):
            if "autoAdvance" in config:
                advance_mode = "auto" if config.get("autoAdvance") is not False else "manual"
            else:
                advance_mode = "voice_confirm"
        return {
            "narrationEnabled": config.get("narrationEnabled", True) is not False,
            "advanceMode": advance_mode,
            "autoAdvance": advance_mode == "auto",
            "advanceDelay": config.get("advanceDelay", 1),
            "defaultRouteId": str(config.get("defaultRouteId", "")),
        }

    def _find_route(self, name):
        name = self._normalize_route_name(name)
        if not name:
            return None, 0
        best = None
        best_score = 0
        for route in self._tour_routes:
            route_name = self._normalize_route_name(str(route.get("name", "")))
            if not route_name:
                continue
            if name == route_name:
                return route, 100
            if name in route_name or route_name in name:
                score = min(len(name), len(route_name)) * 10
                if score > best_score:
                    best = route
                    best_score = score
                continue
            if len(name) >= 2 and len(route_name) >= 2:
                distance = self._levenshtein(name, route_name)
                max_len = max(len(name), len(route_name))
                if distance <= max(1, max_len // 3):
                    score = (max_len - distance) * 8
                    if score > best_score:
                        best = route
                        best_score = score
        return best, best_score

    @staticmethod
    def _normalize_route_name(name):
        name = str(name or "").strip()
        name = re.sub(r"[\s，。！？、,.!?：:；;《》‘’\"']+", "", name)
        for source, target in (
                ("倒览", "导览"), ("到览", "导览"), ("道览", "导览"),
                ("导揽", "导览"), ("捣乱", "导览"), ("导乱", "导览"),
                ("倒乱", "导览"), ("到乱", "导览"), ("路现", "路线"), ("录线", "路线"),
                ("游揽", "游览"), ("参官", "参观")):
            name = name.replace(source, target)
        for prefix in ("请", "麻烦", "帮我", "给我", "我要", "我想", "现在"):
            if name.startswith(prefix) and len(name) > len(prefix):
                name = name[len(prefix):]
        for filler in ("一下", "一遍", "吧", "好吗", "可以吗"):
            if name.endswith(filler) and len(name) > len(filler):
                name = name[:-len(filler)]
        for suffix in ("导览路线", "导览", "路线", "讲解", "介绍"):
            if name.endswith(suffix) and len(name) > len(suffix):
                name = name[:-len(suffix)]
                break
        digit_map = {"一": "1", "二": "2", "三": "3", "四": "4", "五": "5",
                     "六": "6", "七": "7", "八": "8", "九": "9", "十": "10"}
        for ch, digit in digit_map.items():
            name = name.replace(ch, digit)
        return name.strip()

    @staticmethod
    def _levenshtein(s1, s2):
        if len(s1) < len(s2):
            return VoiceControlNode._levenshtein(s2, s1)
        if not s2:
            return len(s1)
        previous = list(range(len(s2) + 1))
        for i, c1 in enumerate(s1):
            current = [i + 1]
            for j, c2 in enumerate(s2):
                insertions = previous[j + 1] + 1
                deletions = current[j] + 1
                substitutions = previous[j] + (c1 != c2)
                current.append(min(insertions, deletions, substitutions))
            previous = current
        return previous[-1]

    def _resolve_route_waypoints(self, route):
        by_id = {str(w.get("id", "")): w for w in self._waypoints}
        route_ids = [str(wp_id) for wp_id in route.get("waypointIds", [])]
        if not route_ids:
            return [], "这条导览路线没有点位"
        missing = [wp_id for wp_id in route_ids if wp_id not in by_id]
        if missing:
            return [], "这条导览路线的点位数据不完整"
        waypoints = [by_id[wp_id] for wp_id in route_ids]
        map_name = str(route.get("mapName", ""))
        if not map_name or any(str(w.get("mapName", "")) != map_name for w in waypoints):
            return [], "这条导览路线包含其他地图的点位"
        if any(str(w.get("calibrationState", "valid")) != "valid" for w in waypoints):
            return [], "这条路线包含待校准点位，请先在地图页面重新采集"
        return waypoints, ""

    def _publish_guide_command(self, payload):
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._guide_pub.publish(msg)

    def _guide_start_is_current(self, generation):
        with self._guide_lock:
            return generation == self._guide_start_generation

    def _cancel_pending_guide_start(self):
        with self._guide_lock:
            self._guide_start_generation += 1

    def _navigation_ready_for_guide(self, map_name):
        return (
            self._context_is_ready() and
            str(self._guide_context.get("mapName", "")) == str(map_name) and
            str(self._catalog_map_name) == str(map_name) and
            str(self._catalog_session_id) == str(self._guide_context.get("sessionId", "")) and
            self._map_pose is not None and
            time.time() - self._map_pose_received_at <= 2.0
        )

    def _start_guide_after_navigation(self, payload, acknowledgement):
        map_name = str(payload.get("mapName", ""))
        session_id = str(payload.get("sessionId", ""))
        active_session = str(self._guide_context.get("sessionId", ""))
        if not self._navigation_ready_for_guide(map_name) or session_id != active_session:
            self._say("请先在导航页面手动加载并定位地图")
            return
        payload["sessionId"] = active_session
        with self._guide_lock:
            self._guide_start_generation += 1
            generation = self._guide_start_generation
            self._guide_dialog_state = "navigating"
        client = self._start_clients.get('guide')

        def wait_and_publish():
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                if not self._guide_start_is_current(generation):
                    return
                if (time.monotonic() - self._guide_runtime_at <= 3.0 and
                        self._guide_nav_ready):
                    self._publish_guide_command(payload)
                    self._set_nav_active(True)
                    if acknowledgement:
                        self._say(acknowledgement)
                    return
                time.sleep(0.2)
            if self._guide_start_is_current(generation):
                with self._guide_lock:
                    self._guide_dialog_state = "idle"
                self._say("导览控制器或导航服务尚未就绪，请稍后重试")

        def start_waiting():
            threading.Thread(target=wait_and_publish, daemon=True).start()

        if client is None:
            self._say("导览控制服务不可用")
            return
        if client.service_is_ready():
            future = client.call_async(Trigger.Request())
            future.add_done_callback(
                lambda done: start_waiting() if done.result().success else
                self._say("导览控制器启动失败"))
        else:
            def wait_service():
                if client.wait_for_service(timeout_sec=3.0):
                    future = client.call_async(Trigger.Request())
                    future.add_done_callback(
                        lambda done: start_waiting() if done.result().success else
                        self._say("导览控制器启动失败"))
                else:
                    self._say("导览控制服务未就绪")
            threading.Thread(target=wait_service, daemon=True).start()

    def _start_route(self, route):
        waypoints, error = self._resolve_route_waypoints(route)
        if error:
            self._say(error)
            return
        map_name = str(route.get("mapName", ""))
        payload = {
            "action": "start_route",
            "requestId": str(uuid.uuid4()),
            "routeId": str(route.get("id", "")),
            "mapName": map_name,
            "sessionId": str(self._guide_context.get("sessionId", "")),
            "guideConfig": self._guide_config_for_map(map_name),
            "waypoints": waypoints,
        }
        self._start_guide_after_navigation(
            payload, "开始%s导览" % route.get("name", "当前路线"))

    def _start_default_tour(self):
        map_name = str(self._guide_context.get("mapName", ""))
        if not self._context_is_ready() or not map_name:
            self._say("请先在导航页面手动加载并定位地图")
            return
        routes = [r for r in self._tour_routes
                  if not map_name or str(r.get("mapName", "")) == map_name]
        if not routes:
            self._say("当前地图没有可用的导览路线")
            return
        config = self._guide_config_for_map(map_name)
        default_id = str(
            self._guide_context.get("defaultRouteId", "") or
            config.get("defaultRouteId", ""))
        route = next((r for r in routes if str(r.get("id", "")) == default_id), None)
        if route is None and len(routes) == 1:
            route = routes[0]
        if route is not None:
            self._start_route(route)
            return
        with self._guide_lock:
            self._guide_dialog_state = "awaiting_route"
        names = "、".join(str(r.get("name", "未命名路线")) for r in routes[:6])
        self._say("有多条导览路线，请说出路线名称。可选路线有：%s" % names)

    def _handle_guide_phrase(self, text):
        # ASR frequently returns homophones for these domain words. Canonical
        # intent text is used only for command matching; stored route names and
        # the user's chat text remain unchanged.
        intent_text = str(text or "")
        for source, target in (
                ("倒览", "导览"), ("到览", "导览"), ("道览", "导览"),
                ("导揽", "导览"), ("路现", "路线"), ("录线", "路线"),
                ("游揽", "游览"), ("参官", "参观"), ("开时", "开始")):
            intent_text = intent_text.replace(source, target)
        text = intent_text
        norm = self._normalize_command_text(text)
        controls = [
            (("暂停导览", "暂停讲解", "暂停一下", "等一下导览"), "pause", "导览已暂停"),
            (("继续导览", "继续讲解", "接着讲", "继续吧"), "resume", "继续导览"),
            (("跳过讲解", "跳过本站", "跳过这个", "跳过"), "skip", "已跳过本站"),
            (("停止导览", "结束导览", "停止讲解", "结束讲解", "结束"), "stop", "导览已停止"),
        ]
        for phrases, action, reply in controls:
            if any(phrase in text or phrase in norm for phrase in phrases):
                if action == "stop":
                    self._cancel_pending_guide_start()
                    with self._guide_lock:
                        self._guide_dialog_state = "idle"
                if action == "resume":
                    self._resume_guide_after_stopping_gesture()
                    return True
                self._publish_guide_command({"action": action, "requestId": str(uuid.uuid4())})
                self._say(reply)
                return True

        if "下一站" in text or "前往下一站" in text or "下一站" in norm:
            current_state = str(self._guide_status.get("state", ""))
            action = "next" if current_state == "waiting_next" else "skip"
            self._publish_guide_command({"action": action, "requestId": str(uuid.uuid4())})
            self._say("前往下一站")
            return True

        guide_intent = any(word in norm for word in (
            "导览", "路线", "参观", "游览", "讲解", "介绍"))
        if guide_intent:
            # Prefer an explicitly spoken route name before interpreting
            # generic phrases such as "start a tour".
            named_routes = sorted(
                self._tour_routes,
                key=lambda item: len(self._normalize_command_text(
                    str(item.get("name", "")))),
                reverse=True,
            )
            for route in named_routes:
                route_name = self._normalize_command_text(
                    str(route.get("name", "")))
                if len(route_name) >= 2 and route_name in norm:
                    self._start_route(route)
                    return True

        generic_saved_routes = (
            "已保存的路线", "已保存路线", "保存的路线", "保存路线",
            "当前路线", "默认路线", "已有路线", "现有路线",
            "导览路线", "路线导览", "开始路线",
        )
        if guide_intent and any(phrase in norm for phrase in generic_saved_routes):
            self._start_default_tour()
            return True

        start_phrases = (
            "开始导览", "一键导览", "开始讲解", "开始介绍",
            "参观一下", "导览一下", "讲解一下", "介绍路线",
            "带我逛逛", "走走看看", "游览一下", "打开导览",
            "启动导览", "开启导览", "执行导览", "运行导览",
            "开始路线", "启动路线", "执行路线", "按路线导览",
            "走导览路线", "开始参观", "带我们参观", "带我看看",
            "开始游览", "开始讲解路线", "播放导览路线")
        if (any(phrase in text or phrase in norm for phrase in start_phrases)
                or text.strip() in (
                    "带我参观", "带我们参观", "参观", "导览", "讲解",
                    "开始路线", "参观路线", "讲解路线")):
            self._start_default_tour()
            return True

        target = None
        patterns = (
            r"开始(.+?)导览", r"开始(.+?)讲解", r"开始(.+?)介绍",
            r"(?:打开|启动|开启|执行|运行)(.+?)导览",
            r"(?:打开|启动|开启|执行|运行)(.+?)路线",
            r"(.+?)导览路线", r"(.+?)导览", r"导览(.+?)路线", r"导览(.+)",
            r"讲解(.+)", r"介绍(.+)",
            r"带(?:我|我们)参观(.+)", r"带我逛(.+)", r"参观(.+)",
            r"游览(.+)", r"按(.+?)路线", r"走(.+?)路线")
        for pat in patterns:
            match = re.search(pat, text)
            if not match:
                continue
            candidate = match.group(1).strip()
            if candidate and candidate not in ("一下", "吧", "了", "的", "路线"):
                target = candidate
                break
        if not target:
            return False
        if self._normalize_route_name(target) in (
                "已保存的", "已保存", "保存的", "保存", "当前",
                "当前的", "默认", "默认的", "已有", "现有", "这条"):
            self._start_default_tour()
            return True
        route, score = self._find_route(target)
        if route is None or score == 0:
            self._say("没有找到%s导览路线" % target)
            return True
        self._start_route(route)
        return True

    def _resume_guide_after_stopping_gesture(self):
        client = self._stop_clients.get('gesture')

        def resume():
            action = (
                "next" if str(self._guide_status.get("state", "")) == "waiting_next"
                else "resume")
            self._publish_guide_command({
                "action": action, "requestId": str(uuid.uuid4())})
            self._say("继续导览")

        if client is None:
            resume()
            return

        def on_done(future):
            try:
                result = future.result()
                if not result.success:
                    self._say("手势模式停止失败，暂未恢复导览")
                    return
            except Exception:
                self._say("手势模式停止服务不可用，暂未恢复导览")
                return
            time.sleep(0.2)
            resume()

        if client.service_is_ready():
            client.call_async(Trigger.Request()).add_done_callback(on_done)
        else:
            def wait_service():
                if client.wait_for_service(timeout_sec=2.0):
                    client.call_async(Trigger.Request()).add_done_callback(on_done)
                else:
                    self._say("手势模式停止服务未就绪，暂未恢复导览")
            threading.Thread(target=wait_service, daemon=True).start()

    def _navigate_to_waypoint(self, name):
        wp, score = self._find_waypoint(name)
        if wp is None or score == 0:
            available = ", ".join([w.get("name", "?") for w in self._waypoints[:8]])
            if available:
                self._say("没找到%s，可用的点位有：%s" % (name, available))
            else:
                self._say("没有保存的点位，请先在地图页面添加")
            return
        wp_name = wp.get("name", name)
        if str(wp.get("calibrationState", "valid")) != "valid":
            self._say("%s点位需要重新采集，请先在地图页面校准" % wp_name)
            return
        self.get_logger().info("Guide navigating to '%s'" % wp_name)
        payload = {
            "action": "start_single",
            "requestId": str(uuid.uuid4()),
            "mapName": str(wp.get("mapName", "")),
            "sessionId": str(self._guide_context.get("sessionId", "")),
            "guideConfig": self._guide_config_for_map(wp.get("mapName", "")),
            "waypoint": wp,
        }
        self._start_guide_after_navigation(payload, "好的，导航到%s" % wp_name)

    # ============ 用户控制优先级 ============

    def _on_user_control(self, msg):
        state = msg.data.strip()
        if state == "active":
            self._user_active = True
            if self._repeat_timer is not None:
                self._repeat_timer.cancel()
                self._repeat_timer = None
            if self._cmd_timer is not None:
                self._cmd_timer.cancel()
                self._cmd_timer = None
            self._current_cmd = None
            self.get_logger().info("User control active — pausing voice motion")
        elif state == "idle":
            self._user_active = False
            if self._user_pause_timer is not None:
                self._user_pause_timer.cancel()
                self._user_pause_timer = None
            self.get_logger().info("User control idle — voice motion resumed")

    # ============ 唤醒词 ============

    @staticmethod
    def _parse_wakeup_aliases(value):
        if isinstance(value, list):
            raw_items = value
        else:
            raw_items = re.split(r"[,，、;\s]+", str(value or ""))
        aliases = []
        for item in raw_items:
            alias = str(item or "").strip()
            if alias and alias not in aliases:
                aliases.append(alias)
        return aliases[:20]

    def _wakeup_candidates(self):
        candidates = {str(self._wakeup_word or "").strip()}
        candidates.update(self._wakeup_aliases)
        configured = self._canonicalize_wakeup(self._wakeup_word)
        if configured == self._canonicalize_wakeup("嘻嘻"):
            candidates.update(XIXI_WAKEUP_ALIASES)
        for word in list(candidates):
            if len(word) == 2 and word[0] == word[1]:
                for group in WAKEUP_HOMOPHONE_GROUPS:
                    if word[0] in group:
                        candidates.update(char * 2 for char in group)
        return sorted((item for item in candidates if item), key=len, reverse=True)

    @staticmethod
    def _canonicalize_wakeup(value):
        return "".join(
            WAKEUP_HOMOPHONE_MAP.get(character, character)
            for character in str(value or "").lower())

    def _extract_wakeup(self, text, require_prefix=False):
        original = str(text or "")
        trimmed = original.lstrip(" ，。！？、,.!?")
        # Allow a short natural hesitation before the wake word without
        # accepting a wake word buried in an arbitrary sentence.
        trimmed = re.sub(
            r"^(?:(?:嗯+|呃+|额+|哎+|诶+|喂+)[ ，。！？、,.!?]*)",
            "",
            trimmed,
        )
        canonical_text = self._canonicalize_wakeup(trimmed)
        for candidate in self._wakeup_candidates():
            index = canonical_text.find(
                self._canonicalize_wakeup(candidate))
            if index < 0 or (require_prefix and index != 0):
                continue
            remainder = (
                trimmed[:index] + trimmed[index + len(candidate):]
            ).strip(" ，。！？、,.!?")
            return candidate, remainder
        return "", original

    def _set_runtime_status(self, state, message="", error_code=""):
        self._runtime_state = str(state or "idle")
        self._runtime_message = str(message or "")
        if error_code:
            self._runtime_error_code = str(error_code)
        elif state not in ("error", "speaking"):
            self._runtime_error_code = ""
        self._publish_voice_runtime_status()

    def _publish_voice_runtime_status(self):
        remaining = 0
        if self._wakeup_deadline > 0:
            remaining = max(0, int(math.ceil(
                self._wakeup_deadline - time.monotonic())))
        conversational_ready = (
            self._config_ready and
            self._runtime_state not in (
                "idle", "stopped", "starting", "configuring", "error")
        )
        msg = String()
        msg.data = json.dumps({
            "instanceId": self._instance_id,
            "state": self._runtime_state,
            "enabled": True,
            "conversationalReady": conversational_ready,
            "remainingSeconds": remaining,
            "message": self._runtime_message,
            "errorCode": self._runtime_error_code,
            "configReady": bool(self._config_ready),
            "configId": self._voice_config_id if self._config_ready else "",
            "revision": self._config_revision,
            "sessionId": self._conversation_session_id,
            "captureState": self._capture_state,
            "audioMode": self._audio_mode,
            "heartbeatAt": int(time.time() * 1000),
            "modelId": self._llm_model,
            "wakeupEnabled": bool(self._wakeup_enabled),
            "musicConversation": bool(self._music_conversation_active),
        }, ensure_ascii=False)
        self._voice_runtime_pub.publish(msg)

    def _publish_conversation_event(
            self, role, event_type, text, sources=None, event_id=""):
        content = str(text or "").strip()
        if not content:
            return
        self._conversation_sequence += 1
        message = String()
        message.data = json.dumps({
            "id": event_id or "%s_%d_%d" % (
                self._instance_id, int(time.time() * 1000),
                self._conversation_sequence),
            "sessionId": self._conversation_session_id,
            "role": str(role),
            "type": str(event_type),
            "text": content,
            "sources": sources or [],
            "at": int(time.time() * 1000),
        }, ensure_ascii=False)
        self._conversation_pub.publish(message)

    def _publish_accepted_user_text(self, text, utterance_id=""):
        content = str(text or "").strip()
        if not content:
            return
        accepted = String()
        accepted.data = content
        self._asr_pub.publish(accepted)
        self._publish_conversation_event(
            "user", "speech", content, event_id=utterance_id)

    def _on_audio_status(self, msg):
        try:
            status = json.loads(msg.data or "{}")
            self._audio_status = status if isinstance(status, dict) else {}
            self._audio_mode = str(
                self._audio_status.get("mode") or "unavailable")
        except Exception:
            self._audio_status = {}
            self._audio_mode = "unavailable"

    def _enter_wakeup_session(self, from_music=False):
        self._wakeup_state = WAKEUP_ACTIVE
        if from_music:
            self._music_conversation_active = True
            self._set_music_focus(True)
        self._reset_wakeup_timer()
        self._set_runtime_status("listening", "已唤醒")

    def _end_wakeup_session(self, resume_music=True):
        if self._wakeup_timer is not None:
            self._wakeup_timer.cancel()
            self._wakeup_timer = None
        self._wakeup_deadline = 0.0
        self._wakeup_state = (
            WAKEUP_WAITING if self._wakeup_enabled else WAKEUP_ACTIVE)
        had_music_session = self._music_conversation_active
        self._music_conversation_active = False
        if resume_music and had_music_session:
            self._set_music_focus(False)
        self._set_runtime_status(
            "waiting_wakeup" if self._wakeup_enabled else "listening")

    def _publish_status(self):
        voice_state = self._wakeup_state
        msg = String()
        msg.data = "follow:idle,gesture:idle,voice:%s,vision:idle" % voice_state
        self._status_pub.publish(msg)
        # Also publish nav status for nav_active management
        if self._nav_active:
            nav_msg = String()
            nav_msg.data = '{"active": true}'
            self.create_publisher(String, '/voice_nav_status', 10).publish(nav_msg)

    def _on_wakeup_timeout(self):
        if self._wakeup_state == WAKEUP_ACTIVE or self._music_conversation_active:
            self.get_logger().info("Wakeup conversation timeout")
            self._end_wakeup_session(resume_music=True)

    def _reset_wakeup_timer(self):
        if self._wakeup_timer is not None:
            self._wakeup_timer.cancel()
        self._wakeup_deadline = time.monotonic() + WAKEUP_TIMEOUT
        self._wakeup_timer = threading.Timer(WAKEUP_TIMEOUT, self._on_wakeup_timeout)
        self._wakeup_timer.daemon = True
        self._wakeup_timer.start()
        self._publish_voice_runtime_status()

    # ============ 配置回调 ============

    def _refresh_config_ready(self):
        pending = None
        with self._config_lock:
            self._config_ready = True
            if self._pending_speech:
                age = time.monotonic() - self._pending_speech_at
                if age <= 10.0:
                    pending = (
                        self._pending_speech,
                        dict(self._pending_speech_meta))
                self._pending_speech = None
                self._pending_speech_meta = {}
                self._pending_speech_at = 0.0
        if self._capture_state == "idle":
            self._capture_state = "listening"
        self._set_runtime_status(
            "waiting_wakeup" if self._wakeup_enabled else "listening",
            "等待语音输入")
        if pending:
            self.get_logger().info("Processing speech buffered during config sync")
            threading.Thread(
                target=self._on_speech, args=pending, daemon=True).start()

    def _on_tts_config_observed(self, msg):
        try:
            config = json.loads(msg.data or "{}")
            config_id = str(
                config.get("configId") or config.get("config_id") or "").strip()
            with self._config_lock:
                self._tts_config_id = config_id
                self._tts_config_ready = bool(config_id)
            self._refresh_config_ready()
        except Exception as exc:
            self.get_logger().warn("Invalid TTS config metadata: %s" % exc)

    def _on_voice_config(self, msg):
        try:
            config = json.loads(msg.data)
            self.get_logger().info("Voice config received: %s" % str(list(config.keys())))
            config_id = str(
                config.get("configId") or config.get("config_id") or "").strip()
            self._config_revision = max(
                self._config_revision, int(config.get("revision") or 0))
            self._conversation_session_id = str(
                config.get("sessionId") or config.get("session_id") or
                self._conversation_session_id)
            if "personality" in config:
                self._llm_personality = config["personality"]
            if "language" in config:
                self._llm_language = config["language"]
            if "llm_api_key" in config:
                self._llm_key = str(config["llm_api_key"] or "").strip()
                self._llm_enabled = bool(self._llm_key)
            if "llm_model" in config and config["llm_model"]:
                model = str(config["llm_model"]).strip()
                self._llm_model = model
                self._previous_response_id = ""
            if "web_search_enabled" in config:
                enabled = _to_bool(config["web_search_enabled"])
                if enabled and not self._web_search_enabled:
                    self._web_search_available = None
                self._web_search_enabled = enabled
            if "cmd_duration" in config:
                self._cmd_dur = float(config["cmd_duration"])
            if "vx" in config:
                self._vx = float(config["vx"])
            if "wz" in config:
                self._wz = float(config["wz"])
            if "wakeup_enabled" in config:
                was_enabled = self._wakeup_enabled
                self._wakeup_enabled = _to_bool(config["wakeup_enabled"])
                if not self._wakeup_enabled:
                    if self._wakeup_timer is not None:
                        self._wakeup_timer.cancel()
                        self._wakeup_timer = None
                    self._wakeup_deadline = 0.0
                    self._wakeup_state = WAKEUP_ACTIVE
                    self._set_runtime_status("listening")
                elif not was_enabled:
                    self._wakeup_state = WAKEUP_WAITING
                    self._set_runtime_status("waiting_wakeup")
            if "wakeup_word" in config:
                self._wakeup_word = str(config["wakeup_word"])
            if "wakeup_aliases" in config:
                self._wakeup_aliases = self._parse_wakeup_aliases(
                    config["wakeup_aliases"])
            if "fixed_dialogues" in config:
                dialogues = config["fixed_dialogues"]
                if not isinstance(dialogues, list):
                    dialogues = []
                self._fixed_dialogues = []
                for entry in dialogues:
                    if not isinstance(entry, dict):
                        continue
                    sanitized = dict(entry)
                    if str(sanitized.get("action", "")) == "slam":
                        sanitized["action"] = ""
                    self._fixed_dialogues.append(sanitized)
                self.get_logger().info("Fixed dialogues updated: %d entries" % len(self._fixed_dialogues))
            self._build_system_prompt()
            self.get_logger().info("Config: personality=%s, language=%s, llm=%s, wakeup=%s/%s" % (
                self._llm_personality, self._llm_language, self._llm_enabled, self._wakeup_enabled, self._wakeup_word))
            with self._config_lock:
                self._voice_config_id = config_id
                self._voice_config_ready = bool(config_id)
            self._refresh_config_ready()
            # 立即发布状态，让小程序知道唤醒词配置已生效
            self._publish_status()
        except Exception as e:
            self.get_logger().warn("Invalid voice config: %s" % e)
            self._set_runtime_status("error", "语音配置无效", "config_invalid")

    # 注：旧版 JSON prompt 已删除，当前使用 Function Calling 机制
    # 详见下方 _build_system_prompt（line ~2246）和 _response_tools

    # ============ SenseVoice ============

    def _start_sensevoice(self):
        """sensevoice_ros2 由 launch 文件作为独立 ROS2 节点启动，此处无需再启动子进程。
        voice_control_node 通过订阅 /asr/raw_text topic 获取识别结果。"""
        self.get_logger().info(
            "Mic ASR launched by launch file, subscribing /asr/raw_text topic")

    def _parse_line(self, line):
        """从旧识别进程输出行中提取结果（兼容备用路径）。"""
        m = RE_CMD.search(line)
        if m:
            text = m.group(1).strip()
            if text:
                self._on_speech(text)
            return

        m = RE_ASR.search(line)
        if m:
            text = m.group(1).strip().rstrip(',').rstrip('，').strip()
            if text and len(text) > 1:
                self._on_speech(text)

    def _on_asr_raw_text(self, msg):
        """Receive private ASR output and filter it before public delivery."""
        try:
            payload = json.loads(msg.data or "{}")
            if isinstance(payload, dict):
                text = str(payload.get("text") or "").strip()
                metadata = payload
            else:
                text = str(payload).strip()
                metadata = {}
        except Exception:
            text = msg.data.strip()
            metadata = {}
        # SenseVoice can prefix language, emotion and event tokens. They are
        # useful for diagnostics but must never become part of a wake word or
        # local command match.
        text = re.sub(r'<\|[^|>]+\|>', '', text).strip()
        if not text:
            return
        if (
                len(text) < 2 and
                not (
                    (self._guide_confirmation_window_is_open() or
                     self._follow_confirmation_window_is_open()) and
                    (_matches_guide_reply(text, GUIDE_CONFIRM_YES) or
                     _matches_guide_reply(text, GUIDE_CONFIRM_NO)))):
            return
        # 去重：与 _on_speech 中的去重逻辑配合
        # sensevoice 可能同时通过 stdout 和 topic 输出，避免重复处理
        now = time.time()
        if text == self._last_text and now - self._last_time < 0.8:
            return
        self.get_logger().info("ASR final received: chars=%d" % len(text))
        self._on_speech(text, metadata)

    def _on_asr_status(self, msg):
        try:
            status = json.loads(msg.data or "{}")
        except Exception:
            return

        state = str(status.get("state") or "")
        message = str(status.get("message") or "")
        backend = str(status.get("backend") or "")
        capture_states = {
            "listening": "listening",
            "speech_detected": "speech",
            "recognizing": "recognizing",
            "no_speech": "listening",
            "error": "idle",
            "muted": "muted",
        }
        self._capture_state = capture_states.get(state, self._capture_state)
        reported_audio_mode = str(status.get("audioMode") or "")
        if reported_audio_mode:
            self._audio_mode = reported_audio_mode
        if (state == "speech_detected" and self._music_is_playing() and
                not self._wakeup_enabled and self._audio_mode == "aec"):
            self._set_music_focus(True)
            self._music_conversation_active = True
            self._reset_wakeup_timer()
        if not self._config_ready and state != "error":
            self._set_runtime_status("starting", "正在同步语音配置")
            return
        # The packaged local SenseVoice emits `recognizing` only *after* it
        # has published a final sentence.  It is therefore a stale capture
        # notification, never an in-progress state.  Keeping it out of the
        # runtime state machine prevents the UI from getting stuck on
        # “识别中” after wake-word rejection, a local command, or an LLM handoff.
        if backend == "local_sensevoice" and state == "recognizing":
            return
        # A local final result may already have been accepted, rejected by the
        # wake-word gate, or dispatched to a local command / LLM.  Do not let
        # the capture node's late `recognizing` event overwrite that outcome.
        if (state == "recognizing" and
                time.monotonic() - self._last_asr_raw_at < 1.0):
            return
        # AEC capture may still report speech/listening while the speaker is
        # active. Keep queued/speaking authoritative until TTS reaches a
        # terminal state; only an actual ASR error may override it.
        if (self._tts_pending or self._tts_active) and state != "error":
            return
        if state == "recognizing" and self._config_ready:
            self._set_runtime_status("recognizing", message or "正在识别")
        elif state == "speech_detected" and self._config_ready:
            self._set_runtime_status("listening", message or "检测到说话")
        elif state == "error":
            error_code = str(status.get("errorCode") or "asr_error")
            previous_error = self._runtime_error_code
            self._set_runtime_status(
                "error", message or "语音识别失败", error_code)
            if previous_error != error_code:
                self._publish_conversation_event(
                    "system", "error", message or "语音识别失败")
        elif state == "no_speech":
            self._set_runtime_status("listening", "等待语音输入")
        elif state == "listening" and self._runtime_state == "recognizing":
            self._set_runtime_status("listening", message or "等待语音输入")

    # ============ 语音处理 ============

    @staticmethod
    def _normalize_command_text(text):
        value = re.sub(r"[\s，。！？、,.!?；;]", "", str(text or ""))
        value = re.sub(r"^(?:呃|嗯|那个|请你|请|麻烦你|麻烦|小车|你)+", "", value)
        value = re.sub(r"(?:一下|吧|可以吗|行吗)$", "", value)
        return value

    def _is_stop_all_phrase(self, text):
        return self._normalize_command_text(text) in STOP_ALL_PHRASES

    def _clear_stop_all_confirmation(self):
        self._pending_stop_all = False
        if self._pending_stop_all_timer is not None:
            self._pending_stop_all_timer.cancel()
            self._pending_stop_all_timer = None

    def _stop_all_confirmation_timeout(self):
        if not self._pending_stop_all:
            return
        self._clear_stop_all_confirmation()
        self._say("已取消停止全部功能")

    def _arm_stop_all_confirmation(self):
        if not self._pending_stop_all:
            return
        self._set_runtime_status("listening", "等待停止确认")
        if self._pending_stop_all_timer is not None:
            self._pending_stop_all_timer.cancel()
        self._pending_stop_all_timer = threading.Timer(
            6.0, self._stop_all_confirmation_timeout)
        self._pending_stop_all_timer.daemon = True
        self._pending_stop_all_timer.start()

    def _request_stop_all_confirmation(self):
        self._clear_stop_all_confirmation()
        self._pending_stop_all = True
        prompt = "确认要停止全部功能吗？请说确认或取消"
        self._post_tts_action = {
            "text": prompt,
            "callback": self._arm_stop_all_confirmation,
            "run_on_interrupted": True,
        }
        self._say(prompt)

    def _handle_pending_stop_all_response(self, text):
        if not self._pending_stop_all:
            return False
        normalized = self._normalize_command_text(text)
        if normalized in STOP_ALL_CONFIRM_YES:
            self._clear_stop_all_confirmation()
            confirmation = "好的，正在停止全部功能"
            self._post_tts_action = {
                "text": confirmation,
                "callback": self._execute_confirmed_stop_all,
            }
            self._say(confirmation)
            return True
        if normalized in STOP_ALL_CONFIRM_NO:
            self._clear_stop_all_confirmation()
            self._say("已取消停止全部功能")
            return True
        self._say("请说确认或取消")
        return True

    def _execute_confirmed_stop_all(self):
        self._post_tts_action = None
        self._set_runtime_status("stopped", "已停止全部功能")
        self._publish_voice_runtime_status()
        self._stop_all_modes()

    def _handle_explicit_local_command(self, text):
        normalized = self._normalize_command_text(text)
        # Feature control is deliberately deterministic.  These phrases are
        # handled before the LLM so service latency or a model reply can never
        # change a start/stop request into a different robot action.
        visual_stop_phrases = {
            'follow': ('停止跟随', '关闭跟随', '结束跟随', '不要跟随', '退出跟随',
                       '停止跟谁', '关闭跟谁', '结束根随'),
            'gesture': ('停止手势', '关闭手势', '结束手势', '退出手势',
                        '停止首饰', '关闭首饰', '结束收拾', '关闭手式'),
            'vision': ('停止识别', '关闭识别', '结束识别', '关闭展牌识别',
                       '停止站牌识别', '关闭站牌识别'),
        }
        for mode, phrases in visual_stop_phrases.items():
            if any(phrase in normalized for phrase in phrases):
                self._stop_visual_mode(mode)
                return True
        visual_start_phrases = {
            'follow': ('开始跟随', '开启跟随', '打开跟随', '启动跟随', '人体跟随', '跟着我', '跟随我',
                       '开始跟谁', '开启跟谁', '打开跟谁', '启动根随', '根随我', '跟着偶'),
            'gesture': ('开始手势', '开启手势', '打开手势', '启动手势', '进入手势', '手势控制',
                        '看我手势', '看手势', '识别手势', '手势模式', '用手势',
                        # Common SenseVoice homophones for “手势”.  These
                        # remain explicit mode phrases, so normal chat cannot
                        # accidentally launch a visual controller.
                        '首饰模式', '首饰控制', '首饰识别', '收拾模式', '收拾控制',
                        '守势模式', '守势控制', '手式模式', '手式控制',
                        '手试模式', '手试控制'),
        }
        for mode, phrases in visual_start_phrases.items():
            if any(phrase in normalized for phrase in phrases):
                self._launch_mode(mode)
                return True
        # Keep exhibit recognition separate from tour narration: only an
        # explicit request for the camera-facing exhibit can trigger it.
        exhibit_phrases = (
            "识别展品", "介绍展品",
            "介绍这个展品", "介绍眼前展品", "介绍面前的展品",
            "介绍眼前的展品", "讲讲这个展品", "帮我讲解这个",
            "识别眼前展品", "识别这个展品", "识别展牌", "识别一下展牌",
            "读一下展牌", "读取展牌", "介绍展牌", "介绍这个展牌",
            "讲讲这个展牌", "讲解这个展牌",
            "识别站牌", "识别一下站牌", "读一下站牌", "读取站牌",
            "介绍站牌", "介绍这个站牌", "讲解这个站牌", "识别展台", "介绍展台")
        contextual_exhibit_phrases = (
            "识别一下", "看一下这个", "这是什么", "这个是什么")
        contextual_ready = (not self._wakeup_enabled or
                            self._wakeup_state == WAKEUP_ACTIVE or
                            self._music_conversation_active)
        if (any(phrase in normalized for phrase in exhibit_phrases) or
                (contextual_ready and any(
                    phrase in normalized for phrase in contextual_exhibit_phrases))):
            self._recognize_exhibit()
            return True
        aliases = {
            "停下": "停车",
            "停止": "停车",
            "别动": "停车",
            "不要动": "停车",
            "别走了": "停车",
        }
        command = aliases.get(normalized, normalized)
        if command in CMD_CONFIG:
            self._handle_offline_cmd(command)
            return True
        return False

    def _authorized_robot_actions(self, text):
        value = self._normalize_command_text(text)
        actions = set()
        if any(word in value for word in ("前进", "向前", "后退", "向后", "左转", "右转")):
            actions.add("move")
        if value in ("停车", "停下", "停止运动", "别动", "不要动", "别走了"):
            actions.add("stop")
        if any(word in value for word in ("跟随", "跟着我")):
            actions.add("follow")
        if "手势" in value:
            actions.add("gesture")
        if any(word in value for word in ("视觉", "识别前方", "展牌", "铭牌", "展签")):
            actions.add("vision")
        if any(word in value for word in ("导航到", "带我去", "前往")):
            actions.add("navigate_to")
        if any(word in value for word in ("导览", "讲解", "介绍路线", "参观", "游览", "逛逛")):
            actions.update(("start_tour", "tour_control"))
        if "音乐" in value or "播放" in value:
            actions.add("music_control")
        return actions

    def _on_speech(self, text, metadata=None):
        metadata = metadata or {}
        now = time.time()
        self._last_asr_raw_at = time.monotonic()
        # A POI question is an explicit, short confirmation interaction.  It
        # must accept yes/no while the question is still leaving the speaker;
        # requiring another wake word here made the feature feel unresponsive.
        follow_confirmation_reply = (
            self._follow_confirmation_window_is_open() and
            (_matches_guide_reply(text, GUIDE_CONFIRM_YES) or
             _matches_guide_reply(text, GUIDE_CONFIRM_NO)))
        # Wake-word barge-in has the highest priority. It must run before
        # duplicate filtering so a repeated wake word can always stop speech.
        if metadata.get("duringTts") is True and self._tts_active:
            if follow_confirmation_reply:
                self.get_logger().info(
                    "Follow explanation reply interrupted its prompt")
                self._tts_stop_pub.publish(Empty())
                self._on_tts_interrupted(None)
            else:
                wake_ack_active = (
                    self._wakeup_enabled and
                    self._wakeup_state == WAKEUP_ACTIVE and
                    self._current_tts_text == "我在")
                matched_wakeup = ""
                remainder = text
                if not wake_ack_active:
                    matched_wakeup, remainder = self._extract_wakeup(
                        text, require_prefix=True)
                    if not matched_wakeup:
                        self.get_logger().info(
                            "ASR ignored during TTS: no wake word")
                        return
                    self.get_logger().info(
                        "HEARD (wake-word barge-in): '%s'" % matched_wakeup)
                # Stop the actual player as well as the controller state. Without
                # this, the short wake acknowledgement keeps masking the next turn.
                self._tts_stop_pub.publish(Empty())
                self._on_tts_interrupted(None)
                if wake_ack_active:
                    self.get_logger().info("Wake acknowledgement interrupted by user speech")
                else:
                    original_wakeup_text = text
                    self._enter_wakeup_session(from_music=False)
                    self._publish_accepted_user_text(
                        original_wakeup_text,
                        str(metadata.get("utteranceId") or ""))
                    metadata["_user_event_published"] = True
                    self._say_wakeup_ack()
                text = remainder
                if not text:
                    return

        # 去重：5秒内，如果新文本和旧文本相似（包含关系），则丢弃
        if self._last_text and now - self._last_time < 5.0:
            if text == self._last_text:
                return
            # 模糊去重：新旧文本有包含关系，视为重复
            if text in self._last_text or self._last_text in text:
                self.get_logger().info("ASR ignored: duplicate utterance")
                return

        if self._looks_like_tts_echo(
                text, metadata.get("ttsReference", "")):
            self.get_logger().info("ASR ignored: TTS echo")
            return

        # Only a recognized wake word can pass the TTS barge-in gate.
        if self._tts_active:
            self.get_logger().info("ASR ignored during active TTS")
            return

        # TTS 刚结束不久 → 静音缓冲期，防止录入 TTS 回声
        audio_mode = str(metadata.get("audioMode") or self._audio_mode)
        echo_guard = (ASR_MUTE_AFTER_TTS_AEC if audio_mode == "aec"
                      else ASR_MUTE_AFTER_TTS_DIRECT)
        guide_confirmation_reply = (
            self._guide_confirmation_window_is_open() and
            (_matches_guide_reply(text, GUIDE_CONFIRM_YES) or
             _matches_guide_reply(text, GUIDE_CONFIRM_NO)))
        follow_confirmation_reply = (
            self._follow_confirmation_window_is_open() and
            (_matches_guide_reply(text, GUIDE_CONFIRM_YES) or
             _matches_guide_reply(text, GUIDE_CONFIRM_NO)))
        if (not (guide_confirmation_reply or follow_confirmation_reply) and
                metadata.get("duringTts") is not True and
                self._tts_done_time > 0 and
                (now - self._tts_done_time) < echo_guard):
            self.get_logger().info("ASR ignored: TTS echo guard")
            return

        if not self._config_ready:
            with self._config_lock:
                self._pending_speech = text
                self._pending_speech_meta = dict(metadata)
                self._pending_speech_at = time.monotonic()
            self.get_logger().info("ASR buffered until configuration is ready")
            self._set_runtime_status("starting", "正在同步语音配置")
            return

        original_text = text
        utterance_id = str(metadata.get("utteranceId") or "")
        user_event_published = bool(
            metadata.get("_user_event_published"))

        # The guide's next-station question opens its own short reply window.
        # Only affirmative/negative answers bypass wakeup; every other request
        # still passes through the normal wake-word gate.
        if guide_confirmation_reply:
            self._last_text = original_text
            self._last_time = now
            self._publish_accepted_user_text(
                original_text, utterance_id)
            self._handle_pending_guide_response(text)
            return

        if (
                self._follow_confirmation_window_is_open() and
                (_matches_guide_reply(text, GUIDE_CONFIRM_YES) or
                 _matches_guide_reply(text, GUIDE_CONFIRM_NO))):
            self._last_text = original_text
            self._last_time = now
            self._publish_accepted_user_text(original_text, utterance_id)
            self._handle_follow_confirmation(text)
            return

        music_interrupted = False
        if self._music_is_playing() and not self._music_conversation_active:
            direct_aec = (
                not self._wakeup_enabled and
                str(metadata.get("audioMode") or self._audio_mode) == "aec" and
                metadata.get("nearEnd") is not False)
            if direct_aec:
                music_interrupted = True
                self._enter_wakeup_session(from_music=True)
            else:
                matched_wakeup, remainder = self._extract_wakeup(
                    text, require_prefix=True)
                if not matched_wakeup:
                    self.get_logger().info(
                        "ASR ignored during music: strict wake word required")
                    return
                music_interrupted = True
                self._enter_wakeup_session(from_music=True)
                text = remainder
                self.get_logger().info(
                    "Music wakeup matched alias: '%s'" % matched_wakeup)
                self._publish_accepted_user_text(original_text, utterance_id)
                user_event_published = True
                self._say_wakeup_ack()
                if not text:
                    return

        # With wakeup enabled, every business action passes through this gate.
        # With it disabled, speech can enter directly except for the stricter
        # music/AEC fallback handled above.
        if self._wakeup_enabled and not music_interrupted:
            if self._wakeup_state == WAKEUP_WAITING:
                matched_wakeup, remainder = self._extract_wakeup(
                    text, require_prefix=True)
                if matched_wakeup:
                    self._enter_wakeup_session(from_music=False)
                    self.get_logger().info("Wakeup: '%s'" % matched_wakeup)
                    text = remainder
                    self._publish_accepted_user_text(original_text, utterance_id)
                    user_event_published = True
                    self._say_wakeup_ack()
                    if not text:
                        return
                else:
                    self._set_runtime_status("waiting_wakeup")
                    return
            else:
                matched_wakeup, remainder = self._extract_wakeup(
                    text, require_prefix=True)
                if matched_wakeup:
                    self.get_logger().info(
                        "Wakeup refreshed: '%s'" % matched_wakeup)
                    self._publish_accepted_user_text(
                        original_text, utterance_id)
                    user_event_published = True
                    self._reset_wakeup_timer()
                    if not (self._tts_pending and
                            self._current_tts_text == "我在"):
                        self._say_wakeup_ack()
                    text = remainder
                    if not text:
                        return
                else:
                    self._reset_wakeup_timer()

        if self._music_conversation_active and text in (
                "退出对话", "结束对话", "继续播放音乐", "退出语音"):
            self._publish_accepted_user_text(original_text, utterance_id)
            self._release_music_after_tts = True
            self._end_wakeup_session(resume_music=False)
            self._say("好的，继续播放音乐")
            return

        if self._pending_stop_all:
            self._publish_accepted_user_text(original_text, utterance_id)
            self._handle_pending_stop_all_response(text)
            return

        if self._handle_pending_guide_response(text):
            return

        # A newly accepted user utterance supersedes a pending online answer.
        # Local intents below must never wait for a slow network request.
        self._cancel_active_llm()

        self._last_text = original_text
        self._last_time = now
        self.get_logger().info("ASR accepted: chars=%d" % len(original_text))
        self._runtime_error_code = ""
        self._set_runtime_status("listening", "正在处理语音")
        if not user_event_published:
            self._publish_accepted_user_text(original_text, utterance_id)
        if self._handle_restricted_map_request(text):
            return
        if self._handle_guide_phrase(text):
            return
        if self._is_stop_all_phrase(text):
            self._request_stop_all_confirmation()
            return
        time_result = self._time_query_parts(text)
        if time_result:
            time_answer, remainder = time_result
            if not remainder:
                self._say(time_answer)
                return
            if not self._web_search_enabled:
                self._say(
                    time_answer + "。联网搜索已关闭，无法查询今日大事")
                return
            if self._web_search_available is False:
                self._say(
                    time_answer + "。" +
                    self._llm_error_message("search_unavailable"))
                return
            self._start_llm_query(
                remainder, True, "", time_answer)
            return
        if self._handle_music_phrase(text):
            return
        if self._handle_explicit_local_command(text):
            return
        nav_target = self._detect_navigate_intent(text)
        if nav_target:
            self._navigate_to_waypoint(nav_target)
            return
        if self._handle_local_response(text):
            return
        if self._user_active:
            self._handle_offline_skip_motion(text); return
        if self._needs_realtime_search(text):
            if not self._web_search_enabled:
                self._say("联网搜索已关闭，请在功能页面高级设置中开启")
                return
            if self._web_search_available is False:
                self._say(self._llm_error_message("search_unavailable"))
                return
        if self._llm_enabled:
            self._start_llm_query(text)
            return
        self._handle_offline(text)

    def _on_music_status(self, msg):
        try:
            self._music_status = json.loads(msg.data)
        except Exception:
            self._music_status = {}

    def _on_music_library(self, msg):
        try:
            data = json.loads(msg.data)
            self._music_library = data.get("tracks", data) if isinstance(data, dict) else data
            if not isinstance(self._music_library, list):
                self._music_library = []
        except Exception:
            self._music_library = []

    def _music_is_playing(self):
        return str(self._music_status.get("state", "")) == "playing"

    def _set_music_focus(self, acquire, auto_release=False):
        if self._music_focus_timer is not None:
            self._music_focus_timer.cancel()
            self._music_focus_timer = None
        focus = String()
        focus.data = json.dumps({
            "owner": "voice_session",
            "acquire": bool(acquire),
            "reason": "near_end_speech" if acquire else "session_finished",
            "requestId": "focus_%s" % uuid.uuid4().hex,
        }, ensure_ascii=False)
        self._audio_focus_pub.publish(focus)
        if acquire and auto_release:
            self._music_focus_timer = threading.Timer(15.0, lambda: self._set_music_focus(False))
            self._music_focus_timer.daemon = True
            self._music_focus_timer.start()

    def _set_guide_confirmation_focus(self, acquire):
        focus = String()
        focus.data = json.dumps({
            "owner": "guide_confirmation",
            "acquire": bool(acquire),
            "reason": (
                "waiting_next_confirmation"
                if acquire else "confirmation_finished"),
            "requestId": "focus_%s" % uuid.uuid4().hex,
        }, ensure_ascii=False)
        self._audio_focus_pub.publish(focus)

    def _close_guide_confirmation_window(self):
        with self._guide_lock:
            timer = self._guide_confirmation_timer
            self._guide_confirmation_timer = None
            self._guide_confirmation_deadline = 0.0
            held_focus = self._guide_confirmation_focus
            self._guide_confirmation_focus = False
        if timer is not None:
            timer.cancel()
        if held_focus:
            self._set_guide_confirmation_focus(False)

    def _guide_confirmation_timeout(self):
        with self._guide_lock:
            if self._guide_confirmation_deadline <= 0:
                return
            self._guide_confirmation_timer = None
            self._guide_confirmation_deadline = 0.0
            held_focus = self._guide_confirmation_focus
            self._guide_confirmation_focus = False
        if held_focus:
            self._set_guide_confirmation_focus(False)
        self.get_logger().info(
            "Guide next-station direct reply window expired")
        self._set_runtime_status(
            "waiting_wakeup" if self._wakeup_enabled else "listening",
            "待唤醒" if self._wakeup_enabled else "对话中")

    def _arm_guide_confirmation_window(self, prompt_key):
        with self._guide_lock:
            if (
                    self._guide_prompt_key != prompt_key or
                    str(self._guide_status.get("state", "")) != "waiting_next"):
                return
            if self._guide_confirmation_timer is not None:
                self._guide_confirmation_timer.cancel()
            self._guide_dialog_state = "awaiting_next_confirmation"
            self._guide_confirmation_deadline = (
                time.monotonic() + GUIDE_CONFIRM_TIMEOUT)
            self._guide_confirmation_focus = True
            self._guide_confirmation_timer = threading.Timer(
                GUIDE_CONFIRM_TIMEOUT, self._guide_confirmation_timeout)
            self._guide_confirmation_timer.daemon = True
            self._guide_confirmation_timer.start()
        self._set_guide_confirmation_focus(True)
        self._set_runtime_status("listening", "等待下一站确认")
        self.get_logger().info(
            "Guide next-station direct reply window opened for %.0fs" %
            GUIDE_CONFIRM_TIMEOUT)

    def _guide_confirmation_window_is_open(self):
        with self._guide_lock:
            return bool(
                self._guide_dialog_state == "awaiting_next_confirmation" and
                self._guide_confirmation_deadline > time.monotonic())

    def _publish_follow_command(self, command):
        msg = String()
        msg.data = json.dumps({
            "command": command,
            "requestId": "follow_voice_%s" % uuid.uuid4().hex,
        }, ensure_ascii=False)
        self._follow_pub.publish(msg)

    def _close_follow_confirmation_window(self):
        with self._guide_lock:
            timer = self._follow_confirmation_timer
            self._follow_confirmation_timer = None
            self._follow_confirmation_deadline = 0.0
            self._follow_confirmation_armed = False
        if timer is not None:
            timer.cancel()

    def _follow_confirmation_timeout(self):
        with self._guide_lock:
            if self._follow_confirmation_deadline <= 0:
                return
            self._follow_confirmation_timer = None
            self._follow_confirmation_deadline = 0.0
            self._follow_confirmation_armed = False
        self._set_runtime_status(
            "waiting_wakeup" if self._wakeup_enabled else "listening",
            "待唤醒" if self._wakeup_enabled else "对话中")

    def _arm_follow_confirmation_window(self, prompt):
        with self._guide_lock:
            if prompt != self._follow_confirmation_prompt:
                return
            if self._follow_confirmation_timer is not None:
                self._follow_confirmation_timer.cancel()
            self._follow_confirmation_armed = True
            self._follow_confirmation_deadline = (
                time.monotonic() + GUIDE_CONFIRM_TIMEOUT)
            self._follow_confirmation_timer = threading.Timer(
                GUIDE_CONFIRM_TIMEOUT, self._follow_confirmation_timeout)
            self._follow_confirmation_timer.daemon = True
            self._follow_confirmation_timer.start()
        self._set_runtime_status("listening", "等待是否讲解")

    def _follow_confirmation_window_is_open(self):
        with self._guide_lock:
            return bool(
                self._follow_confirmation_armed and
                self._follow_confirmation_deadline > time.monotonic())

    def _on_follow_status(self, msg):
        try:
            status = json.loads(msg.data or "{}")
        except Exception:
            return
        if not isinstance(status, dict):
            return
        self._follow_status_at = time.monotonic()
        state = str(status.get("state", ""))
        if (self._follow_launch_pending and
                self._follow_status_at >= self._follow_launch_started_at and
                state in ("binding", "tracking", "avoiding", "blocked", "paused")):
            self._follow_launch_pending = False
            self._say("跟随模式已启动，请站在车前中央")
        poi_state = str(status.get("poiState", ""))
        poi_id = str(status.get("poiId", ""))
        session_id = str(status.get("sessionId", ""))
        if poi_state != "asking_explanation" or not poi_id or not session_id:
            if poi_state not in ("asking_explanation", "explaining"):
                self._close_follow_confirmation_window()
            return
        prompt = "已到达%s，是否需要讲解？" % str(status.get("poiName") or "当前点位")
        key = "%s:%s" % (session_id, poi_id)
        with self._guide_lock:
            if self._follow_confirmation_key == key:
                return
            self._follow_confirmation_key = key
            self._follow_confirmation_prompt = prompt
            self._follow_confirmation_armed = False
        # person_follower publishes this question itself, not through _say().
        # Arm on the status transition, rather than relying on a byte-for-byte
        # /tts_done match from an asynchronous player.
        self._arm_follow_confirmation_window(prompt)

    def _handle_follow_confirmation(self, text):
        if _matches_guide_reply(text, GUIDE_CONFIRM_YES):
            self._close_follow_confirmation_window()
            self._publish_follow_command("explain")
            return True
        if _matches_guide_reply(text, GUIDE_CONFIRM_NO):
            self._close_follow_confirmation_window()
            self._publish_follow_command("skip")
            return True
        return False

    def _send_music_command(self, action, **kwargs):
        if action in ("pause", "stop", "next", "previous", "play"):
            if self._music_focus_timer is not None:
                self._music_focus_timer.cancel()
                self._music_focus_timer = None
        payload = {"action": action}
        payload.update(kwargs)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self._music_pub.publish(msg)

    def _ensure_music(self, callback):
        client = self._start_clients.get("music")
        if client and client.service_is_ready():
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _future: threading.Timer(0.6, callback).start())
        else:
            callback()

    def _find_music_track(self, name):
        wanted = re.sub(r"\s+", " ", str(name or "").strip()).casefold()
        if not wanted:
            return None
        exact = None
        partial = []
        for track in self._music_library:
            title = str(track.get("name", "")).strip()
            key = re.sub(r"\s+", " ", title).casefold()
            if key == wanted:
                exact = track
                break
            if wanted in key or key in wanted:
                partial.append(track)
        return exact or (partial[0] if len(partial) == 1 else None)

    def _play_music_by_name(self, name):
        def play_when_ready():
            track = self._find_music_track(name)
            if not track:
                self._say("曲库中没有找到%s" % name)
                return
            self._send_music_command("play", trackId=track.get("id", ""))
            self._say("正在播放%s" % track.get("name", name))
        self._ensure_music(play_when_ready)

    def _handle_music_phrase(self, text):
        normalized = str(text or "").strip()
        compact = re.sub(r"[\s，。！？、,.!?]", "", normalized)
        volume_match = re.search(r"(?:音乐)?音量(?:调到|设置为|到)?\s*(\d{1,3})", normalized)
        if volume_match:
            volume = max(0, min(100, int(volume_match.group(1))))
            self._ensure_music(lambda: self._send_music_command("set_volume", volume=volume))
            self._say("音乐音量已调到百分之%d" % volume)
            return True
        command_map = (
            (("暂停音乐", "音乐暂停"), "pause", "音乐已暂停"),
            (("继续播放", "继续音乐", "恢复音乐"), "resume", "继续播放音乐"),
            (("下一首", "换一首"), "next", "播放下一首"),
            (("上一首",), "previous", "播放上一首"),
            (("停止音乐", "关闭音乐"), "stop", "音乐已停止"),
        )
        for phrases, action, response in command_map:
            if any(phrase in normalized for phrase in phrases):
                self._ensure_music(lambda a=action: self._send_music_command(a))
                self._say(response)
                return True

        generic_play_phrases = {
            "播放音乐", "放音乐", "放首音乐", "来首音乐", "来点音乐",
            "播放一首歌", "放一首歌", "来一首歌", "播放歌曲", "放歌曲",
            "随机放一首", "随便放一首",
        }
        generic_pattern = (
            r"^(?:请|帮我|给我|小车|机器人|小车请|请小车|我想让小车|"
            r"我让小车|麻烦小车)*(?:播放音乐|放音乐|放首音乐|来首音乐|"
            r"来点音乐|播放一首歌|放一首歌|来一首歌|播放歌曲|放歌曲)"
            r"(?:吧|一下)?$")
        if compact in generic_play_phrases or re.fullmatch(generic_pattern, compact):
            self._ensure_music(lambda: self._send_music_command("play"))
            self._say("开始播放音乐")
            return True

        named_patterns = (
            r"(?:播放|放)(?:一下)?[《\"“]([^》\"”]+)[》\"”]",
            r"(?:我想听|想听|来一首|来首)(.+)",
            r"(?:播放|放)(?:一下)?(.+)",
        )
        for pattern in named_patterns:
            match = re.fullmatch(pattern, normalized)
            if not match:
                continue
            name = str(match.group(1) or "").strip(" ，。！？、,.!?")
            name = re.sub(r"^(?:一首|首|歌曲|音乐|一下)+", "", name)
            name = re.sub(r"(?:歌曲|音乐|一下|吧|可以吗|行吗)+$", "", name)
            name = name.strip(" ，。！？、,.!?")
            if not name:
                self._ensure_music(lambda: self._send_music_command("play"))
                self._say("开始播放音乐")
            else:
                self._play_music_by_name(name)
            return True
        return False

    def _time_query_parts(self, text):
        normalized = str(text or "")
        asks_time = any(k in normalized for k in ("几点", "现在时间", "当前时间"))
        asks_date = any(k in normalized for k in (
            "今天几号", "今天日期", "今天是几月几日", "今天是几月几号",
            "几月几日", "几月几号", "今天星期", "星期几"))
        if not asks_time and not asks_date:
            return None
        now = datetime.now(ZoneInfo("Asia/Shanghai"))
        weekdays = "一二三四五六日"
        if asks_time and asks_date:
            answer = "现在是北京时间%d年%d月%d日，星期%s，%02d点%02d分" % (
                now.year, now.month, now.day, weekdays[now.weekday()], now.hour, now.minute)
        elif asks_date:
            answer = "今天是%d年%d月%d日，星期%s" % (
                now.year, now.month, now.day, weekdays[now.weekday()])
        else:
            answer = "现在是北京时间%02d点%02d分" % (now.hour, now.minute)

        remainder = normalized
        time_patterns = (
            r"(?:今天)?(?:是)?几月几(?:号|日)",
            r"(?:今天)?(?:是)?几号",
            r"(?:今天)?(?:是)?星期几",
            r"(?:现在)?(?:是)?几点(?:了)?",
            r"(?:现在|当前)?时间",
            r"今天日期",
        )
        for pattern in time_patterns:
            remainder = re.sub(pattern, "", remainder)
        remainder = re.sub(
            r"(?:你)?(?:给我)?(?:说一下|告诉我|讲一下)", "", remainder)
        remainder = re.sub(r"^(?:呃|嗯|那个|请问|请)+", "", remainder)
        remainder = remainder.strip(" \t\r\n，。！？、,.!?；;")
        if remainder in ("今天", "现在"):
            remainder = ""
        return answer, remainder

    def _handle_restricted_map_request(self, text):
        normalized = str(text or "").strip()
        if any(phrase in normalized for phrase in RESTRICTED_MAPPING_PHRASES):
            self._say("建图只能在地图页面手动操作")
            return True
        if (normalized in RESTRICTED_MAP_SWITCH_PHRASES or
                re.search(r"(加载|切换|打开|更换).{0,12}地图", normalized)):
            self._say("请在导航页面手动加载并定位地图")
            return True
        return False

    def _handle_local_response(self, text):
        """Reply to short deterministic questions without an LLM round trip."""
        normalized = self._normalize_command_text(text)
        if self._check_fixed_dialogue(text):
            return True
        if normalized in (
                "你能做什么", "你有什么功能", "有什么功能", "有哪些功能",
                "怎么使用你", "你会做什么"):
            self._say("我可以语音控制、播放音乐、进行导览、查询状态和回答问题")
            return True
        if normalized in ("你是谁", "你叫什么", "你是什么"):
            self._say("我是展厅智能导览小车")
            return True
        if normalized in ("当前状态", "小车状态", "运行状态", "你在做什么", "现在什么状态"):
            self._query_status()
            return True
        if normalized in ("谢谢", "谢谢你", "感谢"):
            self._say("不客气")
            return True
        if normalized in ("再见", "拜拜", "下次见"):
            self._say("再见")
            return True
        return False

    def _handle_offline(self, text):
        nav_target = self._detect_navigate_intent(text)
        if nav_target:
            self._navigate_to_waypoint(nav_target); return
        if self._check_fixed_dialogue(text): return
        if text in CMD_CONFIG:
            action = CMD_CONFIG[text][0]
            if action == "navigate_to":
                self._navigate_to_waypoint(CMD_CONFIG[text][1]); return
            self._handle_offline_cmd(text); return
        fuzzy_action = self._fuzzy_match(text)
        if fuzzy_action: self._handle_offline_cmd(fuzzy_action); return
        if len(text) < 3: self._dbg("ignored: '%s'" % text); return
        self._dbg("no match: '%s'" % text)

    def _detect_navigate_intent(self, text):
        for keyword in ["导航到", "去", "到", "回", "带我到", "带我回", "前往", "走到"]:
            idx = text.find(keyword)
            if idx >= 0:
                target = text[idx + len(keyword):].strip()
                if target and len(target) >= 2:
                    wp, score = self._find_waypoint(target)
                    if wp and score > 0: return target
        return None

    def _handle_offline_skip_motion(self, text):
        nav_target = self._detect_navigate_intent(text)
        if nav_target:
            self._navigate_to_waypoint(nav_target); return
        if self._check_fixed_dialogue(text): return
        mode_actions = {"slam", "navigation", "follow", "gesture", "vision", "stop_all", "status"}
        if text in CMD_CONFIG:
            action = CMD_CONFIG[text][0]
            if action in mode_actions or action in ("stop", "greet", "navigate_to"):
                if action == "navigate_to":
                    self._navigate_to_waypoint(CMD_CONFIG[text][1]); return
                self._handle_offline_cmd(text); return
            self._say("用户正在遥控，稍后执行"); return
        fuzzy_action = self._fuzzy_match(text)
        if fuzzy_action:
            action = CMD_CONFIG.get(fuzzy_action, (None, None))[0]
            if action and (action in mode_actions or action in ("stop", "greet")):
                self._handle_offline_cmd(fuzzy_action); return
        self._dbg("no match (user ctrl): '%s'" % text)

    def _check_fixed_dialogue(self, text):
        # 收集所有匹配的固定对话，随机选一条
        matches = []
        for entry in self._fixed_dialogues:
            trigger = entry.get("trigger", "")
            if trigger and trigger in text:
                matches.append(entry)
        if not matches:
            return False
        entry = random.choice(matches)
        response = entry.get("response", "")
        action = entry.get("action", "")
        if action: self._execute_action(action)
        if response: self._say(response)
        self.get_logger().info("Fixed: '%s' -> '%s'" % (entry.get("trigger",""), response))
        return True

    def _execute_action(self, action):
        if action == "slam":
            self._say("建图只能在地图页面手动操作")
            return
        if action == "navigation":
            self._say("请在导航页面手动加载并定位地图")
            return
        action_map = {
            "stop": lambda: self._send_stop(),
            "follow": lambda: self._launch_mode("follow"),
            "gesture": lambda: self._launch_mode("gesture"),
            "vision": self._recognize_exhibit,
            "navigate": lambda: self._navigate_to_waypoint("原点"),
        }
        fn = action_map.get(action)
        if fn: fn()

    def _dbg(self, msg):
        if self._debug: self.get_logger().info("[DBG] %s" % msg)

    @staticmethod
    def _sanitize_tts_text(text):
        """清洗 TTS 文本，过滤 LLM 回复中混入的 JSON/代码内容，只保留自然语言。"""
        raw = str(text or "").strip()
        if not raw:
            return ""
        # If the entire response is JSON, retain only an explicit natural
        # language field. Never expose the serialized action object.
        try:
            if raw.startswith('{') and raw.endswith('}'):
                data = json.loads(raw)
                if isinstance(data, dict):
                    desc = str(
                        data.get("desc", "") or
                        data.get("reply", "") or
                        data.get("message", "") or
                        data.get("text", "")
                    ).strip()
                    if desc and not re.match(r'^[\{\[\]"\']+$', desc):
                        return desc
                    return ""
        except (json.JSONDecodeError, ValueError):
            pass
        # 移除 Markdown 代码块
        cleaned = re.sub(r'```[\s\S]*?```', '', raw)
        # 移除行内代码
        cleaned = re.sub(r'`[^`]+`', '', cleaned)
        # 移除 JSON 键值对（含 action/vx/wz 等机器人控制字段）
        cleaned = re.sub(r'\{[^{}]*?"(?:action|vx|wz|name|desc|command|voice|city|volume|type)"[^{}]*?\}', '', cleaned)
        cleaned = re.sub(r'\{[^{}]*\}', '', cleaned)
        cleaned = re.sub(r'"(?:action|vx|wz|name|desc|command|voice|city|volume)"\s*:\s*"[^"]*"', '', cleaned)
        cleaned = re.sub(r'"(?:action|vx|wz|name|desc|command|voice|city|volume)"\s*:\s*[^,}\s]+', '', cleaned)
        # 移除编程关键词
        cleaned = re.sub(r'\b(?:function|return|var|let|const|if|else|for|while|class|import|export|def|print)\b', '', cleaned)
        # A model may occasionally serialize a function name as plain text
        # (for example `robot_action:robot_gesture()`).  That protocol is not
        # a reply and must never leak into TTS or the conversation record.
        cleaned = re.sub(
            r'\b(?:robot_action|robot_[a-z_]+)\s*(?::\s*robot_[a-z_]+\s*\([^)]*\)|\([^)]*\))?',
            '', cleaned, flags=re.IGNORECASE)
        # 移除 URL
        cleaned = re.sub(r'https?://\S+', '', cleaned)
        # 压缩多余空格和重复标点
        cleaned = re.sub(r'\s{2,}', ' ', cleaned)
        cleaned = re.sub(r'[，。！？、]{2,}', lambda m: m.group(0)[0], cleaned)
        cleaned = cleaned.strip(' ，。！？、,.:：；;')
        return cleaned

    def _say_wakeup_ack(self):
        """Atomically replace older speech with the short wake reply."""
        tts_text = "我在"
        self._publish_conversation_event(
            "assistant", "reply", tts_text)
        self._tts_pending = True
        self._tts_active = False
        self._current_tts_text = tts_text
        self._set_runtime_status("listening", "已唤醒，正在听")
        if self._tts_timer is not None:
            self._tts_timer.cancel()
            self._tts_timer = None
        msg = String()
        msg.data = tts_text
        self._tts_interrupt_pub.publish(msg)
        self._tts_timer = threading.Timer(
            3.5, self._tts_fallback_done)
        self._tts_timer.daemon = True
        self._tts_timer.start()

    def _say(self, text, sources=None, event_type="reply"):
        tts_text = self._sanitize_tts_text(text)
        if not tts_text:
            tts_text = "好的"
            self.get_logger().warn(
                "TTS text empty after sanitization, fallback. Original: %s"
                % repr(str(text or "")[:120]))
        # The conversation view must match what is actually spoken and must
        # never expose model tool-call JSON.
        self._publish_conversation_event(
            "assistant", event_type, tts_text, sources=sources)
        self._tts_pending = True
        self._tts_active = False
        # 回声检测和回调匹配使用清洗后文本（与实际播报一致）
        self._current_tts_text = tts_text
        if self._post_tts_action is not None:
            self._post_tts_action["text"] = tts_text
        self._set_runtime_status("queued", "等待播报")
        if hasattr(self, '_tts_timer') and self._tts_timer is not None:
            self._tts_timer.cancel()
            self._tts_timer = None
        msg = String(); msg.data = tts_text; self._tts_pub.publish(msg)
        # A missing terminal callback must never keep the voice session in a
        # speaking state for minutes when a long explanation or output device
        # fails.  The player reports real completion; this is strictly a cap.
        tts_dur = min(45.0, max(3.5, len(tts_text) * 0.2 + 2.0))
        self._tts_timer = threading.Timer(tts_dur, self._tts_fallback_done)
        self._tts_timer.daemon = True
        self._tts_timer.start()

    def _on_tts_done(self, msg):
        """tts_player 播放完成后发布 /tts_done，精确知道播放结束时间"""
        completed = str(msg.data or "").strip()
        with self._guide_lock:
            follow_prompt = self._follow_confirmation_prompt
            follow_pending = bool(
                follow_prompt and not self._follow_confirmation_armed)
        arm_follow_confirmation = follow_pending
        if self._tts_active or self._tts_pending:
            completed_text = str(msg.data or self._current_tts_text)
            if (self._current_tts_text and completed_text and
                    completed_text != self._current_tts_text):
                self.get_logger().info(
                    "Ignoring stale TTS completion after interrupt: '%s'" %
                    completed_text)
                return
            # 取消兜底 Timer，用精确的 /tts_done 信号
            if hasattr(self, '_tts_timer') and self._tts_timer is not None:
                self._tts_timer.cancel()
                self._tts_timer = None
            self._tts_active = False
            self._tts_pending = False
            self._tts_done_time = time.time()
            self._remember_finished_tts()
            self._after_tts_finished(completed_text)
        if arm_follow_confirmation:
            self._arm_follow_confirmation_window(follow_prompt)

    def _on_tts_playback_state(self, msg):
        """Release the dialogue state if the player cannot produce audio."""
        try:
            payload = json.loads(msg.data or "{}")
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        state = str(payload.get("state") or "")
        text = str(payload.get("text") or "")
        if state not in ("failed", "canceled"):
            return
        if not (self._tts_active or self._tts_pending):
            return
        if self._current_tts_text and text and text != self._current_tts_text:
            return
        if self._tts_timer is not None:
            self._tts_timer.cancel()
            self._tts_timer = None
        self._tts_active = False
        self._tts_pending = False
        self._remember_finished_tts()
        self.get_logger().warn(
            "TTS terminal playback state=%s; restoring dialogue" % state)
        self._after_tts_finished(text)

    def _on_tts_started(self, msg):
        self._tts_pending = False
        self._tts_active = True
        self._current_tts_text = str(msg.data or self._current_tts_text)
        if (self._wakeup_enabled and self._wakeup_state == WAKEUP_ACTIVE and
                self._current_tts_text == "我在"):
            self._set_runtime_status("listening", "已唤醒，正在听")
        else:
            self._set_runtime_status("speaking", "正在播报")

    def _on_tts_interrupted(self, msg):
        """Near-end speech stopped TTS; accept the pending ASR without mute delay."""
        if self._tts_timer is not None:
            self._tts_timer.cancel()
            self._tts_timer = None
        self._tts_active = False
        self._tts_pending = False
        if (self._post_tts_action and
                self._post_tts_action.get("text") == self._current_tts_text):
            interrupted_action = self._post_tts_action
            self._post_tts_action = None
            if interrupted_action.get("run_on_interrupted"):
                callback = interrupted_action.get("callback")
                if callback:
                    timer = threading.Timer(0.05, callback)
                    timer.daemon = True
                    timer.start()
        self._tts_done_time = 0.0
        self._remember_finished_tts()
        self._set_runtime_status("listening", "已打断播报，正在听")

    def _remember_finished_tts(self):
        if self._current_tts_text:
            self._last_tts_text = self._current_tts_text
            self._last_tts_finished_at = time.time()
            self._recent_tts_texts.append(
                (self._current_tts_text, self._last_tts_finished_at))
        self._current_tts_text = ""

    @staticmethod
    def _normalize_echo_text(text):
        return re.sub(
            r"[^0-9A-Za-z\u4e00-\u9fff]+", "", str(text or "")).lower()

    def _looks_like_tts_echo(self, text, captured_reference=""):
        heard = self._normalize_echo_text(text)
        if len(heard) < 2:
            return False
        now = time.time()
        references = [captured_reference, self._current_tts_text]
        references.extend(
            value for value, finished_at in self._recent_tts_texts
            if now - finished_at <= 12.0)
        for reference_text in references:
            reference = self._normalize_echo_text(reference_text)
            if not reference:
                continue
            if len(heard) < 8:
                if heard == reference:
                    return True
                dangerous = (
                    "停车", "停止全部", "关闭全部", "关闭所有", "全部停止")
                if (any(token in heard or token in reference
                        for token in dangerous) and
                        SequenceMatcher(None, heard, reference).ratio() >= 0.58):
                    return True
                continue
            if heard in reference or reference in heard:
                return True
            if SequenceMatcher(None, heard, reference).ratio() >= 0.58:
                return True
        return False

    def _on_nav_status(self, msg):
        """监听导航状态（小程序发布），导航完成时取消 nav_active"""
        try:
            data = json.loads(msg.data)
            if data.get("active", False):
                self._set_nav_active(True)
            elif data.get("done", False):
                self._set_nav_active(False)
                self.get_logger().info("Navigation completed, nav_active cleared")
        except Exception:
            pass

    def _on_guide_status(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict):
                return
        except Exception:
            return

        # The idle heartbeat has no map session, but still proves that the
        # guide runtime and Nav2 action client are ready for a first command.
        if status.get("instanceId"):
            self._guide_runtime_at = time.monotonic()
            self._guide_nav_ready = status.get("navReady") is True

        map_name = str(status.get("mapName", ""))
        session_id = str(status.get("sessionId", ""))
        if not map_name or not session_id or not self._catalog_matches_context(map_name, session_id):
            if not status.get("instanceId") or map_name or session_id:
                self.get_logger().warn("Ignored guide status for inactive map session")
            return

        self._guide_status = status
        state = str(status.get("state", "idle"))
        self._set_nav_active(
            state in (
                "starting", "navigating", "explaining", "waiting_next",
                "paused", "waiting_clearance"))
        prompt_key = "%s:%s:%s:%s" % (
            status.get("requestId", ""),
            status.get("index", 0),
            state,
            status.get("reason", ""),
        )

        if state == "waiting_next" and status.get("advanceMode") == "voice_confirm":
            with self._guide_lock:
                if self._guide_prompt_key == prompt_key:
                    return
                self._guide_prompt_key = prompt_key
                self._guide_dialog_state = "prompting_next_confirmation"
            self._close_guide_confirmation_window()
            next_name = str(status.get("nextWaypointName", "下一站"))
            prompt = "当前站点讲解结束，下一站是%s，是否前往？" % next_name
            self._post_tts_action = {
                "text": prompt,
                "callback": lambda: self._arm_guide_confirmation_window(
                    prompt_key),
                "run_on_interrupted": True,
            }
            self._say(prompt)
            return

        self._close_guide_confirmation_window()

        if state == "failed":
            with self._guide_lock:
                self._guide_dialog_state = "awaiting_failure_action"
                if self._guide_prompt_key == prompt_key:
                    return
                self._guide_prompt_key = prompt_key
            if status.get("reason") == "person_blocked_after_3_prompts":
                return
            waypoint_name = str(status.get("waypointName", "当前站点"))
            self._say("前往%s失败，可以说重试、跳过或停止导览" % waypoint_name)
            return

        if state == "completed":
            with self._guide_lock:
                self._guide_dialog_state = "idle"
                if self._guide_prompt_key == prompt_key:
                    return
                self._guide_prompt_key = prompt_key
            if status.get("routeId"):
                self._say("本次导览已完成")
            return

        if state in ("stopped", "idle"):
            with self._guide_lock:
                self._guide_dialog_state = "idle"
            return

        if state in (
                "starting", "navigating", "explaining", "paused",
                "waiting_clearance"):
            with self._guide_lock:
                self._guide_dialog_state = state

    def _handle_pending_guide_response(self, text):
        with self._guide_lock:
            dialog_state = self._guide_dialog_state

        if dialog_state == "awaiting_route":
            route, score = self._find_route(text)
            if route is not None and score > 0:
                with self._guide_lock:
                    self._guide_dialog_state = "starting"
                self._start_route(route)
                return True
            return False

        if dialog_state == "awaiting_next_confirmation":
            if _matches_guide_reply(text, GUIDE_CONFIRM_NO):
                self._close_guide_confirmation_window()
                with self._guide_lock:
                    self._guide_dialog_state = "idle"
                self._publish_guide_command({
                    "action": "stop", "requestId": str(uuid.uuid4())})
                self._say("好的，本次导览到这里")
                return True
            if _matches_guide_reply(text, GUIDE_CONFIRM_YES):
                self._close_guide_confirmation_window()
                with self._guide_lock:
                    self._guide_dialog_state = "navigating"
                self._publish_guide_command({
                    "action": "next", "requestId": str(uuid.uuid4())})
                self._say("好的，前往下一站")
                return True
            normalized = re.sub(r"[\s，。！？、,.!?]", "", str(text or ""))
            question_words = (
                "什么", "怎么", "为什么", "天气", "时间", "几点", "新闻", "价格",
                "哪里", "哪个", "多少", "谁", "吗", "呢")
            if len(normalized) <= 4 and not any(word in normalized for word in question_words):
                self._say("请说前往下一站或结束导览")
                return True
            return False

        if dialog_state == "awaiting_failure_action":
            if _matches_guide_reply(text, GUIDE_RETRY_WORDS):
                with self._guide_lock:
                    self._guide_dialog_state = "navigating"
                self._publish_guide_command({
                    "action": "retry", "requestId": str(uuid.uuid4())})
                self._say("正在重新导航")
                return True
            if "跳过" in text or "下一站" in text:
                with self._guide_lock:
                    self._guide_dialog_state = "navigating"
                self._publish_guide_command({
                    "action": "skip", "requestId": str(uuid.uuid4())})
                self._say("已跳过当前站点")
                return True
            if _matches_guide_reply(text, GUIDE_CONFIRM_NO) or "停止" in text:
                with self._guide_lock:
                    self._guide_dialog_state = "idle"
                self._publish_guide_command({
                    "action": "stop", "requestId": str(uuid.uuid4())})
                self._say("导览已停止")
                return True
        return False


    def _tts_fallback_done(self):
        """Timer 兜底：如果 /tts_done 信号没到，强制结束 TTS 状态（不设 _tts_done_time，避免干扰静音缓冲）"""
        if self._tts_active or self._tts_pending:
            completed_text = self._current_tts_text
            self._tts_active = False
            self._tts_pending = False
            # 不设置 _tts_done_time — 让 ASR_MUTE_AFTER_TTS 缓冲期由 /tts_done 控制
            self.get_logger().warn("TTS fallback timer (no /tts_done signal)")
            self._after_tts_finished(completed_text)

    def _after_tts_finished(self, completed_text=""):
        pending_action = self._post_tts_action
        if pending_action:
            expected = str(pending_action.get("text") or "")
            if not expected or expected == str(completed_text or ""):
                callback = pending_action.get("callback")
                self._post_tts_action = None
                if callback:
                    timer = threading.Timer(0.15, callback)
                    timer.daemon = True
                    timer.start()
                return
        if self._release_music_after_tts:
            self._release_music_after_tts = False
            self._set_music_focus(False)

        if self._follow_confirmation_window_is_open():
            self._set_runtime_status("listening", "等待是否讲解")
            return

        conversation_active = (
            self._music_conversation_active
            or (self._wakeup_enabled and self._wakeup_state == WAKEUP_ACTIVE)
        )
        if conversation_active:
            self._reset_wakeup_timer()

        if self._runtime_error_code:
            self._set_runtime_status(
                "error",
                self._runtime_message or "调用失败",
                self._runtime_error_code,
            )
        elif conversation_active:
            self._set_runtime_status("listening", "已唤醒")
        elif self._wakeup_enabled:
            self._set_runtime_status("waiting_wakeup", "待唤醒")
        else:
            self._set_runtime_status("listening", "对话中")

    def _tts_done(self):
        self._tts_active = False
        self._tts_pending = False
        self._tts_done_time = time.time()
        self._after_tts_finished(self._current_tts_text)

    def _fuzzy_match(self, text):
        for w in FUZZY_GREET:
            if w in text: return "你好"
        for w in FUZZY_NAV:
            if w in text: return "导航"
        for w in FUZZY_FOLLOW:
            if w in text: return "跟随"
        for w in FUZZY_GESTURE:
            if w in text: return "手势控制"
        for w in FUZZY_VISION:
            if w in text: return "视觉识别"
        for w in FUZZY_FORWARD:
            if w in text: return "前进"
        for w in FUZZY_BACK:
            if w in text: return "后退"
        for w in FUZZY_LEFT:
            if w in text: return "左转"
        for w in FUZZY_RIGHT:
            if w in text: return "右转"
        for w in FUZZY_FASTER:
            if w in text: return "快一点"
        for w in FUZZY_SLOWER:
            if w in text: return "慢一点"
        for w in FUZZY_STOP:
            if w in text: return "停车"
        return None

    def _handle_offline_cmd(self, cmd):
        if cmd not in CMD_CONFIG: return
        action, reply = CMD_CONFIG[cmd]
        if action == "forward": vx, wz = self._vx, 0.0
        elif action == "backward": vx, wz = -self._vx, 0.0
        elif action == "forward_left": vx, wz = self._vx * 0.5, self._wz
        elif action == "forward_right": vx, wz = self._vx * 0.5, -self._wz
        elif action == "faster":
            self._vx = min(0.6, self._vx + 0.1); self._say("速度%.1f" % self._vx); return
        elif action == "slower":
            self._vx = max(0.1, self._vx - 0.1); self._say("速度%.1f" % self._vx); return
        elif action == "greet": self._say(reply); return
        elif action == "stop":
            self._stop_visual_modes()
            vx, wz = 0.0, 0.0
        elif action == "slam":
            self._say("建图只能在地图页面手动操作"); return
        elif action == "navigation":
            self._say("请在导航页面手动加载并定位地图"); return
        elif action == "vision":
            self._recognize_exhibit(); return
        elif action in ("follow", "gesture"):
            self._launch_mode(action); return
        elif action == "navigate_to":
            self._navigate_to_waypoint(reply); return
        else: return
        self.get_logger().info("CMD: %s vx=%.2f wz=%.2f" % (cmd, vx, wz))
        self._publish_cmd(vx, wz, self._cmd_dur if action != "stop" else 0.0)
        self._say(reply)

    def _launch_mode(self, mode):
        """启动功能模式

        follow/gesture: 直接启动无底盘驱动的launch文件（与语音共存）
        slam/navigation: 通过r3plus_manager服务启动（会杀掉语音）
        """
        if mode == 'slam':
            self._say("建图只能在地图页面手动操作")
            return
        if mode == 'navigation':
            self._say("请在导航页面手动加载并定位地图")
            return
        # Every feature, including follow and gesture, is owned by the
        # manager.  Starting a private launch process here made stop/switch
        # requests unable to find its children.
        client = self._start_clients.get(mode)
        if client is None:
            self.get_logger().warn("No start service for mode %s" % mode)
            self._say('%s服务未就绪' % {'follow': '跟随', 'gesture': '手势'}.get(mode, mode))
            return
        if mode in ('gesture', 'follow'):
            # A visual node can publish its retained ready status before the
            # Trigger response reaches us. Arm the listener first so a real
            # startup can never be followed by a false timeout reply.
            if mode == 'gesture':
                self._gesture_launch_pending = True
                self._gesture_launch_started_at = time.monotonic()
                timer = threading.Timer(12.0, self._gesture_start_timeout)
            else:
                self._follow_launch_pending = True
                self._follow_launch_started_at = time.monotonic()
                timer = threading.Timer(12.0, self._follow_start_timeout)
            timer.daemon = True
            timer.start()
        def on_done(fut):
            try:
                result = fut.result()
                self.get_logger().info("Mode %s: %s" % (mode, result.message))
                if result.success:
                    # The manager accepted the owned launch.  Status heartbeats
                    # still update the UI, but must not be the only success
                    # criterion: transient-local visual status can arrive
                    # before this subscriber sees it.
                    if mode == 'gesture':
                        self._gesture_launch_pending = False
                    elif mode == 'follow':
                        self._follow_launch_pending = False
                    acknowledgements = {
                        'follow': '跟随模式正在启动，请站在车前中央一到两米处',
                        'gesture': '手势模式正在启动，请将手放在摄像头前',
                    }
                    if mode in acknowledgements:
                        self._say(acknowledgements[mode])
                else:
                    if mode == 'gesture':
                        self._gesture_launch_pending = False
                    elif mode == 'follow':
                        self._follow_launch_pending = False
                    self._say("%s启动失败" % {"follow": "跟随", "gesture": "手势"}.get(mode, mode))
            except Exception as exc:
                self.get_logger().warn("Mode %s error: %s" % (mode, exc))
                if mode == 'gesture':
                    self._gesture_launch_pending = False
                elif mode == 'follow':
                    self._follow_launch_pending = False
                self._say("%s服务不可用" % {"follow": "跟随", "gesture": "手势"}.get(mode, mode))
        if client.service_is_ready():
            client.call_async(Trigger.Request()).add_done_callback(on_done)
        else:
            def retry():
                if client.wait_for_service(timeout_sec=2.0):
                    client.call_async(Trigger.Request()).add_done_callback(on_done)
                else:
                    if mode == 'gesture':
                        self._gesture_launch_pending = False
                    elif mode == 'follow':
                        self._follow_launch_pending = False
                    self._say("%s服务未就绪" % {"follow": "跟随", "gesture": "手势"}.get(mode, mode))
            threading.Thread(target=retry, daemon=True).start()

    def _stop_visual_mode(self, mode):
        """Stop one locally requested visual mode with an actual service ack."""
        client = self._stop_clients.get(mode)
        names = {'follow': '跟随模式', 'gesture': '手势模式', 'vision': '展牌识别'}
        label = names.get(mode, mode)
        if client is None:
            self._say(label + '服务未就绪')
            return

        def on_done(future):
            try:
                result = future.result()
                self._say(('已停止' if result.success else '停止失败：') +
                          (label if result.success else label + str(result.message or '')))
            except Exception:
                self._say(label + '停止服务不可用')

        if client.service_is_ready():
            client.call_async(Trigger.Request()).add_done_callback(on_done)
            return

        def retry():
            if client.wait_for_service(timeout_sec=2.0):
                client.call_async(Trigger.Request()).add_done_callback(on_done)
            else:
                self._say(label + '停止服务未就绪')
        threading.Thread(target=retry, daemon=True).start()

    def _on_gesture_status(self, msg):
        try:
            status = json.loads(msg.data or '{}')
            state = str(status.get('state', ''))
        except (TypeError, ValueError):
            return
        self._gesture_status_at = time.monotonic()
        if (self._gesture_launch_pending and
                self._gesture_status_at >= self._gesture_launch_started_at and
                state in ('ready', 'active', 'manual_paused')):
            self._gesture_launch_pending = False
            self._say("手势模式已启动")

    def _gesture_start_timeout(self):
        if not self._gesture_launch_pending:
            return
        self._gesture_launch_pending = False
        self._say("手势节点没有返回运行状态，请稍后重试")

    def _follow_start_timeout(self):
        if not self._follow_launch_pending:
            return
        self._follow_launch_pending = False
        self._say("跟随节点没有返回运行状态，请稍后重试")

    def _on_exhibit_status(self, msg):
        """Wait for the OCR node's ready heartbeat before sending work."""
        try:
            status = json.loads(msg.data or '{}')
        except (TypeError, ValueError):
            return
        if not isinstance(status, dict):
            return
        self._exhibit_status = status
        self._exhibit_status_at = time.monotonic()
        if status.get('state') != 'ready' or not status.get('cameraReady', False):
            return
        request_id = self._exhibit_pending_request_id
        if not request_id:
            return
        self._dispatch_exhibit_request(request_id)

    def _dispatch_exhibit_request(self, request_id):
        """Send work to an already healthy OCR node without changing modes."""
        if self._exhibit_pending_request_id != request_id:
            return
        self._exhibit_pending_request_id = ''
        if self._exhibit_pending_timer is not None:
            self._exhibit_pending_timer.cancel()
            self._exhibit_pending_timer = None
        message = String()
        message.data = json.dumps({'action': 'recognize_ocr', 'requestId': request_id})
        self._exhibit_pub.publish(message)
        self._say('正在读取眼前展牌')

    def _exhibit_request_timeout(self, request_id):
        if self._exhibit_pending_request_id != request_id:
            return
        self._exhibit_pending_request_id = ''
        self._exhibit_pending_timer = None
        self._say('展牌识别暂未就绪，请稍后重试')

    def _recognize_exhibit(self):
        """Start OCR, then send the request only after its node is reachable."""
        if self._exhibit_pending_request_id:
            self._say('展牌识别正在准备')
            return
        status_fresh = (time.monotonic() - self._exhibit_status_at) <= 3.0
        status = self._exhibit_status if status_fresh else {}
        state = str(status.get('state') or '')
        if state == 'recognizing':
            self._say('正在识别眼前展牌')
            return
        request_id = str(uuid.uuid4())
        self._exhibit_pending_request_id = request_id
        # A cold camera/OCR overlay can take several seconds before its first frame.
        timer = threading.Timer(20.0, self._exhibit_request_timeout, args=(request_id,))
        timer.daemon = True
        self._exhibit_pending_timer = timer
        timer.start()

        # Navigation and follow now own a pre-warmed OCR child.  Reusing that
        # node avoids manager conflicts that used to stop following just to
        # identify one exhibit.
        if state == 'ready' and status.get('cameraReady', False):
            self._dispatch_exhibit_request(request_id)
            return
        follow_live = (time.monotonic() - self._follow_status_at) <= 3.0
        if follow_live and state in ('waiting_camera', 'loading_ocr', ''):
            self._say('跟随中的展牌识别正在准备')
            return

        client = self._start_clients.get('vision')
        if client is None:
            self._exhibit_pending_request_id = ''
            timer.cancel()
            self._exhibit_pending_timer = None
            self._say('展品识别服务不可用')
            return

        def clear_pending():
            self._exhibit_pending_request_id = ''
            if self._exhibit_pending_timer is not None:
                self._exhibit_pending_timer.cancel()
                self._exhibit_pending_timer = None

        if client.service_is_ready():
            future = client.call_async(Trigger.Request())
            def on_done(fut):
                try:
                    if fut.result().success:
                        self._say('正在启动展牌识别')
                    else:
                        clear_pending()
                        self._say('展品识别启动失败')
                except Exception:
                    clear_pending()
                    self._say('展品识别服务不可用')
            future.add_done_callback(on_done)
        else:
            def retry():
                if client.wait_for_service(timeout_sec=2.0):
                    future = client.call_async(Trigger.Request())
                    def on_retry_done(fut):
                        try:
                            if fut.result().success:
                                self._say('正在启动展牌识别')
                            else:
                                clear_pending()
                                self._say('展品识别启动失败')
                        except Exception:
                            clear_pending()
                            self._say('展品识别服务不可用')
                    future.add_done_callback(on_retry_done)
                else:
                    clear_pending()
                    self._say('展品识别服务未就绪')
            threading.Thread(target=retry, daemon=True).start()

    def _stop_sub_mode(self):
        """Compatibility no-op: visual modes are managed by r3plus_manager."""
        self._sub_proc = None
        self._sub_mode = None

    def _stop_visual_modes(self):
        """Stop manager-owned visual modes without ever spawning children."""
        for mode in ('follow', 'gesture', 'vision'):
            client = self._stop_clients.get(mode)
            if client is not None and client.service_is_ready():
                client.call_async(Trigger.Request())

    def _publish_cmd(self, vx, wz, duration):
        if self._user_active: return
        if self._nav_active: return  # Navigation active, don't interfere with Nav2
        self._current_cmd = (vx, wz)
        twist = Twist(); twist.linear.x = vx; twist.angular.z = wz
        self._cmd_pub.publish(twist)
        if self._cmd_timer is not None: self._cmd_timer.cancel(); self._cmd_timer = None
        if self._repeat_timer is not None: self._repeat_timer.cancel(); self._repeat_timer = None
        if duration > 0:
            self._repeat_timer = threading.Timer(0.2, self._repeat_cmd)
            self._repeat_timer.daemon = True; self._repeat_timer.start()
            self._cmd_timer = threading.Timer(duration, self._send_stop)
            self._cmd_timer.daemon = True; self._cmd_timer.start()

    def _repeat_cmd(self):
        if self._user_active: return
        if self._nav_active: return  # Navigation active, don't interfere with Nav2
        if self._current_cmd is not None:
            vx, wz = self._current_cmd
            twist = Twist(); twist.linear.x = vx; twist.angular.z = wz
            self._cmd_pub.publish(twist)
            self._repeat_timer = threading.Timer(0.2, self._repeat_cmd)
            self._repeat_timer.daemon = True; self._repeat_timer.start()

    def _send_stop(self):
        self._current_cmd = None
        if self._repeat_timer is not None: self._repeat_timer.cancel(); self._repeat_timer = None
        # Don't send zero velocity when user is controlling or navigation is active
        # (would override joystick/nav2 commands)
        if self._user_active or self._nav_active:
            return
        twist = Twist(); self._cmd_pub.publish(twist)

    # ============ LLM ============

    def _build_system_prompt(self):
        personality = {
            "friendly": "语气友好自然",
            "professional": "语气专业简洁",
            "cute": "语气活泼但不要使用颜文字",
            "calm": "语气沉稳清晰",
        }.get(self._llm_personality, "语气友好自然")
        language = {"zh": "中文", "en": "English", "ja": "日本語"}.get(
            self._llm_language, "中文")
        point_names = "、".join(str(item.get("name", "")) for item in self._waypoints[:20]) or "无"
        route_names = "、".join(str(item.get("name", "")) for item in self._tour_routes[:20]) or "无"
        self._system_prompt = (
            "你是展厅导览机器人。请用%s回答，%s，正文适合语音朗读。\n"
            "天气、新闻、价格、赛事、政策以及包含'今天、当前、最新、实时'的事实问题，必须先使用web_search；"
            "没有搜索结果时明确说明无法确认，禁止编造。时间和日期由机器人本地处理。\n"
            "机器人动作必须调用robot_action，不要在普通文本里声称动作已经执行。"
            "绝对不能建图、加载地图或切换地图；点位和路线只能使用当前导航页已同步的数据。\n"
            "回复正文必须是纯自然语言，绝对不要输出JSON、代码块、花括号或任何编程符号。\n"
            "用户询问导览路线、点位信息、展厅内容时，必须用自然语言介绍，机器人动作通过 robot_action 工具调用。\n"
            "当前点位：%s。当前路线：%s。"
        ) % (language, personality, point_names, route_names)

    def _response_tools(self, include_search=False, allowed_actions=None):
        tools = []
        if include_search and self._web_search_enabled and self._web_search_available is not False:
            tools.append({"type": "web_search"})
        allowed = sorted(set(allowed_actions or ()))
        if not allowed:
            return tools
        tools.append({
            "type": "function",
            "name": "robot_action",
            "description": "控制机器人运动、导览、辅助功能或本地音乐。不能建图、加载或切换地图。",
            "parameters": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": allowed
                    },
                    "vx": {"type": "number", "minimum": -0.4, "maximum": 0.4},
                    "wz": {"type": "number", "minimum": -0.6, "maximum": 0.6},
                    "name": {"type": "string"},
                    "command": {
                        "type": "string",
                        "enum": ["pause", "resume", "next", "previous", "stop", "play",
                                 "set_volume", "retry", "skip"]
                    },
                    "volume": {"type": "integer", "minimum": 0, "maximum": 100}
                },
                "required": ["action"],
                "additionalProperties": False
            }
        })
        return tools

    def _publish_llm_status(
            self, state, message="", request_id="", error_code=""):
        msg = String()
        msg.data = json.dumps({
            "state": state,
            "message": str(message or ""),
            "requestId": str(request_id or ""),
            "errorCode": str(error_code or ""),
            "modelId": self._llm_model,
            "at": int(time.time() * 1000),
        }, ensure_ascii=False)
        self._llm_status_pub.publish(msg)

    def _collect_sources(self, value, sources):
        if isinstance(value, dict):
            url = value.get("url")
            if isinstance(url, str) and url.startswith(("http://", "https://")):
                title = str(value.get("title") or value.get("name") or url)
                if not any(item["url"] == url for item in sources):
                    sources.append({"title": title, "url": url})
            for child in value.values():
                self._collect_sources(child, sources)
        elif isinstance(value, list):
            for child in value:
                self._collect_sources(child, sources)

    def _parse_responses_output(self, result):
        texts = []
        calls = []
        sources = []
        searched = False
        top_message = result.get("message")
        if isinstance(top_message, dict):
            top_content = top_message.get("content", "")
            if isinstance(top_content, str) and top_content.strip():
                texts.append(top_content)
            elif isinstance(top_content, list):
                for content in top_content:
                    if not isinstance(content, dict):
                        continue
                    if content.get("type") in ("output_text", "text") and content.get("text"):
                        texts.append(str(content.get("text")))
                    self._collect_sources(content.get("annotations", []), sources)
        for item in result.get("output", []) or []:
            if not isinstance(item, dict):
                continue
            item_type = str(item.get("type", ""))
            if "web_search" in item_type:
                searched = True
            if item_type == "function_call":
                try:
                    arguments = json.loads(item.get("arguments") or "{}")
                except Exception:
                    arguments = {}
                calls.append({"name": item.get("name", ""), "arguments": arguments})
            for content in item.get("content", []) or []:
                if content.get("type") in ("output_text", "text") and content.get("text"):
                    texts.append(str(content.get("text")))
                self._collect_sources(content.get("annotations", []), sources)
            self._collect_sources(item.get("sources", []), sources)
        if not texts and isinstance(result.get("output_text"), str):
            texts.append(result["output_text"])
        self._collect_sources(result.get("sources", []), sources)
        return "\n".join(texts).strip(), calls, sources, searched

    def _publish_llm_response(self, text, sources, searched=False, request_id=""):
        msg = String()
        msg.data = json.dumps({
            "text": str(text or ""),
            "sources": sources or [],
            "searched": bool(searched),
            "requestId": str(request_id or ""),
        }, ensure_ascii=False)
        self._llm_response_pub.publish(msg)

    def _consume_inline_robot_action(self, text, allowed_actions):
        """Execute a tool call emitted as JSON text by a legacy model."""
        original = str(text or "")
        allowed = set(allowed_actions or ())
        if not original or not allowed:
            return original, 0, 0

        executed = 0
        rejected = 0
        spans = []
        for match in re.finditer(r"\{[^{}]*\}", original):
            try:
                payload = json.loads(match.group(0))
            except (json.JSONDecodeError, ValueError):
                continue
            if not isinstance(payload, dict) or "action" not in payload:
                continue
            action = str(payload.get("action") or "")
            spans.append(match.span())
            if executed == 0 and action in allowed:
                self.get_logger().warn(
                    "Executing model action recovered from JSON text: %s"
                    % action)
                self._execute_robot_function(payload)
                executed += 1
            else:
                rejected += 1
                if action not in allowed:
                    self.get_logger().warn(
                        "Rejected unauthorized JSON-text action: %s" % action)

        if not spans:
            return original, 0, 0
        pieces = []
        cursor = 0
        for start, end in spans:
            pieces.append(original[cursor:start])
            cursor = end
        pieces.append(original[cursor:])
        cleaned = "".join(pieces).strip()
        return cleaned, executed, rejected

    def _llm_error_message(self, state):
        return {
            "unauthorized": "联网服务鉴权失败，请检查功能页面高级设置中的 API Key",
            "rate_limited": "联网服务请求过于频繁，请稍后再试",
            "timeout": "联网服务响应超时，请检查网络后重试",
            "model_error": "联网模型调用失败，请检查模型 ID 和服务权限",
            "model_not_open": "当前模型未开通，请在高级设置中更换为火山账号已开通的模型",
            "search_unavailable": "火山账号尚未开通联网搜索，请在功能页面高级设置中检查服务权限",
            "config_invalid": "语音配置无效，请检查功能页面高级设置",
        }.get(state, "联网服务暂时不可用")

    @staticmethod
    def _needs_realtime_search(text):
        value = str(text or "")
        return any(keyword in value for keyword in (
            "天气", "新闻", "最新", "实时", "价格", "股价", "金价", "油价",
            "比赛", "赛程", "比分", "政策", "热搜", "今天发生",
            "大事", "要闻", "热点", "发生了什么", "有什么事"))

    def _make_responses_request(
            self, text, tools, max_output_tokens=1200, use_previous=True):
        uses_search = any(tool.get("type") == "web_search" for tool in tools)
        body = {
            "model": self._llm_model,
            "instructions": self._system_prompt,
            "input": text,
            "store": True,
            "thinking": {"type": "disabled"},
            "max_output_tokens": int(max_output_tokens),
        }
        if tools:
            body["tools"] = tools
            body["tool_choice"] = "auto"
        if use_previous and self._previous_response_id:
            body["previous_response_id"] = self._previous_response_id
        request = urllib.request.Request(
            "https://ark.cn-beijing.volces.com/api/v3/responses",
            data=json.dumps(body, ensure_ascii=False).encode("utf-8"),
            headers={"Content-Type": "application/json", "Authorization": "Bearer %s" % self._llm_key},
            method="POST")
        with urllib.request.urlopen(request, timeout=65 if uses_search else 35) as response:
            return json.loads(response.read().decode("utf-8"))

    @staticmethod
    def _merge_response_prefix(prefix, text):
        leading = str(prefix or "").strip()
        body = str(text or "").strip()
        if not leading:
            return body
        if not body:
            return leading
        return leading.rstrip("。！？") + "。" + body

    def _consume_responses_result(
            self, result, request_id="", allowed_actions=None,
            response_prefix=""):
        answer, calls, sources, searched = self._parse_responses_output(result)
        response_id = str(result.get("id") or "")
        response_status = str(result.get("status", ""))
        self.get_logger().info(
            "Responses result: status=%s, output_types=%s, text=%s, calls=%d, searched=%s" % (
                response_status,
                [str(item.get("type", "")) for item in result.get("output", []) or []
                 if isinstance(item, dict)],
                bool(answer), len(calls), searched))
        if response_status == "incomplete":
            raise EmptyResponsesResult(result)
        allowed = set(allowed_actions or ())
        executed_calls = 0
        rejected_calls = 0
        for call in calls:
            if call.get("name") == "robot_action":
                arguments = call.get("arguments") or {}
                action = str(arguments.get("action") or "")
                if action in allowed:
                    self._execute_robot_function(arguments)
                    executed_calls += 1
                else:
                    rejected_calls += 1
                    self.get_logger().warn(
                        "Rejected unauthorized robot action '%s'" % action)
        if answer and not executed_calls:
            answer, inline_executed, inline_rejected = (
                self._consume_inline_robot_action(answer, allowed))
            executed_calls += inline_executed
            rejected_calls += inline_rejected
        if answer:
            answer = self._merge_response_prefix(response_prefix, answer)
            self._previous_response_id = response_id or self._previous_response_id
            display_answer = self._sanitize_tts_text(answer)
            self._publish_llm_response(display_answer, sources, searched, request_id)
            self._say(answer, sources=sources)
        elif executed_calls:
            self._previous_response_id = response_id or self._previous_response_id
        elif rejected_calls and not executed_calls:
            raise UnauthorizedActionResult(
                "Responses attempted an unauthorized robot action")
        elif not calls:
            raise EmptyResponsesResult(result)
        else:
            self._previous_response_id = ""
        if searched:
            self._web_search_available = True
        self._runtime_error_code = ""
        self._publish_llm_status("ready", "联网搜索完成" if searched else "回答完成", request_id)

    def _fallback_chat_completion(
            self, text, request_id="", response_prefix="",
            allowed_actions=None):
        self._publish_llm_status(
            "fallback", "Responses 无正文，正在使用兼容问答", request_id)
        self._set_runtime_status("thinking", "正在使用兼容问答")
        body = {
            "model": self._llm_model,
            "messages": [
                {"role": "system", "content": self._system_prompt},
                {"role": "user", "content": text},
            ],
            "max_tokens": 1200,
            "temperature": 0.5,
        }
        # 补齐 tools 参数，确保兜底路径也走 Function Calling
        tools = self._response_tools(include_search=False,
                                     allowed_actions=allowed_actions)
        if tools:
            body["tools"] = tools
            body["tool_choice"] = "auto"
        request = urllib.request.Request(
            "https://ark.cn-beijing.volces.com/api/v3/chat/completions",
            data=json.dumps(body, ensure_ascii=False).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": "Bearer %s" % self._llm_key,
            },
            method="POST")
        with urllib.request.urlopen(request, timeout=35) as response:
            result = json.loads(response.read().decode("utf-8"))
        choices = result.get("choices") or []
        message = choices[0].get("message", {}) if choices else {}
        # 处理 tool_calls（与主路径一致的 Function Calling 逻辑）
        tool_calls = message.get("tool_calls") or []
        allowed = set(allowed_actions or ())
        for tc in tool_calls:
            fn = tc.get("function") or {}
            if fn.get("name") == "robot_action":
                try:
                    arguments = json.loads(fn.get("arguments") or "{}")
                except (json.JSONDecodeError, ValueError):
                    arguments = {}
                action = str(arguments.get("action", ""))
                if action in allowed:
                    self._execute_robot_function(arguments)
        answer = message.get("content", "")
        if isinstance(answer, list):
            answer = "".join(
                str(item.get("text", "")) for item in answer
                if isinstance(item, dict))
        answer = str(answer or "").strip()
        answer, inline_executed, inline_rejected = (
            self._consume_inline_robot_action(answer, allowed))
        if not answer:
            if inline_executed:
                self._publish_llm_status(
                    "ready", "机器人指令已执行", request_id)
                return
            if inline_rejected:
                raise UnauthorizedActionResult(
                    "Chat Completions attempted an unauthorized action")
            raise RuntimeError("Chat Completions returned no text")
        answer = self._merge_response_prefix(response_prefix, answer)
        self._previous_response_id = ""
        self._runtime_error_code = ""
        display_answer = self._sanitize_tts_text(answer)
        self._publish_llm_response(display_answer, [], False, request_id)
        self._say(answer)
        self._publish_llm_status("ready", "兼容问答完成", request_id)

    def _llm_query_is_current(self, generation):
        with self._llm_state_lock:
            return generation == self._llm_generation

    def _cancel_active_llm(self):
        with self._llm_state_lock:
            if not self._llm_busy:
                return False
            self._llm_generation += 1
            self._llm_busy = False
        self.get_logger().info("Canceled stale LLM request for newer local input")
        self._publish_llm_status("ready", "已切换到本地处理")
        return True

    def _start_llm_query(
            self, text, force_search=False, request_id="",
            response_prefix=""):
        with self._llm_state_lock:
            self._llm_generation += 1
            generation = self._llm_generation
            self._llm_busy = True
            self._llm_busy_time = time.time()
        worker = threading.Thread(
            target=self._query_llm,
            args=(text, force_search, request_id, response_prefix, generation),
            daemon=True)
        worker.start()

    def _query_llm(
            self, text, force_search=False, request_id="",
            response_prefix="", generation=None):
        if not self._llm_key:
            self._publish_llm_status("unauthorized", "未配置 API Key", request_id)
            self._set_runtime_status(
                "error", self._llm_error_message("unauthorized"), "unauthorized")
            self._say(self._merge_response_prefix(
                response_prefix, self._llm_error_message("unauthorized")))
            return
        with self._llm_lock:
            with self._llm_state_lock:
                if generation is not None and generation != self._llm_generation:
                    return
                self._llm_busy = True
                self._llm_busy_time = time.time()
            needs_search = force_search or self._needs_realtime_search(text)
            self._runtime_error_code = ""
            self._set_runtime_status(
                "thinking", "正在联网搜索" if needs_search else "正在思考")
            self._publish_llm_status(
                "searching" if needs_search else "thinking",
                "正在联网搜索" if needs_search else "正在处理", request_id)
            try:
                if self._check_fixed_dialogue(text):
                    return
                self._build_system_prompt()
                allowed_actions = self._authorized_robot_actions(text)
                tools = self._response_tools(needs_search, allowed_actions)
                result = self._make_responses_request(
                    text, tools, max_output_tokens=1200, use_previous=True)
                if generation is not None and not self._llm_query_is_current(generation):
                    return
                try:
                    self._consume_responses_result(
                        result, request_id, allowed_actions,
                        response_prefix)
                except (EmptyResponsesResult, UnauthorizedActionResult) as first_empty:
                    self.get_logger().warn(str(first_empty))
                    self._publish_llm_status(
                        "incomplete", "响应不完整，正在重试", request_id)
                    self._set_runtime_status("thinking", "响应不完整，正在重试")
                    self._previous_response_id = ""
                    retry_actions = (
                        set() if isinstance(first_empty, UnauthorizedActionResult)
                        else allowed_actions)
                    retry_tools = self._response_tools(
                        needs_search, retry_actions)
                    retry_result = self._make_responses_request(
                        text, retry_tools, max_output_tokens=2000,
                        use_previous=False)
                    if generation is not None and not self._llm_query_is_current(generation):
                        return
                    try:
                        self._consume_responses_result(
                            retry_result, request_id, retry_actions,
                            response_prefix)
                    except (EmptyResponsesResult, UnauthorizedActionResult):
                        if needs_search:
                            raise
                        self._fallback_chat_completion(
                            text, request_id, response_prefix,
                            allowed_actions=allowed_actions)
            except urllib.error.HTTPError as exc:
                if generation is not None and not self._llm_query_is_current(generation):
                    return
                try:
                    error_payload = json.loads(exc.read().decode("utf-8", "replace"))
                    error_code = str(error_payload.get("error", {}).get("code", ""))
                except Exception:
                    error_code = ""
                if error_code == "ToolNotOpen":
                    self._web_search_available = False
                    if not force_search and not self._needs_realtime_search(text):
                        try:
                            fallback_tools = self._response_tools(
                                False, allowed_actions)
                            result = self._make_responses_request(
                                text, fallback_tools,
                                max_output_tokens=1200, use_previous=False)
                            try:
                                self._consume_responses_result(
                                    result, request_id, allowed_actions,
                                    response_prefix)
                            except (EmptyResponsesResult, UnauthorizedActionResult):
                                self._fallback_chat_completion(
                                    text, request_id, response_prefix,
                                    allowed_actions=allowed_actions)
                            return
                        except Exception as fallback_exc:
                            self.get_logger().warn("Responses fallback without search failed: %s" % fallback_exc)
                    state = "search_unavailable"
                    self._publish_llm_status(
                        state, self._llm_error_message(state), request_id,
                        error_code)
                    self._set_runtime_status(
                        "error", self._llm_error_message(state), state)
                    self._say(self._merge_response_prefix(
                        response_prefix, self._llm_error_message(state)))
                    return
                if error_code == "ModelNotOpen":
                    state = "model_not_open"
                elif exc.code in (401, 403):
                    state = "unauthorized"
                elif exc.code == 429:
                    state = "rate_limited"
                else:
                    state = "model_error"
                self.get_logger().warn(
                    "Responses API HTTP %s code=%s" % (
                        exc.code, error_code or "unknown"))
                self._publish_llm_status(
                    state, self._llm_error_message(state), request_id,
                    error_code)
                self._set_runtime_status(
                    "error", self._llm_error_message(state), state)
                self._say(self._merge_response_prefix(
                    response_prefix, self._llm_error_message(state)))
            except (TimeoutError, urllib.error.URLError) as exc:
                if generation is not None and not self._llm_query_is_current(generation):
                    return
                self.get_logger().warn("Responses API network error: %s" % exc)
                self._publish_llm_status("timeout", self._llm_error_message("timeout"), request_id)
                self._set_runtime_status(
                    "error", self._llm_error_message("timeout"), "timeout")
                self._say(self._merge_response_prefix(
                    response_prefix, self._llm_error_message("timeout")))
            except Exception as exc:
                if generation is not None and not self._llm_query_is_current(generation):
                    return
                self.get_logger().warn("Responses API error: %s" % exc)
                self._publish_llm_status("model_error", self._llm_error_message("model_error"), request_id)
                self._set_runtime_status(
                    "error", self._llm_error_message("model_error"), "model_error")
                self._say(self._merge_response_prefix(
                    response_prefix, self._llm_error_message("model_error")))
            finally:
                with self._llm_state_lock:
                    if generation is None or generation == self._llm_generation:
                        self._llm_busy = False

    def _on_llm_test(self, msg):
        try:
            data = json.loads(msg.data) if msg.data else {}
        except Exception:
            data = {}
        request_id = str(data.get("requestId") or uuid.uuid4())
        test_type = str(data.get("type") or "search")
        if test_type == "search":
            self._web_search_available = None
        self._start_llm_query(
            "请只回复：模型验证成功。" if test_type == "model"
            else "请联网搜索并用一句话回答今天最值得关注的一条科技新闻。",
            test_type == "search", request_id)

    def _execute_robot_function(self, data):
        action = str(data.get("action", ""))
        if action == "move":
            if self._user_active:
                self._say("手动遥控正在使用，未执行语音运动指令")
                return
            vx = max(-0.4, min(0.4, float(data.get("vx", 0))))
            wz = max(-0.6, min(0.6, float(data.get("wz", 0))))
            self._publish_cmd(vx, wz, self._cmd_dur)
            self._say("好的")
        elif action == "stop":
            self._send_stop(); self._say("已停车")
        elif action == "vision":
            self._recognize_exhibit()
        elif action in ("follow", "gesture"):
            self._launch_mode(action)
        elif action == "stop_all":
            self._request_stop_all_confirmation()
        elif action == "status":
            self._query_status()
        elif action == "navigate_to":
            self._navigate_to_waypoint(str(data.get("name", "")))
        elif action == "start_tour":
            name = str(data.get("name", ""))
            if name:
                if not self._handle_guide_phrase("开始%s导览" % name):
                    self._say("没有找到这条导览路线")
            else:
                self._start_default_tour()
        elif action == "tour_control":
            command = str(data.get("command", "stop"))
            if command in ("pause", "resume", "next", "retry", "skip", "stop"):
                self._publish_guide_command({"action": command, "requestId": str(uuid.uuid4())})
        elif action == "music_control":
            command = str(data.get("command", "play"))
            kwargs = {}
            if command == "set_volume":
                kwargs["volume"] = max(0, min(100, int(data.get("volume", 70))))
            if command == "play" and data.get("name"):
                self._play_music_by_name(str(data.get("name")))
                return
            self._ensure_music(lambda: self._send_music_command(command, **kwargs))
            self._say("音乐指令已执行")

    def _stop_all_modes(self):
        if self._music_focus_timer is not None:
            self._music_focus_timer.cancel()
            self._music_focus_timer = None
        self._close_guide_confirmation_window()
        self._close_follow_confirmation_window()
        self._send_music_command("stop")
        self._cancel_pending_guide_start()
        with self._guide_lock:
            self._guide_dialog_state = "idle"
        self._publish_guide_command({"action": "stop", "requestId": str(uuid.uuid4())})
        if self._stop_all_client.service_is_ready():
            self._stop_all_client.call_async(Trigger.Request())
            return
        for mode in MODE_LIST:
            client = self._stop_clients.get(mode)
            if client and client.service_is_ready():
                req = Trigger.Request(); client.call_async(req)

    def _query_status(self):
        if not self._status_client.service_is_ready():
            self._say("状态服务不可用"); return
        req = Trigger.Request(); future = self._status_client.call_async(req)
        def on_done(fut):
            try:
                r = fut.result()
                if r.success and r.message:
                    d = json.loads(r.message)
                    running = [n for n, v in d.get("nodes", {}).items() if v.get("running")]
                    self._say("运行中: " + ", ".join(running) if running else "无功能运行")
                else: self._say("查询失败")
            except: self._say("查询失败")
        future.add_done_callback(on_done)

    def _switch_voice(self, voice_name):
        msg = String(); msg.data = voice_name; self._voice_pub.publish(msg)

    def _set_nav_active(self, active, refresh=False):
        """Set navigation active state. When active, voice motion commands are blocked."""
        active = bool(active)
        if self._nav_active == active and not refresh:
            return
        self._nav_active = active
        if self._nav_active_timer is not None:
            self._nav_active_timer.cancel()
            self._nav_active_timer = None
        if active:
            # 60s watchdog: auto-deactivate if nav_status not received
            self._nav_active_timer = threading.Timer(60.0, self._on_nav_timeout)
            self._nav_active_timer.daemon = True
            self._nav_active_timer.start()
            self.get_logger().info("Nav active: voice motion blocked (60s watchdog)")
        else:
            self.get_logger().info("Nav inactive: voice motion resumed")

    def _on_nav_timeout(self):
        """Navigation watchdog timeout - auto deactivate"""
        if self._nav_active:
            guide_state = str(self._guide_status.get("state", ""))
            if guide_state in ("starting", "navigating", "explaining", "waiting_next", "paused"):
                self.get_logger().info("Guide still active; extending navigation watchdog")
                self._set_nav_active(True, refresh=True)
                return
            self._nav_active = False
            self.get_logger().warn("Nav active watchdog timeout, auto-deactivating")

    def destroy_node(self):
        self._close_guide_confirmation_window()
        self._close_follow_confirmation_window()
        if self._music_focus_timer is not None:
            self._music_focus_timer.cancel()
            self._music_focus_timer = None
        self._running = False
        self._cancel_pending_guide_start()
        self._stop_sub_mode()
        if self._sensevoice_proc is not None:
            try: self._sensevoice_proc.terminate()
            except: pass
        if self._wakeup_timer: self._wakeup_timer.cancel()
        if self._user_pause_timer: self._user_pause_timer.cancel()
        if self._tts_timer: self._tts_timer.cancel()
        if self._pending_stop_all_timer:
            self._pending_stop_all_timer.cancel()
        if self._nav_active_timer: self._nav_active_timer.cancel()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VoiceControlNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
