#!/usr/bin/env python3
"""
voice_control_node.py - 离线+在线语音交互控制节点

功能：
  - 离线命令词 + 模糊匹配
  - 在线 LLM (火山引擎豆包) 智能对话
  - 唤醒词模式
  - 用户遥控优先级 (/user_control)
  - 固定对话 / 天气查询 / 语音导航到自定义点位
  - 时间/日期注入 system prompt，LLM 可回答时间相关问题

修复记录:
  - 唤醒词关闭后立即生效，不再需要说"你好小车"
  - TTS 播放期间 ASR 结果缓存，播放结束后处理（避免丢弃用户语音）
  - TTS 播放结束后增加静音缓冲期，防止 ASR 录入自己的回声
  - LLM 查询增加超时保护，防止 _llm_busy 永久卡住
  - _on_voice_config 中 wakeup_enabled 类型安全处理
"""

import json
import random
import re
import subprocess
import math
import os
import sys
import threading
import time
import urllib.request
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String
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
    "你好": ("greet", "你好，请下指令"),
    "你是谁": ("greet", "我是智能小车"),
    "你好小车": ("greet", "你好，我在"),
    "开过来": ("forward", "我过来了"),
    "走开": ("backward", "好的，我退后"),
    "建图": ("slam", "好的，开始建图"),
    "开始建图": ("slam", "好的，开始建图"),
    "导航": ("navigation", "好的，开启导航"),
    "开始导航": ("navigation", "好的，开启导航"),
    "跟随": ("follow", "好的，跟随模式"),
    "跟着我走": ("follow", "好的，跟随模式"),
    "手势控制": ("gesture", "好的，手势模式"),
    "手势模式": ("gesture", "好的，手势模式"),
    "视觉识别": ("vision", "好的，视觉识别"),
    "看一看看": ("vision", "好的，视觉识别"),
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
FUZZY_SLAM = {"建图", "地图", "画地图", "扫描", "扫图"}
FUZZY_NAV = {"导航", "带路", "引路", "指路", "去哪里"}
FUZZY_FOLLOW = {"跟随", "跟着", "跟着我", "跟着走", "跟我走"}
FUZZY_GESTURE = {"手势", "比划", "手势控制"}
FUZZY_VISION = {"视觉", "识别", "看一看看", "看到了什么", "看前面"}

WAKEUP_WAITING = 'wakeup'
WAKEUP_ACTIVE = 'active'
WAKEUP_TIMEOUT = 15.0

# LLM 查询超时（秒）— 超时后自动恢复 _llm_busy
LLM_TIMEOUT = 12.0
# TTS 播放结束后 ASR 静音缓冲期（秒）— 防止录入 TTS 回声
# 2.0s 静音缓冲，ASTRA Pro 麦克风离扬声器近，回声较强
ASR_MUTE_AFTER_TTS = 2.0

# SenseVoice 输出解析正则
RE_ASR = re.compile(r'asr msg:\s*(.+?)[,\s]*$')
RE_CMD = re.compile(r'recv cmd word:\s*(.+?)\s*$')

MODE_LIST = ['slam', 'navigation', 'follow', 'gesture', 'voice', 'vision']


def _to_bool(val):
    """安全地将各种类型转为 bool，处理字符串 'false'/'0' 等情况"""
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        return val != 0
    if isinstance(val, str):
        return val.lower() not in ('false', '0', 'no', 'off', '')
    return bool(val)


class VoiceControlNode(Node):

    def __init__(self):
        super().__init__("voice_control")

        self.declare_parameter("vx", 0.3)
        self.declare_parameter("wz", 0.5)
        self.declare_parameter("cmd_duration", 2.0)
        self.declare_parameter("llm_api_key", "")
        self.declare_parameter("llm_model", "doubao-seed-evolving")
        self.declare_parameter("llm_personality", "friendly")
        self.declare_parameter("llm_language", "zh")
        self.declare_parameter("wakeup_enabled", False)
        self.declare_parameter("wakeup_word", "你好小车")
        self.declare_parameter("debug", True)
        self.declare_parameter("mic_name", "plughw:0,0")

        self._vx = self.get_parameter("vx").value
        self._wz = self.get_parameter("wz").value
        self._cmd_dur = self.get_parameter("cmd_duration").value
        self._llm_key = self.get_parameter("llm_api_key").value
        self._llm_model = self.get_parameter("llm_model").value
        self._llm_personality = self.get_parameter("llm_personality").value
        self._llm_language = self.get_parameter("llm_language").value
        self._llm_enabled = bool(self._llm_key)
        self._debug = self.get_parameter("debug").value
        self._mic_name = self.get_parameter("mic_name").value

        self._wakeup_enabled = self.get_parameter("wakeup_enabled").value
        self._wakeup_word = self.get_parameter("wakeup_word").value
        # 关闭唤醒词时直接进入活跃状态，开启唤醒词则等待
        self._wakeup_state = WAKEUP_ACTIVE if not self._wakeup_enabled else WAKEUP_WAITING
        self._wakeup_timer = None

        self._fixed_dialogues = []
        self._user_active = False
        self._user_pause_timer = None
        self._waypoints = []

        self._start_clients = {}
        self._stop_clients = {}
        for mode in MODE_LIST:
            self._start_clients[mode] = self.create_client(Trigger, '/start_' + mode)
            self._stop_clients[mode] = self.create_client(Trigger, '/stop_' + mode)
        # base 不在 MODE_LIST 中但需要用到（确保底盘驱动在运行）
        self._start_clients['base'] = self.create_client(Trigger, '/start_base')
        self._stop_clients['base'] = self.create_client(Trigger, '/stop_base')

        self._beep_client = self.create_client(SetBool, '/set_beep')
        self._status_client = self.create_client(Trigger, '/r3plus/status')

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._tts_pub = self.create_publisher(String, "/tts_text", 10)
        self._voice_pub = self.create_publisher(String, "/voice_select", 10)
        self._asr_pub = self.create_publisher(String, "/asr_text", 10)
        self._status_pub = self.create_publisher(String, "/feature_status", 10)
        self._goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

        self._config_sub = self.create_subscription(
            String, "/voice_config", self._on_voice_config, 10)
        self._user_control_sub = self.create_subscription(
            String, "/user_control", self._on_user_control, 10)
        self._waypoints_sub = self.create_subscription(
            String, "/waypoints", self._on_waypoints, 10)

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
        self._tts_timer = None  # TTS 兜底 Timer（/tts_done 到达时取消）
        self._tts_done_time = 0.0  # TTS 播放结束的时间戳
        self._nav_active = False
        self._nav_active_timer = None  # 60s watchdog for nav_active

        self.create_subscription(String, '/tts_done', self._on_tts_done, 10)
        self.create_subscription(String, '/nav_status', self._on_nav_status, 10)
        # 订阅 sensevoice_ros2 发布的 ASR 识别结果（topic 方式，而非 stdout 解析）
        self.create_subscription(String, '/asr_text', self._on_asr_text, 10)
        self._start_sensevoice()
        self._status_timer = self.create_timer(2.0, self._publish_status)

        status = "离线命令词"
        if self._llm_enabled:
            status += " + 在线LLM(火山引擎)"
        wakeup_status = "唤醒词=" + self._wakeup_word if self._wakeup_enabled else "无唤醒(直接对话)"
        self.get_logger().info("VoiceControl ready: %s, %s, vx=%s, wz=%s" % (status, wakeup_status, self._vx, self._wz))
        self._build_system_prompt()

    # ============ 点位管理 ============

    def _on_waypoints(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, list):
                self._waypoints = data
                names = [w.get("name", "?") for w in data]
                self.get_logger().info("Waypoints updated: %d points — %s" % (len(data), ", ".join(names[:5])))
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

    def _navigate_to_waypoint(self, name):
        wp, score = self._find_waypoint(name)
        if wp is None or score == 0:
            available = ", ".join([w.get("name", "?") for w in self._waypoints[:8]])
            if available:
                self._say("没找到%s，可用的点位有：%s" % (name, available))
            else:
                self._say("没有保存的点位，请先在地图页面添加")
            return
        x = float(wp.get("x", 0))
        y = float(wp.get("y", 0))
        yaw = float(wp.get("yaw", 0))
        wp_name = wp.get("name", name)
        self.get_logger().info("Navigating to '%s' (%.2f, %.2f)" % (wp_name, x, y))
        self._ensure_navigation()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        self._goal_pub.publish(pose)
        self._set_nav_active(True)
        self._say("好的，导航到%s" % wp_name)

    def _ensure_navigation(self):
        client = self._start_clients.get("navigation")
        if client is None:
            return
        if client.service_is_ready():
            req = Trigger.Request()
            future = client.call_async(req)
            def on_done(fut):
                try:
                    result = fut.result()
                    if result.success:
                        self.get_logger().info("Navigation auto-started")
                    else:
                        self.get_logger().warn("Navigation auto-start failed: %s" % result.message)
                except Exception as e:
                    self.get_logger().warn("Navigation auto-start error: %s" % e)
            future.add_done_callback(on_done)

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

    def _publish_status(self):
        voice_state = self._wakeup_state if self._wakeup_enabled else 'active'
        msg = String()
        msg.data = "follow:idle,gesture:idle,voice:%s,vision:idle" % voice_state
        self._status_pub.publish(msg)
        # Also publish nav status for nav_active management
        if self._nav_active:
            nav_msg = String()
            nav_msg.data = '{"active": true}'
            self.create_publisher(String, '/voice_nav_status', 10).publish(nav_msg)

    def _on_wakeup_timeout(self):
        if self._wakeup_state == WAKEUP_ACTIVE:
            self._wakeup_state = WAKEUP_WAITING
            self.get_logger().info("Wakeup timeout, back to waiting")

    def _reset_wakeup_timer(self):
        if self._wakeup_timer is not None:
            self._wakeup_timer.cancel()
        self._wakeup_timer = threading.Timer(WAKEUP_TIMEOUT, self._on_wakeup_timeout)
        self._wakeup_timer.daemon = True
        self._wakeup_timer.start()

    # ============ 配置回调 ============

    def _on_voice_config(self, msg):
        try:
            config = json.loads(msg.data)
            self.get_logger().info("Voice config received: %s" % str(list(config.keys())))
            if "personality" in config:
                self._llm_personality = config["personality"]
            if "language" in config:
                self._llm_language = config["language"]
            if "llm_api_key" in config and config["llm_api_key"]:
                self._llm_key = config["llm_api_key"]
                self._llm_enabled = bool(self._llm_key)
            if "llm_model" in config and config["llm_model"]:
                self._llm_model = config["llm_model"]
            if "cmd_duration" in config:
                self._cmd_dur = float(config["cmd_duration"])
            if "vx" in config:
                self._vx = float(config["vx"])
            if "wz" in config:
                self._wz = float(config["wz"])
            if "wakeup_enabled" in config:
                # 使用 _to_bool 安全转换，处理字符串 "false"/"0" 等情况
                old_enabled = self._wakeup_enabled
                self._wakeup_enabled = _to_bool(config["wakeup_enabled"])
                if not self._wakeup_enabled:
                    # 关闭唤醒词 → 立即进入活跃状态，用户可以直接说话
                    self._wakeup_state = WAKEUP_ACTIVE
                    # 取消唤醒超时定时器
                    if self._wakeup_timer is not None:
                        self._wakeup_timer.cancel()
                        self._wakeup_timer = None
                    self.get_logger().info("Wakeup DISABLED — direct conversation mode")
                elif not old_enabled and self._wakeup_enabled:
                    # 从关闭切换到开启 → 回到等待唤醒状态
                    self._wakeup_state = WAKEUP_WAITING
                    self.get_logger().info("Wakeup ENABLED — waiting for '%s'" % self._wakeup_word)
            if "wakeup_word" in config:
                self._wakeup_word = str(config["wakeup_word"])
            if "fixed_dialogues" in config:
                self._fixed_dialogues = config["fixed_dialogues"]
                self.get_logger().info("Fixed dialogues updated: %d entries" % len(self._fixed_dialogues))
            self._build_system_prompt()
            self.get_logger().info("Config: personality=%s, language=%s, llm=%s, wakeup=%s/%s" % (
                self._llm_personality, self._llm_language, self._llm_enabled, self._wakeup_enabled, self._wakeup_word))
            # 立即发布状态，让小程序知道唤醒词配置已生效
            self._publish_status()
        except Exception as e:
            self.get_logger().warn("Invalid voice config: %s" % e)

    def _build_system_prompt(self):
        now = datetime.now()
        time_str = now.strftime("%Y年%m月%d日 %H:%M")
        weekday_map = {0: "一", 1: "二", 2: "三", 3: "四", 4: "五", 5: "六", 6: "日"}
        weekday = weekday_map.get(now.weekday(), "")
        personalities = {
            "friendly": "你是一个友好活泼的智能小车助手，说话简短自然，喜欢用\"啦\"\"呢\"\"哟\"等语气词。例如：\"好的呢！\" \"没问题啦！\"",
            "professional": "你是一个专业严谨的智能小车助手，回答精确简洁，不用语气词。例如：\"收到。\" \"已完成。\"",
            "cute": "你是一个可爱俏皮的智能小车助手，喜欢用叠词和颜文字。例如：\"好哒～\" \"收到啦(≧▽≦)\"",
            "calm": "你是一个沉稳冷静的智能小车助手，回答有条不紊。例如：\"好的，已执行。\" \"明白，正在处理。\"",
        }
        languages = {"zh": "用中文回复。", "en": "Always reply in English.", "ja": "日本語で返答してください。"}
        personality_desc = personalities.get(self._llm_personality, personalities["friendly"])
        language_desc = languages.get(self._llm_language, languages["zh"])
        wp_desc = ""
        if self._waypoints:
            wp_names = [w.get("name", "?") for w in self._waypoints[:15]]
            wp_desc = "\n可用导航点位：" + "、".join(wp_names) + "\n用户说\"去XX\"时匹配点位名则返回navigate_to。"
        self._system_prompt = (
            personality_desc + " " + language_desc + "\n"
            "当前时间：" + time_str + "（星期" + weekday + "）\n"
            "你可以直接回答时间日期问题。" + wp_desc + "\n"
            "判断用户意图回复JSON：\n"
            "1. 运动 -> {\"action\":\"move\",\"vx\":0.3,\"wz\":0,\"desc\":\"好的\"}\n"
            "   vx:-0.4~0.4(前进+), wz:-0.6~0.6(左转+)\n"
            "2. 停车 -> {\"action\":\"stop\",\"desc\":\"好的，停车\"}\n"
            "3. 建图 -> {\"action\":\"slam\",\"desc\":\"开始建图\"}\n"
            "4. 导航 -> {\"action\":\"navigation\",\"desc\":\"开启导航\"}\n"
            "5. 跟随 -> {\"action\":\"follow\",\"desc\":\"跟随模式\"}\n"
            "6. 手势 -> {\"action\":\"gesture\",\"desc\":\"手势模式\"}\n"
            "7. 视觉 -> {\"action\":\"vision\",\"desc\":\"视觉识别\"}\n"
            "8. 切音色 -> {\"action\":\"voice\",\"voice\":\"zh_male_dayi_saturn_bigtts\",\"desc\":\"已切换\"}\n"
            "9. 闲聊 -> {\"action\":\"chat\",\"desc\":\"你的回答\"}\n"
            "10. 全停 -> {\"action\":\"stop_all\",\"desc\":\"已停止\"}\n"
            "11. 查状态 -> {\"action\":\"status\",\"desc\":\"当前状态\"}\n"
            "12. 导航到点位 -> {\"action\":\"navigate_to\",\"name\":\"点位名\",\"desc\":\"导航到XX\"}\n"
            "13. 查天气 -> {\"action\":\"weather\",\"city\":\"城市\",\"desc\":\"查询中\"}\n"
            "回复纯JSON。desc30字内，闲聊可加长。"
        )

    # ============ SenseVoice ============

    def _start_sensevoice(self):
        """sensevoice_ros2 由 launch 文件作为独立 ROS2 节点启动，此处无需再启动子进程。
        voice_control_node 通过订阅 /asr_text topic 获取识别结果。"""
        self.get_logger().info("Sensevoice launched by launch file, subscribing /asr_text topic")

    def _parse_line(self, line):
        """从 sensevoice 输出行中提取识别结果（备用，主要靠 /asr_text topic）"""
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

    def _on_asr_text(self, msg):
        """从 /asr_text topic 接收 sensevoice_ros2 的识别结果"""
        text = msg.data.strip()
        if not text or len(text) < 2:
            return
        # 去重：与 _on_speech 中的去重逻辑配合
        # sensevoice 可能同时通过 stdout 和 topic 输出，避免重复处理
        now = time.time()
        if text == self._last_text and now - self._last_time < 0.8:
            return
        self.get_logger().info("ASR topic: '%s'" % text)
        self._on_speech(text)

    # ============ 语音处理 ============

    def _on_speech(self, text):
        now = time.time()
        # 去重：5秒内，如果新文本和旧文本相似（包含关系），则丢弃
        if self._last_text and now - self._last_time < 5.0:
            if text == self._last_text:
                return
            # 模糊去重：新旧文本有包含关系，视为重复
            if text in self._last_text or self._last_text in text:
                self.get_logger().info("HEARD (dedup, similar to '%s'): '%s'" % (self._last_text, text))
                return

        # TTS 正在播放 → 丢弃 ASR 结果（mic_asr_node 已经在 TTS 期间停止发送，这里是双保险）
        if self._tts_active:
            self.get_logger().info("HEARD (dropped during TTS): '%s'" % text)
            return

        # TTS 刚结束不久 → 静音缓冲期，防止录入 TTS 回声
        if self._tts_done_time > 0 and (now - self._tts_done_time) < ASR_MUTE_AFTER_TTS:
            self.get_logger().info("HEARD (muted, TTS echo buffer): '%s'" % text)
            return

        # LLM 忙碌超时保护：先检查超时，再决定是否丢弃
        if self._llm_busy and (now - self._llm_busy_time) > LLM_TIMEOUT:
            self.get_logger().warn("LLM busy timeout (%.1fs), auto-recovering" % (now - self._llm_busy_time))
            self._llm_busy = False

        # LLM 忙碌 → 丢弃新的 ASR 结果（同一句话的多个片段不应该重复触发 LLM）
        if self._llm_busy:
            self.get_logger().info("HEARD (dropped, LLM busy): '%s'" % text)
            return

        self._last_text = text
        self._last_time = now
        self.get_logger().info("HEARD: '%s'" % text)
        # 不再回写 /asr_text — mic_asr_node 已经发布了，回写会导致小程序显示重复

        if self._wakeup_enabled:
            if self._wakeup_state == WAKEUP_WAITING:
                if self._wakeup_word in text:
                    self._wakeup_state = WAKEUP_ACTIVE
                    self._reset_wakeup_timer()
                    self.get_logger().info("Wakeup: '%s'" % self._wakeup_word)
                    self._beep(); self._say("我在")
                return
            else:
                self._reset_wakeup_timer()
        if self._user_active:
            self._handle_offline_skip_motion(text); return
        if self._llm_enabled and not self._llm_busy:
            self._query_llm(text); return
        self._handle_offline(text)

    def _beep(self):
        if self._beep_client.service_is_ready():
            req = SetBool.Request(); req.data = True; self._beep_client.call_async(req)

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
        action_map = {
            "stop": lambda: self._send_stop(),
            "slam": lambda: self._launch_mode("slam"),
            "navigation": lambda: self._launch_mode("navigation"),
            "follow": lambda: self._launch_mode("follow"),
            "gesture": lambda: self._launch_mode("gesture"),
            "vision": lambda: self._launch_mode("vision"),
            "navigate": lambda: self._navigate_to_waypoint("原点"),
        }
        fn = action_map.get(action)
        if fn: fn()

    def _dbg(self, msg):
        if self._debug: self.get_logger().info("[DBG] %s" % msg)

    def _say(self, text):
        self._tts_active = True
        # 取消之前的 TTS 兜底 Timer（如果有连续 _say 调用）
        if hasattr(self, '_tts_timer') and self._tts_timer is not None:
            self._tts_timer.cancel()
            self._tts_timer = None
        msg = String(); msg.data = text; self._tts_pub.publish(msg)
        # TTS 播放时长估算：中文约3-4字/秒
        # 保守估算TTS时长，宁可多等也不要让回声被识别成输入
        tts_dur = max(3.5, len(text) * 0.2 + 2.0)
        self._tts_timer = threading.Timer(tts_dur, self._tts_fallback_done)
        self._tts_timer.daemon = True
        self._tts_timer.start()

    def _on_tts_done(self, msg):
        """tts_player 播放完成后发布 /tts_done，精确知道播放结束时间"""
        if self._tts_active:
            # 取消兜底 Timer，用精确的 /tts_done 信号
            if hasattr(self, '_tts_timer') and self._tts_timer is not None:
                self._tts_timer.cancel()
                self._tts_timer = None
            self._tts_active = False
            self._tts_done_time = time.time()

    def _on_nav_status(self, msg):
        """监听导航状态（小程序发布），导航完成时取消 nav_active"""
        try:
            data = json.loads(msg.data)
            if data.get("done", False):
                self._set_nav_active(False)
                self.get_logger().info("Navigation completed, nav_active cleared")
        except Exception:
            pass


    def _tts_fallback_done(self):
        """Timer 兜底：如果 /tts_done 信号没到，强制结束 TTS 状态（不设 _tts_done_time，避免干扰静音缓冲）"""
        if self._tts_active:
            self._tts_active = False
            # 不设置 _tts_done_time — 让 ASR_MUTE_AFTER_TTS 缓冲期由 /tts_done 控制
            self.get_logger().warn("TTS fallback timer (no /tts_done signal)")

    def _tts_done(self):
        self._tts_active = False
        self._tts_done_time = time.time()

    def _fuzzy_match(self, text):
        for w in FUZZY_GREET:
            if w in text: return "你好"
        for w in FUZZY_SLAM:
            if w in text: return "建图"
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
            self._stop_sub_mode()
            vx, wz = 0.0, 0.0
        elif action in ("slam", "navigation", "follow", "gesture", "vision"):
            self._launch_mode(action); self._say(reply); return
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
        if mode in ('follow', 'gesture'):
            self._launch_sub_mode(mode)
        else:
            # 其他模式走 r3plus_manager
            client = self._start_clients.get(mode)
            if client is None: return
            if client.service_is_ready():
                req = Trigger.Request(); future = client.call_async(req)
                def on_done(fut):
                    try:
                        r = fut.result()
                        self.get_logger().info("Mode %s: %s" % (mode, r.message))
                    except Exception as e:
                        self.get_logger().warn("Mode %s error: %s" % (mode, e))
                future.add_done_callback(on_done)
            else:
                def retry():
                    if client.wait_for_service(timeout_sec=2.0):
                        req = Trigger.Request(); client.call_async(req)
                threading.Thread(target=retry, daemon=True).start()

    def _launch_sub_mode(self, mode):
        """直接启动跟随/手势子进程（无底盘驱动，与语音共存）"""
        # 先停掉已有的子模式
        self._stop_sub_mode()
        # 同时停掉可能由 r3plus_manager 启动的 follow/gesture（按钮启动的）
        # 确保不会有两个实例同时运行
        for other in ('follow', 'gesture'):
            if other != mode:
                stop_client = self._stop_clients.get(other)
                if stop_client and stop_client.service_is_ready():
                    self.get_logger().info('Stopping manager-launched %s via service' % other)
                    stop_client.call_async(Trigger.Request())
        # 确保 base（底盘驱动）在运行，nodriver 版需要 base 提供底盘驱动
        base_client = self._start_clients.get('base')
        if base_client:
            if base_client.service_is_ready():
                self.get_logger().info('Ensuring base driver is running for nodriver sub mode')
                base_client.call_async(Trigger.Request())
            else:
                # 等服务就绪后再试
                def _ensure_base():
                    if base_client.wait_for_service(timeout_sec=3.0):
                        self.get_logger().info('Base driver service ready, starting base')
                        base_client.call_async(Trigger.Request())
                threading.Thread(target=_ensure_base, daemon=True).start()

        launch_file = {
            'follow': 'person_follow_nodriver.launch.py',
            'gesture': 'gesture_control_nodriver.launch.py',
        }.get(mode)

        if not launch_file:
            self.get_logger().warn("Unknown sub mode: %s" % mode)
            return

        cmd = [
            'ros2', 'launch', 'yahboomcar_ctrl', launch_file,
        ]
        self.get_logger().info("Starting sub mode %s: %s" % (mode, ' '.join(cmd)))
        try:
            log_path = '/tmp/r3plus_sub_' + mode + '.log'
            log_f = open(log_path, 'w')
            self._sub_proc = subprocess.Popen(
                cmd,
                stdout=log_f,
                stderr=subprocess.STDOUT,
                preexec_fn=os.setsid if hasattr(os, 'setsid') else None,
            )
            self._sub_mode = mode
            self.get_logger().info("Sub mode %s started (PID %d)" % (mode, self._sub_proc.pid))
        except Exception as e:
            self.get_logger().error("Failed to start sub mode %s: %s" % (mode, e))

    def _stop_sub_mode(self):
        """停止当前运行的跟随/手势子进程 (gentle: 先 SIGTERM, 等 3 秒, 超时 SIGKILL)"""
        if self._sub_proc is not None:
            self.get_logger().info("Stopping sub mode: %s" % self._sub_mode)
            try:
                if hasattr(os, 'killpg'):
                    os.killpg(os.getpgid(self._sub_proc.pid), 15)  # SIGTERM
                    try:
                        self._sub_proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        self.get_logger().warn("Sub mode SIGTERM timeout, SIGKILL")
                        os.killpg(os.getpgid(self._sub_proc.pid), 9)  # SIGKILL
                else:
                    self._sub_proc.terminate()
                    try:
                        self._sub_proc.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        self._sub_proc.kill()
            except Exception as e:
                self.get_logger().warn("Error stopping sub mode: %s" % e)
            self._sub_proc = None
            self._sub_mode = None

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

    def _query_llm(self, text):
        self._llm_busy = True
        self._llm_busy_time = time.time()
        try:
            self.get_logger().info("LLM: '%s'" % text)
            if self._check_fixed_dialogue(text): return
            self._build_system_prompt()
            body = json.dumps({
                "model": self._llm_model,
                "messages": [
                    {"role": "system", "content": self._system_prompt},
                    {"role": "user", "content": text},
                ],
                "temperature": 0.3,
                "max_tokens": 500,
            }).encode("utf-8")
            req = urllib.request.Request(
                "https://ark.cn-beijing.volces.com/api/v3/chat/completions",
                data=body,
                headers={"Content-Type": "application/json", "Authorization": "Bearer %s" % self._llm_key})
            with urllib.request.urlopen(req, timeout=10) as resp:
                result = json.loads(resp.read().decode("utf-8"))
            reply = result["choices"][0]["message"]["content"].strip()
            self._dbg("LLM: %s" % reply)
            self._parse_llm_reply(reply)
        except Exception as e:
            self.get_logger().warn("LLM error: %s" % e)
            self._handle_offline(text)
        finally:
            self._llm_busy = False

    def _parse_llm_reply(self, reply):
        try:
            if "{" in reply:
                json_str = reply[reply.index("{"):reply.rindex("}") + 1]
                data = json.loads(json_str)
            else:
                data = {"action": "chat", "desc": reply}
        except json.JSONDecodeError:
            data = {"action": "chat", "desc": reply}
        action = data.get("action", "chat")
        desc = data.get("desc", "")
        if action == "move":
            if self._user_active:
                if desc: self._say(desc)
                return
            vx = max(-0.4, min(0.4, float(data.get("vx", 0))))
            wz = max(-0.6, min(0.6, float(data.get("wz", 0))))
            self._publish_cmd(vx, wz, self._cmd_dur)
        elif action == "stop": self._send_stop()
        elif action == "slam": self._launch_mode("slam")
        elif action == "navigation": self._launch_mode("navigation")
        elif action == "follow": self._launch_mode("follow")
        elif action == "gesture": self._launch_mode("gesture")
        elif action == "vision": self._launch_mode("vision")
        elif action == "stop_all": self._stop_all_modes()
        elif action == "status": self._query_status()
        elif action == "voice":
            voice = data.get("voice", "")
            if voice: self._switch_voice(voice)
            if not desc: desc = "音色已切换"
        elif action == "navigate_to":
            target = data.get("name", "") or desc.replace("导航到", "").replace("去", "").strip()
            self._navigate_to_waypoint(target); return
        elif action == "weather":
            city = data.get("city", "")
            if desc: self._say(desc)
            if city: threading.Thread(target=self._query_weather, args=(city,), daemon=True).start()
            return
        if desc: self._say(desc)

    def _query_weather(self, city):
        try:
            url = "https://wttr.in/%s?format=%%C+%%t+%%w+%%h&lang=zh" % urllib.request.quote(city)
            req = urllib.request.Request(url, headers={"User-Agent": "curl/7.68.0"})
            with urllib.request.urlopen(req, timeout=8) as resp:
                weather = resp.read().decode("utf-8").strip()
            self._say("%s天气：%s" % (city, weather))
        except Exception as e:
            self.get_logger().warn("Weather fail: %s" % e)
            self._say("天气查询失败")

    def _stop_all_modes(self):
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

    def _set_nav_active(self, active):
        """Set navigation active state. When active, voice motion commands are blocked."""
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
            self._nav_active = False
            self.get_logger().warn("Nav active watchdog timeout, auto-deactivating")

    def destroy_node(self):
        self._running = False
        self._stop_sub_mode()
        if self._sensevoice_proc is not None:
            try: self._sensevoice_proc.terminate()
            except: pass
        if self._wakeup_timer: self._wakeup_timer.cancel()
        if self._user_pause_timer: self._user_pause_timer.cancel()
        if self._tts_timer: self._tts_timer.cancel()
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
