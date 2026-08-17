/**
 * ROS2 通信管理器 (ES5)
 * 通过 rosbridge WebSocket 直连 ROS2 话题
 * 
 * 使用 SocketTask API（基础库 ≥ 1.7.0）代替全局回调，
 * 每个连接拥有独立的 onOpen/onClose/onError/onMessage，
 * 彻底解决旧连接回调干扰新连接的问题。
 * 
 * 订阅话题：
 *   /odom          - 里程计 (nav_msgs/Odometry)
 *   /battery       - 电池电压 (std_msgs/Float32)
 *   /imu           - IMU数据 (sensor_msgs/Imu)
 *   /map           - 栅格地图 (nav_msgs/OccupancyGrid)
 *   /feature_status - 功能状态 (std_msgs/String)
 *   /amcl_pose     - AMCL定位位姿 (geometry_msgs/PoseWithCovarianceStamped)
 *   /tts_text       - TTS文本回复 (std_msgs/String)
 *   /voice_config   - 语音控制配置 (std_msgs/String) [发布]
 *   /tts_config     - TTS配置 (std_msgs/String) [发布]
 * 
 * 发布话题：
 *   /cmd_vel       - 速度控制 (geometry_msgs/Twist)
 *   /goal_pose     - 导航目标 (geometry_msgs/PoseStamped)
 *   /voice_config  - 语音控制配置 (std_msgs/String)
 *   /tts_config    - TTS配置 (std_msgs/String)
 * 
 * 服务调用：
 *   /set_beep               - 蜂鸣器 (std_srvs/SetBool)
 *   /start_slam             - 启动建图 (std_srvs/Trigger)
 *   /stop_slam              - 停止建图 (std_srvs/Trigger)
 *   /slam_toolbox/save_map  - 保存地图 (slam_toolbox/srv/SaveMap)
 *   /start_navigation       - 启动导航 (std_srvs/Trigger)
 *   /start_follow           - 启动跟随 (std_srvs/Trigger)
 *   /stop_follow            - 停止跟随 (std_srvs/Trigger)
 *   /start_gesture          - 启动手势 (std_srvs/Trigger)
 *   /stop_gesture           - 停止手势 (std_srvs/Trigger)
 *   /start_voice            - 启动语音 (std_srvs/Trigger)
 *   /stop_voice             - 停止语音 (std_srvs/Trigger)
 *   /start_vision           - 启动视觉 (std_srvs/Trigger)
 *   /stop_vision            - 停止视觉 (std_srvs/Trigger)
 *   /r3plus/launch          - 远程启动节点 (r3plus_msgs/Launch)
 *   /r3plus/terminate       - 远程停止节点 (r3plus_msgs/Launch)
 *   /r3plus/status          - 查询节点状态 (r3plus_msgs/Status)
 *   /navigate_to_pose/_action/cancel_goal - 取消导航
 */

var ROSBRIDGE_URL = 'ws://192.168.3.183:9090';
var CONNECT_TIMEOUT = 8000;   // 连接超时 8 秒
var MAX_RECONNECT = 5;        // 最大重连次数

function RosBridge() {
  this.ws = null;             // SocketTask 对象
  this.connected = false;
  // 多监听器模式：按 ID 注册，避免页面间覆盖
  this._stateListeners = {};
  this._listeners = {};
  this._seq = 0;
  this._pending = {};
  this._subs = {};
  this._reconnectTimer = null;
  this._connectTimer = null;
  this._reconnectCount = 0;
  this._url = ROSBRIDGE_URL;
  this._connecting = false;
  this._manualDisconnect = false;
  this._connectId = 0;        // 连接唯一标识，用于过滤旧 SocketTask 回调
  this._followAcceptConnectId = 0; // 跟随状态只能来自显式启动后的当前连接
  this._mapSubscribed = false;
  this._featureStatusSubscribed = false;
  this._followStatusSubscribed = false;
  this._gestureStatusSubscribed = false;
  this._exhibitSubscribed = false;
  this._amclPoseSubscribed = false;
  this._mapPoseSubscribed = true;
  this._ttsTextSubscribed = false;
  this._asrTextSubscribed = false;
  this._asrStatusSubscribed = false;
  this._planSubscribed = false;
  this._navStatusSubscribed = false;  // Nav2 导航状态订阅
  this._guideStatusSubscribed = false;
  this._guideStatusOwners = {};
  this._musicSubscribed = false;
  this._llmStatusSubscribed = false;
  this._voiceRuntimeSubscribed = false;
  this._voiceRuntimeOwners = {};
  this._conversationSubscribed = false;
  this._conversationOwners = {};
  this._audioStatusSubscribed = false;
  this._audioStatusOwners = {};
  this._conversationEvents = [];
  this._conversationEventIds = {};
  this._sendRetryQueue = [];
  this._flushingSendQueue = false;

  // 全局数据缓存 — 始终更新，各页面可从 globalData 读取最新值
  this._globalDataCache = {
    odom: null,
    battery: null,
    imu: null,
    map: null,
    feature_status: null,
    follow_status: null,
    gesture_status: null,
    exhibit_status: null,
    exhibit_recognition: null,
    amcl_pose: null,
    map_pose: null,
    map_to_odom: null,
    tts_text: null,
    asr_text: null,
    asr_status: null,
    guide_status: null,
    guide_catalog_status: null,
    plan: null,
    music_status: null,
    music_library: null,
    music_command_result: null,
    llm_status: null,
    llm_response: null,
    voice_runtime_status: null,
    audio_status: null,
    conversation_event: null
  };

  // 分片消息重组缓冲区
  this._fragmentBuffer = {};
  this._advertisedTopics = {};
  this._socketSubscriptions = {};
}

/**
 * 添加连接状态监听器（多监听器模式，避免页面间覆盖）
 * @param {string} id - 监听器唯一标识（通常用页面名）
 * @param {function} cb - 回调函数，参数为 'ready' | 'disconnected'
 */
RosBridge.prototype.addStateListener = function(id, cb) {
  if (id && cb) {
    this._stateListeners[id] = cb;
    // 如果已连接，立即回调
    if (this.connected) {
      try { cb('ready'); } catch(e) {}
    }
  }
};

/**
 * 移除连接状态监听器
 * @param {string} id - 监听器唯一标识
 */
RosBridge.prototype.removeStateListener = function(id) {
  if (id) {
    delete this._stateListeners[id];
  }
};

/** 向后兼容：setOnStateChange 仍然可用，内部转为 addStateListener */
RosBridge.prototype.setOnStateChange = function(cb) {
  this.addStateListener('_legacy_state', cb);
};

/** 向后兼容：setOnDataReceived 作为 addListener 的快捷方式 */
RosBridge.prototype.setOnDataReceived = function(cb) {
  this.addListener('_legacy', cb);
};

/**
 * 添加数据监听器
 * @param {string} id - 监听器唯一标识（通常用页面名）
 * @param {function} cb - 回调函数
 */
RosBridge.prototype.addListener = function(id, cb) {
  if (id && cb) {
    this._listeners[id] = cb;
  }
};

/**
 * 移除数据监听器
 * @param {string} id - 监听器唯一标识
 */
RosBridge.prototype.removeListener = function(id) {
  if (id) {
    delete this._listeners[id];
  }
};

RosBridge.prototype.getCachedData = function(type) {
  return this._globalDataCache[type] || null;
};

RosBridge.prototype._cacheConversationEvent = function(event) {
  if (!event || typeof event.text !== 'string') return null;
  var safeText = event.text.trim();
  if (!safeText) return null;
  if (/^[\[{]/.test(safeText)) {
    try {
      var structured = JSON.parse(safeText);
      if (structured && typeof structured === 'object') return null;
    } catch(e) {}
  }
  if (/"(?:action|arguments|tool_calls?|vx|vy|wz|route|waypoints|command)"\s*:/.test(safeText)) {
    return null;
  }
  var normalized = {
    id: event.id || ('fallback_' + Date.now() + '_' + (++this._seq)),
    sessionId: event.sessionId || '',
    role: event.role === 'user' ? 'user' : 'assistant',
    type: event.type || (event.role === 'user' ? 'speech' : 'reply'),
    text: safeText,
    sources: event.sources || [],
    at: Number(event.at || Date.now())
  };
  if (!normalized.text) return null;
  if (this._conversationEventIds[normalized.id]) return null;

  // /asr_text and /tts_text are compatibility fallbacks for
  // /conversation/event. Suppress the duplicate when both arrive together.
  for (var i = this._conversationEvents.length - 1; i >= 0; i--) {
    var existing = this._conversationEvents[i];
    if (normalized.at - Number(existing.at || 0) > 5000) break;
    if (existing.role === normalized.role && existing.text === normalized.text) {
      return null;
    }
  }

  this._conversationEventIds[normalized.id] = true;
  this._conversationEvents.push(normalized);
  while (this._conversationEvents.length > 30) {
    var removed = this._conversationEvents.shift();
    if (removed) delete this._conversationEventIds[removed.id];
  }
  var cached = { type: 'conversation_event', event: normalized };
  this._globalDataCache.conversation_event = cached;
  return cached;
};

/**
 * 分发数据到所有监听器
 */
RosBridge.prototype._dispatchData = function(data) {
  var ids = Object.keys(this._listeners);
  for (var i = 0; i < ids.length; i++) {
    var cb = this._listeners[ids[i]];
    if (typeof cb === 'function') {
      try {
        cb(data);
      } catch(e) {
        console.warn('[rosbridge] listener error:', ids[i], e);
      }
    }
  }
};

RosBridge.prototype._setState = function(connected) {
  this.connected = connected;
  var state = connected ? 'ready' : 'disconnected';
  var ids = Object.keys(this._stateListeners);
  for (var i = 0; i < ids.length; i++) {
    var cb = this._stateListeners[ids[i]];
    if (typeof cb === 'function') {
      try {
        cb(state);
      } catch(e) {
        console.warn('[rosbridge] state listener error:', ids[i], e);
      }
    }
  }
};

// ============ 连接 ============

/**
 * 连接到 rosbridge WebSocket
 * 
 * 使用 SocketTask API：每个连接有独立的 onOpen/onClose/onError/onMessage。
 * 通过 _connectId 标识当前连接，旧连接的回调自动被忽略。
 */
RosBridge.prototype.connect = function(url) {
  var self = this;
  this._url = url || this._url;

  // 防止重复连接
  if (this._connecting) {
    return;
  }

  // 递增连接 ID，使旧 SocketTask 的回调失效
  this._connectId++;
  var myId = this._connectId;


  // 清理旧连接
  clearTimeout(this._connectTimer);
  clearTimeout(this._reconnectTimer);
  this._manualDisconnect = false;
  this.connected = false;
  this._connecting = true;

  // 关闭旧 SocketTask（如果有的话）
  if (this.ws) {
    try { this.ws.close(); } catch(e) {}
    this.ws = null;
  }

  // 延迟 300ms 确保旧 socket 完全关闭后再建立新连接
  this._connectTimer = setTimeout(function() {
    if (myId !== self._connectId) {
      // 在延迟期间又有新的 connect() 调用，放弃本次
      return;
    }
    self._doConnect(myId);
  }, 300);
};

/**
 * 实际建立 WebSocket 连接
 * @param {number} connectId - 本次连接的唯一标识
 */
RosBridge.prototype._doConnect = function(connectId) {
  var self = this;
  var myId = connectId;


  // 清空缓冲区
  this._fragmentBuffer = {};

  // 连接超时定时器
  this._connectTimer = setTimeout(function() {
    if (myId !== self._connectId) return; // 不是当前连接，忽略
    if (!self.connected && self._connecting) {
      console.warn('[rosbridge] connect timeout, id=' + myId);
      self._connecting = false;
      try {
        if (self.ws) self.ws.close();
      } catch(e) {}
      // _onClose 会处理重连
    }
  }, CONNECT_TIMEOUT);

  try {
    var task = wx.connectSocket({
      url: this._url,
      success: function() {
      },
      fail: function(err) {
        if (myId !== self._connectId) return; // 不是当前连接，忽略
        console.warn('[rosbridge] connectSocket fail, id=' + myId + ':', err);
        self._connecting = false;
        clearTimeout(self._connectTimer);
        self._setState(false);
        self._tryReconnect();
      }
    });

    // SocketTask API：在 task 对象上绑定回调，而非全局 wx.onSocketXxx
    // 这样每个连接有独立回调，旧连接的回调不会干扰新连接
    task.onOpen(function() {
      if (myId !== self._connectId) {
        return;
      }
      self._onOpen();
    });

    task.onMessage(function(res) {
      if (myId !== self._connectId) return; // 不是当前连接，忽略
      self._onMessage(res);
    });

    task.onClose(function(res) {
      if (myId !== self._connectId) {
        return;
      }
      self._onClose();
    });

    task.onError(function(res) {
      if (myId !== self._connectId) {
        return;
      }
      console.warn('[rosbridge] onError, id=' + myId + ':', res);
      self._onError();
    });

    this.ws = task;
  } catch(e) {
    if (myId !== this._connectId) return;
    console.warn('[rosbridge] connectSocket exception, id=' + myId + ':', e);
    this._connecting = false;
    clearTimeout(this._connectTimer);
    this._setState(false);
    this._tryReconnect();
  }
};

RosBridge.prototype._onOpen = function() {
  this._connecting = false;
  clearTimeout(this._connectTimer);
  this._reconnectCount = 0;

  // 重置已注册话题记录（重连后需要重新 advertise）
  this._advertisedTopics = {};
  this._socketSubscriptions = {};

  // 清空分片缓冲区
  this._fragmentBuffer = {};


  // Mark the socket writable while setup messages are sent. State listeners
  // are notified only after all advertisements and restored subscriptions exist.
  this.connected = true;
  // 订阅基础话题
  this._subscribe('/odom', 'nav_msgs/msg/Odometry');
  this._subscribe('/battery', 'std_msgs/msg/Float32');
  this._subscribe('/imu', 'sensor_msgs/msg/Imu');
  this._subscribe('/map_pose', 'geometry_msgs/msg/PoseStamped');
  this._subscribe('/map_to_odom', 'geometry_msgs/msg/TransformStamped');

  // 预注册常用发布话题（连接后立即 advertise，避免首次 publish 报 NoneType）
  this._advertise('/cmd_vel_manual', 'geometry_msgs/msg/Twist');
  this._advertise('/motion/emergency_stop', 'std_msgs/msg/Empty');
  this._advertise('/goal_pose', 'geometry_msgs/msg/PoseStamped');
  this._advertise('/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped');
  this._advertise('/voice_config', 'std_msgs/msg/String');
  this._advertise('/tts_config', 'std_msgs/msg/String');
  this._advertise('/user_control', 'std_msgs/msg/String');
  this._advertise('/waypoints', 'std_msgs/msg/String');
  this._advertise('/tour_routes', 'std_msgs/msg/String');
  this._advertise('/guide_configs', 'std_msgs/msg/String');
  this._advertise('/guide_context', 'std_msgs/msg/String');
  this._advertise('/guide/command', 'std_msgs/msg/String');
  this._advertise('/tts_stop', 'std_msgs/msg/Empty');
  this._advertise('/nav_status', 'std_msgs/msg/String');
  this._advertise('/music/command', 'std_msgs/msg/String');
  this._advertise('/llm/test', 'std_msgs/msg/String');
  this._advertise('/client_lifecycle', 'std_msgs/msg/String');
  this._advertise('/follow/command', 'std_msgs/msg/String');
  this._advertise('/follow/context', 'std_msgs/msg/String');
  this._advertise('/exhibit/command', 'std_msgs/msg/String');
  this._advertise('/exhibit/catalog', 'std_msgs/msg/String');
  this._advertisedTopics['/cmd_vel_manual'] = true;
  this._advertisedTopics['/motion/emergency_stop'] = true;
  this._advertisedTopics['/goal_pose'] = true;
  this._advertisedTopics['/initialpose'] = true;
  this._advertisedTopics['/voice_config'] = true;
  this._advertisedTopics['/tts_config'] = true;
  this._advertisedTopics['/user_control'] = true;
  this._advertisedTopics['/waypoints'] = true;
  this._advertisedTopics['/tour_routes'] = true;
  this._advertisedTopics['/guide_configs'] = true;
  this._advertisedTopics['/guide_context'] = true;
  this._advertisedTopics['/guide/command'] = true;
  this._advertisedTopics['/tts_stop'] = true;
  this._advertisedTopics['/nav_status'] = true;
  this._advertisedTopics['/music/command'] = true;
  this._advertisedTopics['/llm/test'] = true;
  this._advertisedTopics['/client_lifecycle'] = true;
  this._advertisedTopics['/follow/command'] = true;
  this._advertisedTopics['/follow/context'] = true;
  this._advertisedTopics['/exhibit/command'] = true;
  this._advertisedTopics['/exhibit/catalog'] = true;

  // 恢复地图订阅（带节流参数，避免大数据消息阻塞）
  if (this._mapSubscribed) {
    this._subscribeMapInternal();
  }
  // 恢复功能状态订阅
  if (this._featureStatusSubscribed) {
    this._subscribe('/feature_status', 'std_msgs/msg/String');
  }
  if (this._followStatusSubscribed) {
    this._subscribe('/follow/status', 'std_msgs/msg/String');
  }
  if (this._gestureStatusSubscribed) {
    this._subscribe('/gesture/status', 'std_msgs/msg/String');
  }
  if (this._exhibitSubscribed) {
    this._subscribe('/exhibit/status', 'std_msgs/msg/String');
    this._subscribe('/exhibit/recognition', 'std_msgs/msg/String');
  }
  // 恢复AMCL位姿订阅
  if (this._amclPoseSubscribed) {
    this._subscribe('/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped');
  }
  // 恢复TTS文本订阅
  if (this._ttsTextSubscribed) {
    this._subscribe('/tts_text', 'std_msgs/msg/String');
  }
  // 恢复ASR文本订阅
  if (this._asrTextSubscribed) {
    this._subscribe('/asr_text', 'std_msgs/msg/String');
  }
  if (this._asrStatusSubscribed) {
    this._subscribe('/asr_status', 'std_msgs/msg/String');
  }
  // 恢复导航路径订阅
  if (this._planSubscribed) {
    this._subscribe('/plan', 'nav_msgs/msg/Path');
  }
  // 恢复导航状态订阅
  if (this._navStatusSubscribed) {
    this._subscribe('/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray');
  }
  if (this._guideStatusSubscribed) {
    this._subscribe('/guide/status', 'std_msgs/msg/String');
  }
  this._subscribe('/guide/catalog_status', 'std_msgs/msg/String');
  if (this._musicSubscribed) {
    this._subscribe('/music/status', 'std_msgs/msg/String');
    this._subscribe('/music/library', 'std_msgs/msg/String');
    this._subscribe('/music/command_result', 'std_msgs/msg/String');
  }
  if (this._llmStatusSubscribed) {
    this._subscribe('/llm_status', 'std_msgs/msg/String');
    this._subscribe('/llm_response', 'std_msgs/msg/String');
  }
  if (this._voiceRuntimeSubscribed) {
    this._subscribe('/voice/runtime_status', 'std_msgs/msg/String');
  }
  if (this._conversationSubscribed) {
    this._subscribe('/conversation/event', 'std_msgs/msg/String');
  }
  if (this._audioStatusSubscribed) {
    this._subscribe('/audio/status', 'std_msgs/msg/String');
  }
  this._flushSendRetryQueue();
  this._setState(true);
};

/**
 * 处理 WebSocket 消息
 * 支持 rosbridge 分片消息（fragment）重组
 *
 * rosbridge 分片协议：
 *   所有分片的 op 都是 "fragment"，格式为：
 *   {"op":"fragment", "id":"xxx", "data":"...", "num":0, "total":N}
 *   重组方法：将所有分片的 data 字段按 num 顺序拼接，得到原始消息的 JSON 字符串
 */
RosBridge.prototype._onMessage = function(res) {
  var rawData = res.data;

  if (typeof rawData !== 'string') return;

  // 快速预检：是否可能是 fragment 消息
  if (rawData.indexOf('"fragment"') === -1 && rawData.indexOf('"fragment"') === -1) {
    // 不是 fragment，直接解析
    this._parseMessage(rawData);
    return;
  }

  // 尝试解析为 fragment
  try {
    var msg = JSON.parse(rawData);
      if (msg.op === 'fragment' && msg.id) {
        // 清理超过5秒未完成的旧分片，防止丢片导致永久卡住
        var now = Date.now();
        var staleIds = [];
        for (var fid in this._fragmentBuffer) {
          if (now - this._fragmentBuffer[fid].time > 5000) {
            staleIds.push(fid);
          }
        }
        for (var si = 0; si < staleIds.length; si++) {
          console.warn('[rosbridge] fragment timeout, discarding:', staleIds[si]);
          delete this._fragmentBuffer[staleIds[si]];
        }

        // 分片消息
      if (!this._fragmentBuffer[msg.id]) {
        this._fragmentBuffer[msg.id] = { parts: {}, total: msg.total || 0, time: Date.now() };
      }
      var buffer = this._fragmentBuffer[msg.id];
      buffer.parts[msg.num] = msg.data;

      // 检查是否所有分片都已收到
      var receivedCount = Object.keys(buffer.parts).length;
      if (buffer.total > 0 && receivedCount >= buffer.total) {
        // 按 num 顺序拼接所有分片的 data
        var fullData = '';
        for (var i = 0; i < buffer.total; i++) {
          if (buffer.parts[i] !== undefined) {
            fullData += buffer.parts[i];
          } else {
            console.warn('[rosbridge] missing fragment part:', msg.id, 'num=', i);
            delete this._fragmentBuffer[msg.id];
            return;
          }
        }
        delete this._fragmentBuffer[msg.id];
        // 拼接完成，解析原始消息
        this._parseMessage(fullData);
      }
      return;
    }
  } catch(e) {
    // 不是有效 JSON，忽略
  }

  // 不是 fragment，直接解析
  this._parseMessage(rawData);
};

/**
 * 解析完整的 rosbridge 消息
 */
RosBridge.prototype._parseMessage = function(rawData) {
  try {
    var msg = JSON.parse(rawData);
    if (msg.op === 'publish' && msg.topic && msg.msg) {
      this._handleTopic(msg.topic, msg.msg);
    }
    if (msg.id && this._pending[msg.id]) {
      this._pending[msg.id](msg);
      delete this._pending[msg.id];
    }
  } catch(e) {
    console.warn('[rosbridge] message parse error, length:', rawData.length, e);
  }
};

RosBridge.prototype._onClose = function() {
  this._connecting = false;
  this.connected = false;
  // Follow commands/status are session-scoped. Never present or resume the
  // previous target after a transport reconnect; wait for an explicit start.
  this._globalDataCache.follow_status = null;
  this._followAcceptConnectId = 0;
  this.clearMapPose();
  clearTimeout(this._connectTimer);

  // 主动断开，不触发重连
  if (this._manualDisconnect) {
    this._setState(false);
    return;
  }

  // 意外断开，触发重连（不再检查 hasListeners，因为页面切页时可能短暂无 listener）

  this._setState(false);
  this._tryReconnect();
};

RosBridge.prototype._onError = function() {
  // _onError 通常伴随 _onClose，只清除标记
  this._connecting = false;
  clearTimeout(this._connectTimer);
};

RosBridge.prototype.disconnect = function() {
  this._connecting = false;
  this._reconnectCount = MAX_RECONNECT; // 阻止重连
  this._manualDisconnect = true;
  clearTimeout(this._connectTimer);
  clearTimeout(this._reconnectTimer);

  // 关闭 SocketTask
  if (this.ws) {
    try { this.ws.close(); } catch(e) {}
    this.ws = null;
  }

  this.connected = false;
  this.clearMapPose();
  this._setState(false);
};

RosBridge.prototype.resumeConnection = function() {
  if (this.connected || this._connecting) return true;
  if (this._manualDisconnect || !this._url) return false;
  this._reconnectCount = 0;
  clearTimeout(this._reconnectTimer);
  this.connect(this._url);
  return true;
};

RosBridge.prototype._tryReconnect = function() {
  var self = this;
  if (this._reconnectCount >= MAX_RECONNECT) {
    return;
  }
  this._reconnectCount++;
  clearTimeout(this._reconnectTimer);
  this._reconnectTimer = setTimeout(function() {
    self.connect();
  }, 3000);
};

// ============ 订阅话题 ============

RosBridge.prototype._subscribe = function(topic, type) {
  if (this._socketSubscriptions[topic] === type) return;
  this._subs[topic] = type;
  this._socketSubscriptions[topic] = type;
  // These topics are only rendered in the mini-program. Forwarding every
  // sensor sample through rosbridge starves TTS and remote control on the
  // RDK board, while UI-level updates need only a modest refresh rate.
  var displayThrottle = {
    '/imu': 250,
    '/odom': 100,
    '/map_pose': 100,
    '/map_to_odom': 250,
    '/amcl_pose': 200,
    '/plan': 300,
    '/navigate_to_pose/_action/status': 250
  };
  var request = { op: 'subscribe', topic: topic, type: type };
  if (displayThrottle[topic]) {
    request.throttle_rate = displayThrottle[topic];
    request.queue_length = 1;
  }
  this._send(request);
};

/**
 * 订阅地图话题（内部方法，带节流参数）
 * OccupancyGrid 数据量大，限制更新频率为 500ms
 */
RosBridge.prototype._subscribeMapInternal = function() {
  if (this._socketSubscriptions['/map'] === 'nav_msgs/msg/OccupancyGrid') return;
  this._subs['/map'] = 'nav_msgs/msg/OccupancyGrid';
  this._socketSubscriptions['/map'] = 'nav_msgs/msg/OccupancyGrid';
  this._send({
    op: 'subscribe',
    topic: '/map',
    type: 'nav_msgs/msg/OccupancyGrid',
    throttle_rate: 500,    // 最快 500ms 更新一次
    queue_length: 1,       // 只保留最新一帧
    fragment_size: 1048576, // 1MB 分片大小，避免 /map 大消息被拆成多片导致丢片
    qos: {
      reliability: 'reliable',
      durability: 'transient_local',
      history: 'keep_last',
      depth: 1
    }
  });
};

// ============ 取消订阅 ============

RosBridge.prototype._unsubscribe = function(topic) {
  delete this._subs[topic];
  if (!this._socketSubscriptions[topic]) return;
  delete this._socketSubscriptions[topic];
  this._send({ op: 'unsubscribe', topic: topic });
};

// ============ 话题注册（advertise）============

/**
 * 在 rosbridge 中注册发布话题
 * 首次 publish 到未注册的话题时，rosbridge 需要知道消息类型
 * @param {string} topic - 话题名
 * @param {string} type - 消息类型 (如 'geometry_msgs/msg/Twist')
 */
RosBridge.prototype._advertise = function(topic, type) {
  this._send({ op: 'advertise', topic: topic, type: type });
};

/** 常用话题的消息类型映射 */
var TOPIC_TYPES = {
  '/cmd_vel_manual': 'geometry_msgs/msg/Twist',
  '/motion/emergency_stop': 'std_msgs/msg/Empty',
  '/goal_pose': 'geometry_msgs/msg/PoseStamped',
  '/initialpose': 'geometry_msgs/msg/PoseWithCovarianceStamped',
  '/user_control': 'std_msgs/msg/String',
  '/nav_status': 'std_msgs/msg/String',
  '/tour_routes': 'std_msgs/msg/String',
  '/guide_configs': 'std_msgs/msg/String',
  '/guide_context': 'std_msgs/msg/String',
  '/guide/command': 'std_msgs/msg/String',
  '/client_lifecycle': 'std_msgs/msg/String',
  '/tts_stop': 'std_msgs/msg/Empty'
};

// ============ 发布话题 ============

RosBridge.prototype.publish = function(topic, type, msg) {
  // 追踪已 advertise 的话题，避免重复
  if (!this._advertisedTopics) {
    this._advertisedTopics = {};
  }

  var resolvedType = type || TOPIC_TYPES[topic];

  // 首次发布：先 advertise 注册话题类型，再 publish
  // 必须分两步：rosbridge 的 publish op 不支持 type 字段自动注册
  if (!this._advertisedTopics[topic] && resolvedType) {
    this._advertise(topic, resolvedType);
    this._advertisedTopics[topic] = true;
  }

  this._send({ op: 'publish', topic: topic, msg: msg });
};

// ============ 调用服务 ============

var SERVICE_TIMEOUT = 25000; // Must exceed the rosbridge service timeout during mode switches.

RosBridge.prototype.callService = function(service, args, callback, timeoutMs) {
  var id = 'call_' + (++this._seq);
  var self = this;

  if (callback) {
    // 设置超时：如果服务不存在或无响应，超时后自动清理并回调
    var timer = setTimeout(function() {
      if (self._pending[id]) {
        delete self._pending[id];
        // 超时视为静默失败，回调传入 null
        try { callback(null); } catch(e) {}
      }
    }, timeoutMs || SERVICE_TIMEOUT);
    this._pending[id] = function(res) {
      clearTimeout(timer);
      try { callback(res); } catch(e) {}
    };
  }
  this._send({ op: 'call_service', service: service, args: args || {}, id: id });
};

// ============ 发送原始消息 ============

RosBridge.prototype._send = function(obj) {
  if (!this.connected || !this.ws) {
    this._queueCriticalSend(obj);
    return false;
  }
  var self = this;
  try {
    this.ws.send({
      data: JSON.stringify(obj),
      fail: function(err) {
        console.warn('[rosbridge] send fail:', err);
        self._queueCriticalSend(obj);
      }
    });
    return true;
  } catch(e) {
    console.warn('[rosbridge] send error:', e);
    this._queueCriticalSend(obj);
    return false;
  }
};

RosBridge.prototype._isCriticalSend = function(obj) {
  if (!obj || obj.op !== 'publish') return false;
  return obj.topic === '/voice_config' || obj.topic === '/tts_config' ||
    obj.topic === '/guide_context' || obj.topic === '/waypoints' ||
    obj.topic === '/tour_routes' || obj.topic === '/guide_configs' ||
    obj.topic === '/client_lifecycle';
};

RosBridge.prototype._queueCriticalSend = function(obj) {
  if (!this._isCriticalSend(obj)) return;
  var key = obj.topic || '';
  for (var i = this._sendRetryQueue.length - 1; i >= 0; i--) {
    if (this._sendRetryQueue[i].topic === key) {
      this._sendRetryQueue.splice(i, 1);
    }
  }
  this._sendRetryQueue.push(obj);
  if (this._sendRetryQueue.length > 20) {
    this._sendRetryQueue = this._sendRetryQueue.slice(-20);
  }
};

RosBridge.prototype._flushSendRetryQueue = function() {
  if (this._flushingSendQueue || !this.connected || !this.ws ||
      this._sendRetryQueue.length === 0) return;
  this._flushingSendQueue = true;
  var pending = this._sendRetryQueue.slice();
  this._sendRetryQueue = [];
  for (var i = 0; i < pending.length; i++) {
    this._send(pending[i]);
  }
  this._flushingSendQueue = false;
};

// ============ 处理订阅数据 ============

RosBridge.prototype._handleTopic = function(topic, msg) {
  var data;
  switch (topic) {
    case '/odom':
      var p = msg.pose && msg.pose.pose || {};
      var t = msg.twist && msg.twist.twist || {};
      var q = p.orientation || {};
      // 四元数转欧拉角(yaw)
      var yaw = this._quatToYaw(q.x || 0, q.y || 0, q.z || 0, q.w || 1);
      data = {
        type: 'odom',
        x: p.position && p.position.x || 0,
        y: p.position && p.position.y || 0,
        yaw: yaw,
        vx: t.linear && t.linear.x || 0,
        omega: t.angular && t.angular.z || 0
      };
      // 更新全局缓存
      this._updateGlobalCarState(data);
      break;

    case '/battery':
      data = {
        type: 'battery',
        voltage: msg.data || 0,
        percent: Math.max(0, Math.min(100, ((msg.data || 0) - 10.5) / (12.6 - 10.5) * 100))
      };
      this._updateGlobalBattery(data);
      break;

    case '/imu':
      var q2 = msg.orientation || {};
      data = {
        type: 'imu',
        yaw: this._quatToYaw(q2.x || 0, q2.y || 0, q2.z || 0, q2.w || 1),
        gx: msg.angular_velocity && msg.angular_velocity.x || 0,
        gy: msg.angular_velocity && msg.angular_velocity.y || 0,
        gz: msg.angular_velocity && msg.angular_velocity.z || 0
      };
      break;

    case '/map':
      // rosbridge 传输的 OccupancyGrid.data 是 base64 编码字符串
      // 传给 mapRenderer 处理解码
      var mapInfo = msg.info || {};
      data = {
        type: 'map',
        header: msg.header || {},
        info: mapInfo,
        data: msg.data || []
      };
      this._globalDataCache.map = data;
      break;

    case '/feature_status':
      data = {
        type: 'feature_status',
        data: msg.data || ''
      };
      this._globalDataCache.feature_status = data;
      break;

    case '/follow/status':
      // A reconnect starts a new transport generation. Ignore transient-local
      // status from the old visual session until the user starts follow again.
      if (this._followAcceptConnectId !== this._connectId) {
        data = null;
        break;
      }
      try {
        var followStatus = JSON.parse(msg.data || '{}');
        data = { type: 'follow_status', status: followStatus };
        this._globalDataCache.follow_status = data;
      } catch (followError) {
        data = null;
      }
      break;

    case '/gesture/status':
      try {
        var gestureStatus = JSON.parse(msg.data || '{}');
        data = { type: 'gesture_status', status: gestureStatus };
        this._globalDataCache.gesture_status = data;
      } catch (gestureError) {
        data = null;
      }
      break;

    case '/exhibit/status':
      try {
        var exhibitStatus = JSON.parse(msg.data || '{}');
        data = { type: 'exhibit_status', status: exhibitStatus };
        this._globalDataCache.exhibit_status = data;
      } catch (exhibitStatusError) { data = null; }
      break;

    case '/exhibit/recognition':
      try {
        var exhibitRecognition = JSON.parse(msg.data || '{}');
        data = { type: 'exhibit_recognition', result: exhibitRecognition };
        this._globalDataCache.exhibit_recognition = data;
      } catch (exhibitRecognitionError) { data = null; }
      break;

    case '/amcl_pose':
      // AMCL 定位位姿 — map 帧下的精确位置，用于航点保存和导航
      var ap = msg.pose && msg.pose.pose || {};
      var aq = ap.orientation || {};
      var ayaw = this._quatToYaw(aq.x || 0, aq.y || 0, aq.z || 0, aq.w || 1);
      data = {
        type: 'amcl_pose',
        x: ap.position && ap.position.x || 0,
        y: ap.position && ap.position.y || 0,
        yaw: ayaw
      };
      this._globalDataCache.amcl_pose = data;
      break;

    case '/map_pose':
      var mp = msg.pose || {};
      var mq = mp.orientation || {};
      data = {
        type: 'map_pose',
        x: mp.position && mp.position.x || 0,
        y: mp.position && mp.position.y || 0,
        yaw: this._quatToYaw(mq.x || 0, mq.y || 0, mq.z || 0, mq.w || 1),
        receivedAt: Date.now()
      };
      this._globalDataCache.map_pose = data;
      this._updateGlobalMapPose(data);
      break;

    case '/map_to_odom':
      var mt = msg.transform || {};
      var mtr = mt.translation || {};
      var mqr = mt.rotation || {};
      data = {
        type: 'map_to_odom',
        x: mtr.x || 0,
        y: mtr.y || 0,
        yaw: this._quatToYaw(mqr.x || 0, mqr.y || 0, mqr.z || 0, mqr.w || 1),
        receivedAt: Date.now()
      };
      this._globalDataCache.map_to_odom = data;
      this._updateGlobalMapToOdom(data);
      break;

    case '/tts_text':
      data = {
        type: 'tts_text',
        data: msg.data || ''
      };
      this._globalDataCache.tts_text = data;
      var fallbackTtsEvent = this._cacheConversationEvent({
        role: 'assistant', type: 'reply', text: msg.data || '', at: Date.now()
      });
      if (fallbackTtsEvent) this._dispatchData(fallbackTtsEvent);
      break;

    case '/asr_text':
      data = {
        type: 'asr_text',
        data: msg.data || ''
      };
      this._globalDataCache.asr_text = data;
      var fallbackAsrEvent = this._cacheConversationEvent({
        role: 'user', type: 'speech', text: msg.data || '', at: Date.now()
      });
      if (fallbackAsrEvent) this._dispatchData(fallbackAsrEvent);
      break;

    case '/asr_status':
      try {
        var asrStatus = JSON.parse(msg.data || '{}');
        data = { type: 'asr_status', status: asrStatus };
        this._globalDataCache.asr_status = data;
      } catch (asrError) {
        data = null;
      }
      break;

    case '/guide/status':
      try {
        var guideStatus = JSON.parse(msg.data || '{}');
        guideStatus.receivedAt = Date.now();
        data = { type: 'guide_status', status: guideStatus };
        this._globalDataCache.guide_status = data;
      } catch (e) {
        data = null;
      }
      break;

    case '/guide/catalog_status':
      try {
        var guideCatalogStatus = JSON.parse(msg.data || '{}');
        data = { type: 'guide_catalog_status', status: guideCatalogStatus };
        this._globalDataCache.guide_catalog_status = data;
      } catch (catalogError) {
        data = null;
      }
      break;

    case '/music/status':
      try {
        var musicStatus = JSON.parse(msg.data || '{}');
        data = { type: 'music_status', status: musicStatus };
        this._globalDataCache.music_status = data;
      } catch (e4) {
        data = null;
      }
      break;

    case '/music/library':
      try {
        var musicLibrary = JSON.parse(msg.data || '{}');
        data = { type: 'music_library', library: musicLibrary };
        this._globalDataCache.music_library = data;
      } catch (e5) {
        data = null;
      }
      break;

    case '/music/command_result':
      try {
        var musicCommandResult = JSON.parse(msg.data || '{}');
        data = { type: 'music_command_result', result: musicCommandResult };
        this._globalDataCache.music_command_result = data;
      } catch (e7) {
        data = null;
      }
      break;

    case '/llm_status':
      try {
        var llmStatus = JSON.parse(msg.data || '{}');
        data = { type: 'llm_status', status: llmStatus };
        this._globalDataCache.llm_status = data;
      } catch (e6) {
        data = null;
      }
      break;

    case '/llm_response':
      try {
        var llmResponse = JSON.parse(msg.data || '{}');
        data = { type: 'llm_response', response: llmResponse };
        this._globalDataCache.llm_response = data;
      } catch (e7) {
        data = null;
      }
      break;

    case '/voice/runtime_status':
      try {
        var voiceRuntimeStatus = JSON.parse(msg.data || '{}');
        data = { type: 'voice_runtime_status', status: voiceRuntimeStatus };
        this._globalDataCache.voice_runtime_status = data;
      } catch (e8) {
        data = null;
      }
      break;

    case '/audio/status':
      try {
        var audioStatus = JSON.parse(msg.data || '{}');
        data = { type: 'audio_status', status: audioStatus };
        this._globalDataCache.audio_status = data;
      } catch (audioError) {
        data = null;
      }
      break;

    case '/conversation/event':
      try {
        var conversationEvent = JSON.parse(msg.data || '{}');
        data = this._cacheConversationEvent(conversationEvent);
      } catch (conversationError) {
        data = null;
      }
      break;

    case '/plan':
      // Nav2 全局规划路径 — 提取所有路径点的 x,y 坐标
      var planPoses = msg.poses || [];
      var poses = [];
      for (var pi = 0; pi < planPoses.length; pi++) {
        var pp = planPoses[pi].pose || planPoses[pi];
        poses.push({
          x: pp.position && pp.position.x || 0,
          y: pp.position && pp.position.y || 0
        });
      }
      data = {
        type: 'plan',
        poses: poses
      };
      this._globalDataCache.plan = data;
      break;

    case '/navigate_to_pose/_action/status':
      // Nav2 导航 action 状态 — 检测导航完成/失败，自动恢复语音控制
      // status_list 包含所有历史 goal 状态，只检查最后一个（最新的）goal
      var statusList = msg.status_list || [];
      var navDone = false;
      if (statusList.length > 0) {
        var lastStatus = statusList[statusList.length - 1].status;
        // STATUS_SUCCEEDED=4, STATUS_ABORTED=5, STATUS_CANCELED=6
        if (lastStatus === 4 || lastStatus === 5 || lastStatus === 6) {
          navDone = true;
        }
      }
      if (navDone) {
        data = { type: 'nav_status', done: true };
      } else {
        data = { type: 'nav_status', done: false };
      }
      break;

    default:
      break;
  }

  if (data) {
    this._dispatchData(data);
  }
};

/**
 * 更新 globalData 中的车辆状态（始终更新，确保切页后数据不丢失）
 */
RosBridge.prototype._updateGlobalCarState = function(data) {
  try {
    var app = getApp();
    if (app && app.globalData && app.globalData.carState) {
      app.globalData.carState.x = data.x;
      app.globalData.carState.y = data.y;
      app.globalData.carState.yaw = data.yaw;
      app.globalData.carState.speed = Math.abs(data.vx);
    }
  } catch(e) {}
};

/**
 * 更新 globalData 中的电池状态
 */
RosBridge.prototype._updateGlobalBattery = function(data) {
  try {
    var app = getApp();
    if (app && app.globalData && app.globalData.carState) {
      app.globalData.carState.battery = data.percent;
      app.globalData.carState.voltage = data.voltage;
    }
  } catch(e) {}
};

/**
 * 更新 globalData 中的 AMCL map 帧位姿
 */
RosBridge.prototype._updateGlobalMapPose = function(data) {
  try {
    var app = getApp();
    if (app && app.globalData && app.globalData.carState) {
      app.globalData.carState.mapX = data.x;
      app.globalData.carState.mapY = data.y;
      app.globalData.carState.mapYaw = data.yaw;
      app.globalData.carState.mapPoseAt = data.receivedAt || Date.now();
    }
  } catch(e) {}
};

RosBridge.prototype._updateGlobalMapToOdom = function(data) {
  try {
    var app = getApp();
    if (app && app.globalData && app.globalData.carState) {
      app.globalData.carState.mapToOdom = {
        x: data.x, y: data.y, yaw: data.yaw,
        receivedAt: data.receivedAt || Date.now()
      };
    }
  } catch(e) {}
};

RosBridge.prototype.clearMapPose = function() {
  this._globalDataCache.map_pose = null;
  this._globalDataCache.map_to_odom = null;
  try {
    var app = getApp();
    if (app && app.globalData && app.globalData.carState) {
      app.globalData.carState.mapX = null;
      app.globalData.carState.mapY = null;
      app.globalData.carState.mapYaw = null;
      app.globalData.carState.mapPoseAt = 0;
      app.globalData.carState.mapToOdom = null;
    }
  } catch(e) {}
};

RosBridge.prototype.hasFreshMapPose = function(maxAgeMs) {
  try {
    var cs = getApp().globalData.carState || {};
    return cs.mapX != null && cs.mapY != null && cs.mapYaw != null &&
      Date.now() - Number(cs.mapPoseAt || 0) <= (maxAgeMs || 2000);
  } catch(e) {
    return false;
  }
};

// 四元数转 yaw 角
RosBridge.prototype._quatToYaw = function(x, y, z, w) {
  var siny_cosp = 2 * (w * z + x * y);
  var cosy_cosp = 1 - 2 * (y * y + z * z);
  return Math.atan2(siny_cosp, cosy_cosp);
};

// ============ 控制接口 ============

RosBridge.prototype.sendMotion = function(vx, steer, omega) {
  this.publish('/cmd_vel_manual', 'geometry_msgs/msg/Twist', {
    linear: { x: vx, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: omega }
  });
};

RosBridge.prototype.emergencyStop = function() {
  this.sendMotion(0, 0, 0);
  this.publish('/motion/emergency_stop', 'std_msgs/msg/Empty', {});
};

RosBridge.prototype.stopTTS = function() {
  this.publish('/tts_stop', 'std_msgs/msg/Empty', {});
};

RosBridge.prototype.clearVoiceChatCache = function() {
  this._globalDataCache.asr_text = null;
  this._globalDataCache.asr_status = null;
  this._globalDataCache.tts_text = null;
  this._globalDataCache.conversation_event = null;
  this._conversationEvents = [];
  this._conversationEventIds = {};
};

RosBridge.prototype.clearVoiceRuntimeCache = function() {
  this._globalDataCache.voice_runtime_status = null;
};

RosBridge.prototype.getConversationEvents = function() {
  return this._conversationEvents.slice();
};

RosBridge.prototype.clearNavigationCache = function() {
  this._globalDataCache.guide_status = null;
  this._globalDataCache.plan = null;
};

RosBridge.prototype.stopAllRobotFunctions = function(callback) {
  // Stop autonomous following and brake before the aggregate shutdown service.
  // Follow commands are deliberately not queued across reconnects.
  this.sendFollowCommand('stop');
  this.emergencyStop();
  this.sendGuideCommand('stop');
  this.sendMusicCommand('stop');
  this.stopTTS();
  this.callService('/stop_all', {}, function(res) {
    if (callback) callback(res);
  });
};

/** 通知机器人端用户正在遥控（暂停语音控制的运动指令，避免 /cmd_vel 冲突） */
RosBridge.prototype.sendUserActive = function() {
  this.publish('/user_control', 'std_msgs/msg/String', { data: 'active' });
};

/** 通知机器人端用户已停止遥控（恢复语音控制的运动指令） */
RosBridge.prototype.sendUserIdle = function() {
  this.publish('/user_control', 'std_msgs/msg/String', { data: 'idle' });
};

RosBridge.prototype.sendBeep = function() {
  this.callService('/set_beep', { data: true });
};

RosBridge.prototype.queryStatus = function() {
  // rosbridge 自动推送订阅数据，无需主动查询
};

/** 取消导航目标 */
RosBridge.prototype.cancelNavigation = function() {
  this.sendGuideCommand('stop');
  // 发布一个空的 goal_pose 来取消当前导航
  // Nav2 也支持通过 action client cancel，但 rosbridge 不直接支持 action
  // 使用 Nav2 的 cancel 服务
  this.callService('/navigate_to_pose/_action/cancel_goal', {});
};

RosBridge.prototype.subscribeGuideStatus = function(ownerId) {
  this._guideStatusOwners[ownerId || '_legacy'] = true;
  this._guideStatusSubscribed = true;
  if (this.connected) {
    this._subscribe('/guide/status', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeGuideStatus = function(ownerId) {
  delete this._guideStatusOwners[ownerId || '_legacy'];
  for (var key in this._guideStatusOwners) {
    if (this._guideStatusOwners.hasOwnProperty(key)) return;
  }
  this._guideStatusSubscribed = false;
  if (this.connected) this._unsubscribe('/guide/status');
};

/** 订阅 Nav2 导航 action 状态（检测导航完成/失败，自动恢复语音控制） */
RosBridge.prototype.subscribeNavStatus = function() {
  this._navStatusSubscribed = true;
  if (this.connected) {
    this._subscribe('/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray');
  }
};

/** 取消订阅导航状态 */
RosBridge.prototype.unsubscribeNavStatus = function() {
  this._navStatusSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/navigate_to_pose/_action/status');
  }
};

// ============ 地图接口 ============

/** 订阅地图话题 */
RosBridge.prototype.subscribeMap = function() {
  this._mapSubscribed = true;
  if (this.connected) {
    this._subscribeMapInternal();
  }
};

/**
 * Recreate the ROS subscription after map_server is online. The rosbridge
 * version on the robot chooses QoS when it creates the subscription, so a
 * subscription created before map_server exists remains volatile.
 */
RosBridge.prototype.refreshMapSubscription = function() {
  var self = this;
  this._mapSubscribed = true;
  if (!this.connected) return;
  this._unsubscribe('/map');
  setTimeout(function() {
    if (self.connected && self._mapSubscribed) self._subscribeMapInternal();
  }, 250);
};

/** 取消订阅地图话题 */
RosBridge.prototype.unsubscribeMap = function() {
  this._mapSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/map');
  }
};

/** 发送导航目标 (frame_id 必须为 'map'，Nav2 在 map 帧下规划)
 *  同时发布 nav_status active，通知 voice_control 导航正在进行 */
RosBridge.prototype.sendGoalPose = function(x, y, yaw) {
  this.publish('/goal_pose', 'geometry_msgs/msg/PoseStamped', {
    header: { frame_id: 'map', stamp: { sec: 0, nanosec: 0 } },
    pose: {
      position: { x: x, y: y, z: 0 },
      orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
    }
  });
  // 通知 voice_control 导航开始，阻止语音运动指令干扰 Nav2
  this.publish('/nav_status', 'std_msgs/msg/String', { data: '{"active": true}' });
};

/** 发送初始位姿给 AMCL（导航启动时定位小车在地图中的位置） */
RosBridge.prototype.sendInitialPose = function(x, y, yaw) {
  this.publish('/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped', {
    header: { frame_id: 'map', stamp: { sec: 0, nanosec: 0 } },
    pose: {
      pose: {
        position: { x: x, y: y, z: 0 },
        orientation: { x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) }
      },
      // AMCL 默认协方差（x, y, yaw 方向的不确定性）
      covariance: [0.25, 0, 0, 0, 0, 0,
                    0, 0.25, 0, 0, 0, 0,
                    0, 0, 0, 0, 0, 0,
                    0, 0, 0, 0, 0, 0,
                    0, 0, 0, 0, 0, 0,
                    0, 0, 0, 0, 0, 0.06853892326654721]
    }
  });
};

// ============ SLAM/建图接口 ============

/** 启动 SLAM 建图 */
RosBridge.prototype.startSlam = function(callback) {
  this.callService('/start_slam', {}, function(res) {
    if (callback) callback(res);
  });
};

/** 停止 SLAM 建图 */
RosBridge.prototype.stopSlam = function(callback) {
  this.callService('/stop_slam', {}, function(res) {
    if (callback) callback(res);
  });
};

/** 保存地图 (SLAM 建图时使用 slam_toolbox 的保存服务) */
RosBridge.prototype.saveMap = function(mapName, callback) {
  // 🔧 传绝对路径给 slam_toolbox，确保地图保存到 maps 目录
  // mapName 格式为 "map_时间戳"，拼接为绝对路径
  var fullPath = mapName;
  if (mapName.indexOf('/') === -1) {
    fullPath = '/home/sunrise/ros_car/maps/' + mapName;
  }
  // map_saver waits only two seconds while SLAM publishes /map every five
  // seconds. Retry across a full publish interval and return service values,
  // not rosbridge's transport-level result flag.
  var self = this;
  var attempt = 0;
  var maxAttempts = 3;
  var trySave = function() {
    attempt++;
    self.callService('/slam_toolbox/save_map', { name: { data: fullPath } }, function(response) {
      var values = response && response.values ? response.values : response;
      var transportOk = !response || response.result !== false;
      var saved = transportOk && values && (values.result === 0 || values.result === true);
      if (saved) {
        // A new map is valid for pose-graph localization only when both the
        // occupancy grid and serialized SLAM graph are present.
        self.serializeMapGraph(fullPath, function(graphResult) {
          var graphSaved = graphResult &&
            (graphResult.result === 0 || graphResult.result === true);
          if (graphSaved) {
            if (callback) callback(values);
            return;
          }
          self.discardRemoteMap(mapName, function() {
            if (callback) callback({ result: 255, message: 'Pose graph save failed' });
          });
        });
        return;
      }
      if (attempt >= maxAttempts) {
        if (callback) callback(values || null);
        return;
      }
      setTimeout(trySave, 700);
    }, 45000);
  };
  trySave();
};

/** Save the SLAM pose graph alongside a newly saved occupancy grid. */
RosBridge.prototype.serializeMapGraph = function(mapName, callback) {
  var fullPath = mapName;
  if (mapName.indexOf('/') === -1) {
    fullPath = '/home/sunrise/ros_car/maps/' + mapName;
  }
  this.callService('/slam_toolbox/serialize_map', { filename: fullPath }, function(response) {
    var values = response && response.values ? response.values : response;
    var saved = !!values && (values.result === 0 || values.result === true);
    if (callback) callback(saved ? values : (values || null));
  }, 45000);
};

/** 加载地图并启动导航。先停止旧导航，确保切换地图时不会复用旧进程。 */
RosBridge.prototype.loadMap = function(mapName, options, callback) {
  var self = this;
  if (typeof options === 'function') {
    callback = options;
    options = {};
  }
  options = options || {};
  // 地图路径映射：mapName → 完整路径
  var mapPath = mapName;
  if (mapName.indexOf('/') === -1) {
    mapPath = '/home/sunrise/ros_car/maps/' + mapName + '.yaml';
  }

  var anchor = options.localizationPose || options.initialPose || null;
  var launchTarget = mapPath;
  if (anchor && isFinite(Number(anchor.x)) && isFinite(Number(anchor.y)) &&
      isFinite(Number(anchor.yaw))) {
    launchTarget += '|' + Number(anchor.x).toFixed(6) + '|' +
      Number(anchor.y).toFixed(6) + '|' + Number(anchor.yaw).toFixed(6);
  }

  var launchNavigation = function() {
    self.callService('/r3plus/launch', { name: 'navigation:' + launchTarget }, function(res) {
      var values = res && res.values ? res.values : res;
      var message = values && values.message ? values.message :
        (res && res.message ? res.message : '');
      var success = null;

      if (values && typeof values.success === 'boolean') {
        success = values.success;
      } else if (values && (values.success === 'true' || values.success === 'false')) {
        // Some rosbridge deployments serialize service booleans as strings.
        success = values.success === 'true';
      } else if (values && (values.result === true || values.result === 0)) {
        // 兼容旧版服务返回结构。
        success = true;
      } else if (values && values.result === false) {
        success = false;
      }
      if (res && (res.result === false || res.result === 'false')) success = false;

      if (callback) {
        callback({
          success: success,
          pending: success === null,
          message: message
        });
      }
    });
  };
  this.callService('/stop_navigation', {}, launchNavigation);
};

// ============ 功能接口 ============

/** 订阅功能状态 */
RosBridge.prototype.subscribeFeatureStatus = function() {
  this._featureStatusSubscribed = true;
  if (this.connected) {
    this._subscribe('/feature_status', 'std_msgs/msg/String');
  }
};

/** 取消订阅功能状态 */
RosBridge.prototype.unsubscribeFeatureStatus = function() {
  this._featureStatusSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/feature_status');
  }
};

/** 订阅 AMCL 定位位姿 (map 帧下精确位置) */
RosBridge.prototype.subscribeAmclPose = function() {
  this._amclPoseSubscribed = true;
  if (this.connected) {
    this._subscribe('/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped');
  }
};

/** 取消订阅 AMCL 位姿 */
RosBridge.prototype.unsubscribeAmclPose = function() {
  this._amclPoseSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/amcl_pose');
  }
};

/** 订阅 Nav2 全局规划路径 */
RosBridge.prototype.subscribePlan = function() {
  this._planSubscribed = true;
  if (this.connected) {
    this._subscribe('/plan', 'nav_msgs/msg/Path');
  }
};

/** 取消订阅规划路径 */
RosBridge.prototype.unsubscribePlan = function() {
  this._planSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/plan');
  }
};

/** 订阅 TTS 文本回复 (用于语音对话面板) */
RosBridge.prototype.subscribeTtsText = function() {
  this._ttsTextSubscribed = true;
  if (this.connected) {
    this._subscribe('/tts_text', 'std_msgs/msg/String');
  }
};

/** 取消订阅 TTS 文本 */
RosBridge.prototype.unsubscribeTtsText = function() {
  this._ttsTextSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/tts_text');
  }
};

/** 订阅 ASR 识别结果 (用于语音对话面板显示用户语音) */
RosBridge.prototype.subscribeAsrText = function() {
  this._asrTextSubscribed = true;
  if (this.connected) {
    this._subscribe('/asr_text', 'std_msgs/msg/String');
  }
};

/** 取消订阅 ASR 文本 */
RosBridge.prototype.unsubscribeAsrText = function() {
  this._asrTextSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/asr_text');
  }
};

/** 启动指定功能 */
RosBridge.prototype.startFeature = function(featureName, callback) {
  var serviceName = '/start_' + featureName;
  var self = this;
  this.callService(serviceName, {}, function(res) {
    // rosbridge service replies are normally wrapped in `values`; callers
    // already support both shapes, but follow's transport gate used only the
    // legacy unwrapped form and then discarded every real status update.
    var values = res && (res.values || res);
    if (featureName === 'follow' && values && values.success === true) {
      // Retained follow status from a previous transport generation must not
      // revive an old target. Accept statuses only after this explicit start.
      self._followAcceptConnectId = self._connectId;
      self._globalDataCache.follow_status = null;
    }
    if (callback) callback(res);
  });
};

/** 停止指定功能 */
RosBridge.prototype.stopFeature = function(featureName, callback) {
  var serviceName = '/stop_' + featureName;
  this.callService(serviceName, {}, function(res) {
    if (callback) callback(res);
  });
};

// ============ 远程节点管理接口（配合小车端 r3plus_manager） ============

/**
 * 远程启动节点
 * @param {string} name - 节点名称：slam, navigation, follow, gesture, voice, vision, base
 * @param {function} callback - 回调
 */
RosBridge.prototype.launchNode = function(name, callback) {
  // 使用自定义服务类型 r3plus_interfaces/srv/Launch
  // 如果小车端未安装该接口，rosbridge 会忽略 type 字段，仍然发送请求
  this.callService('/r3plus/launch', { name: name }, function(res) {
    if (callback) callback(res);
  });
};

/**
 * 远程停止节点
 * @param {string} name - 节点名称
 * @param {function} callback - 回调
 */
RosBridge.prototype.terminateNode = function(name, callback) {
  this.callService('/r3plus/terminate', { name: name }, function(res) {
    if (callback) callback(res);
  });
};

/**
 * 查询节点状态
 * @param {function} callback - 回调，返回各节点运行状态
 */
RosBridge.prototype.queryNodeStatus = function(callback) {
  this.callService('/r3plus/status', {}, function(res) {
    if (callback) callback(res);
  });
};

// ============ 语音配置接口 ============

/**
 * 发布用户控制信号到 /user_control 话题
 * 当用户在遥控页面操作时发布 "active"，松开时发布 "idle"
 * voice_control_node 订阅此话题，收到 "active" 时暂停运动指令
 * @param {string} state - "active" | "idle"
 */
RosBridge.prototype.publishUserControl = function(state) {
  this.publish('/user_control', 'std_msgs/msg/String', {
    data: state
  });
};

RosBridge.prototype.subscribeFollowStatus = function() {
  this._followStatusSubscribed = true;
  if (this.connected) this._subscribe('/follow/status', 'std_msgs/msg/String');
};

RosBridge.prototype.unsubscribeFollowStatus = function() {
  this._followStatusSubscribed = false;
  if (this.connected) this._unsubscribe('/follow/status');
};

RosBridge.prototype.subscribeGestureStatus = function() {
  this._gestureStatusSubscribed = true;
  if (this.connected) this._subscribe('/gesture/status', 'std_msgs/msg/String');
};

RosBridge.prototype.unsubscribeGestureStatus = function() {
  this._gestureStatusSubscribed = false;
  if (this.connected) this._unsubscribe('/gesture/status');
};

RosBridge.prototype.subscribeExhibitVision = function() {
  this._exhibitSubscribed = true;
  if (this.connected) {
    this._subscribe('/exhibit/status', 'std_msgs/msg/String');
    this._subscribe('/exhibit/recognition', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeExhibitVision = function() {
  this._exhibitSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/exhibit/status');
    this._unsubscribe('/exhibit/recognition');
  }
};

RosBridge.prototype.publishExhibitCatalog = function(catalog) {
  var payload = Array.isArray(catalog) ? { ocrItems: catalog } : (catalog || {});
  this.publish('/exhibit/catalog', 'std_msgs/msg/String', {
    data: JSON.stringify({
      ocrItems: payload.ocrItems || payload.items || []
    })
  });
};

RosBridge.prototype.requestExhibitRecognition = function(requestId) {
  requestId = requestId || ('exhibit_' + Date.now());
  this.publish('/exhibit/command', 'std_msgs/msg/String', {
    data: JSON.stringify({ action: 'recognize_ocr', requestId: requestId })
  });
  return requestId;
};

RosBridge.prototype.sendFollowCommand = function(command) {
  this.publish('/follow/command', 'std_msgs/msg/String', {
    data: JSON.stringify({ command: command, at: Date.now() })
  });
};

RosBridge.prototype.publishFollowContext = function(context) {
  this.publish('/follow/context', 'std_msgs/msg/String', {
    data: JSON.stringify(context || {})
  });
};

RosBridge.prototype.listRemoteMaps = function(callback) {
  this.launchNode('maps:list', function(res) {
    var values = res && res.values ? res.values : res;
    var success = values && typeof values.success === 'boolean' ? values.success : false;
    var message = values && values.message ? values.message : '';
    var items = [];
    if (success) {
      try {
        var payload = JSON.parse(message || '{}');
        items = Array.isArray(payload.items) ? payload.items : [];
      } catch (e) {
        success = false;
        message = 'Remote map list format is invalid';
      }
    }
    if (callback) callback({ success: success, items: items, message: message });
  });
};

RosBridge.prototype.deleteRemoteMap = function(mapName, callback) {
  this.launchNode('maps:delete:' + String(mapName || ''), function(res) {
    var values = res && res.values ? res.values : res;
    var success = values && typeof values.success === 'boolean' ? values.success : false;
    var message = values && values.message ? values.message : '';
    if (callback) callback({ success: success, message: message });
  });
};

RosBridge.prototype.discardRemoteMap = function(mapName, callback) {
  this.launchNode('maps:discard:' + String(mapName || ''), function(res) {
    var values = res && res.values ? res.values : res;
    var success = values && typeof values.success === 'boolean' ? values.success : false;
    var message = values && values.message ? values.message : '';
    if (callback) callback({ success: success, message: message });
  });
};

RosBridge.prototype.publishClientLifecycle = function(
    state, leaseSeconds, sessionId) {
  this.publish('/client_lifecycle', 'std_msgs/msg/String', {
    data: JSON.stringify({
      state: state || 'foreground',
      leaseSeconds: Number(leaseSeconds || 0),
      sessionId: String(sessionId || ''),
      at: Date.now()
    })
  });
};

/**
 * 发布语音控制配置到 /voice_config 话题
 * @param {object} config - 配置对象，支持字段：
 *   personality: string (friendly/professional/cute/calm)
 *   language: string (zh/en/ja)
 *   llm_api_key: string
 *   llm_model: string
 *   cmd_duration: number (秒)
 *   sensitivity: string (low/medium/high)
 */
RosBridge.prototype.publishVoiceConfig = function(config) {
  this.publish('/voice_config', 'std_msgs/msg/String', {
    data: JSON.stringify(config)
  });
};

/**
 * 发布 TTS 配置到 /tts_config 话题
 * @param {object} config - 配置对象，支持字段：
 *   speaker: string (音色ID或中文别名)
 *   speed: number (-5 ~ +5)
 *   volume: number (-5 ~ +5)
 *   api_key: string (TTS API密钥)
 */
RosBridge.prototype.publishTTSConfig = function(config) {
  this.publish('/tts_config', 'std_msgs/msg/String', {
    data: JSON.stringify(config)
  });
};

/**
 * 发布点位列表到 /waypoints 话题
 * voice_control_node 订阅此话题，支持语音导航到自定义点位
 * @param {Array} waypoints - 点位数组，每项 { id, name, mapName, x, y, yaw, explainText }
 */
RosBridge.prototype.publishWaypoints = function(waypoints) {
  this.publish('/waypoints', 'std_msgs/msg/String', {
    data: JSON.stringify(waypoints || [])
  });
};

RosBridge.prototype.subscribeAsrStatus = function() {
  this._asrStatusSubscribed = true;
  if (this.connected) {
    this._subscribe('/asr_status', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeAsrStatus = function() {
  this._asrStatusSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/asr_status');
  }
};

RosBridge.prototype.ensureBase = function(callback) {
  this.callService('/ensure_base', {}, function(res) {
    if (callback) callback(res);
  });
};

RosBridge.prototype.subscribeMusic = function() {
  this._musicSubscribed = true;
  if (this.connected) {
    this._subscribe('/music/status', 'std_msgs/msg/String');
    this._subscribe('/music/library', 'std_msgs/msg/String');
    this._subscribe('/music/command_result', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeMusic = function() {
  this._musicSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/music/status');
    this._unsubscribe('/music/library');
    this._unsubscribe('/music/command_result');
  }
};

RosBridge.prototype.subscribeLlmStatus = function() {
  this._llmStatusSubscribed = true;
  if (this.connected) {
    this._subscribe('/llm_status', 'std_msgs/msg/String');
    this._subscribe('/llm_response', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeLlmStatus = function() {
  this._llmStatusSubscribed = false;
  if (this.connected) {
    this._unsubscribe('/llm_status');
    this._unsubscribe('/llm_response');
  }
};

RosBridge.prototype.subscribeVoiceRuntimeStatus = function(ownerId) {
  this._voiceRuntimeOwners[ownerId || '_default'] = true;
  this._voiceRuntimeSubscribed = true;
  if (this.connected) {
    this._subscribe('/voice/runtime_status', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeVoiceRuntimeStatus = function(ownerId) {
  delete this._voiceRuntimeOwners[ownerId || '_default'];
  this._voiceRuntimeSubscribed =
    Object.keys(this._voiceRuntimeOwners).length > 0;
  if (this._voiceRuntimeSubscribed) return;
  if (this.connected) {
    this._unsubscribe('/voice/runtime_status');
  }
};

RosBridge.prototype.subscribeConversation = function(ownerId) {
  this._conversationOwners[ownerId || '_default'] = true;
  this._conversationSubscribed = true;
  if (this.connected) {
    this._subscribe('/conversation/event', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeConversation = function(ownerId) {
  delete this._conversationOwners[ownerId || '_default'];
  this._conversationSubscribed =
    Object.keys(this._conversationOwners).length > 0;
  if (!this._conversationSubscribed && this.connected) {
    this._unsubscribe('/conversation/event');
  }
};

RosBridge.prototype.subscribeAudioStatus = function(ownerId) {
  this._audioStatusOwners[ownerId || '_default'] = true;
  this._audioStatusSubscribed = true;
  if (this.connected) {
    this._subscribe('/audio/status', 'std_msgs/msg/String');
  }
};

RosBridge.prototype.unsubscribeAudioStatus = function(ownerId) {
  delete this._audioStatusOwners[ownerId || '_default'];
  this._audioStatusSubscribed =
    Object.keys(this._audioStatusOwners).length > 0;
  if (!this._audioStatusSubscribed && this.connected) {
    this._unsubscribe('/audio/status');
  }
};

RosBridge.prototype.sendMusicCommand = function(action, extra) {
  var payload = extra || {};
  payload.action = action;
  payload.requestId = payload.requestId || ('music_' + Date.now());
  this.publish('/music/command', 'std_msgs/msg/String', {
    data: JSON.stringify(payload)
  });
  return payload.requestId;
};

RosBridge.prototype.requestLlmTest = function(type) {
  this.publish('/llm/test', 'std_msgs/msg/String', {
    data: JSON.stringify({
      requestId: 'llm_test_' + Date.now(),
      type: type === 'model' ? 'model' : 'search'
    })
  });
};

RosBridge.prototype.publishTourRoutes = function(routes) {
  this.publish('/tour_routes', 'std_msgs/msg/String', {
    data: JSON.stringify(routes || [])
  });
};

RosBridge.prototype.publishGuideConfigs = function(configs) {
  this.publish('/guide_configs', 'std_msgs/msg/String', {
    data: JSON.stringify(configs || {})
  });
};

RosBridge.prototype.publishGuideContext = function(context) {
  this.publish('/guide_context', 'std_msgs/msg/String', {
    data: JSON.stringify(context || {})
  });
};

RosBridge.prototype.sendGuideCommand = function(action, payload) {
  var command = payload || {};
  command.action = action;
  if (!command.requestId) {
    command.requestId = 'wx_' + Date.now() + '_' + Math.floor(Math.random() * 10000);
  }
  this.publish('/guide/command', 'std_msgs/msg/String', {
    data: JSON.stringify(command)
  });
  return command.requestId;
};

module.exports = new RosBridge();
