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
  this._mapSubscribed = false;
  this._featureStatusSubscribed = false;
  this._amclPoseSubscribed = false;
  this._ttsTextSubscribed = false;
  this._asrTextSubscribed = false;
  this._planSubscribed = false;
  this._navStatusSubscribed = false;  // Nav2 导航状态订阅

  // 全局数据缓存 — 始终更新，各页面可从 globalData 读取最新值
  this._globalDataCache = {
    odom: null,
    battery: null,
    imu: null,
    map: null,
    feature_status: null,
    amcl_pose: null,
    tts_text: null,
    asr_text: null
  };

  // 分片消息重组缓冲区
  this._fragmentBuffer = {};
  this._advertisedTopics = {};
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

  // 清空分片缓冲区
  this._fragmentBuffer = {};


  this._setState(true);
  // 订阅基础话题
  this._subscribe('/odom', 'nav_msgs/msg/Odometry');
  this._subscribe('/battery', 'std_msgs/msg/Float32');
  this._subscribe('/imu', 'sensor_msgs/msg/Imu');

  // 预注册常用发布话题（连接后立即 advertise，避免首次 publish 报 NoneType）
  this._advertise('/cmd_vel', 'geometry_msgs/msg/Twist');
  this._advertise('/goal_pose', 'geometry_msgs/msg/PoseStamped');
  this._advertise('/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped');
  this._advertise('/voice_config', 'std_msgs/msg/String');
  this._advertise('/tts_config', 'std_msgs/msg/String');
  this._advertise('/user_control', 'std_msgs/msg/String');
  this._advertise('/waypoints', 'std_msgs/msg/String');
  this._advertise('/nav_status', 'std_msgs/msg/String');
  this._advertisedTopics['/cmd_vel'] = true;
  this._advertisedTopics['/goal_pose'] = true;
  this._advertisedTopics['/initialpose'] = true;
  this._advertisedTopics['/voice_config'] = true;
  this._advertisedTopics['/tts_config'] = true;
  this._advertisedTopics['/user_control'] = true;
  this._advertisedTopics['/waypoints'] = true;
  this._advertisedTopics['/nav_status'] = true;

  // 恢复地图订阅（带节流参数，避免大数据消息阻塞）
  if (this._mapSubscribed) {
    this._subscribeMapInternal();
  }
  // 恢复功能状态订阅
  if (this._featureStatusSubscribed) {
    this._subscribe('/feature_status', 'std_msgs/msg/String');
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
  // 恢复导航路径订阅
  if (this._planSubscribed) {
    this._subscribe('/plan', 'nav_msgs/msg/Path');
  }
  // 恢复导航状态订阅
  if (this._navStatusSubscribed) {
    this._subscribe('/navigate_to_pose/_action/status', 'action_msgs/msg/GoalStatusArray');
  }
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
  this._setState(false);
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
  this._subs[topic] = type;
  this._send({ op: 'subscribe', topic: topic, type: type });
};

/**
 * 订阅地图话题（内部方法，带节流参数）
 * OccupancyGrid 数据量大，限制更新频率为 500ms
 */
RosBridge.prototype._subscribeMapInternal = function() {
  this._subs['/map'] = 'nav_msgs/msg/OccupancyGrid';
  this._send({
    op: 'subscribe',
    topic: '/map',
    type: 'nav_msgs/msg/OccupancyGrid',
    throttle_rate: 500,    // 最快 500ms 更新一次
    queue_length: 1,       // 只保留最新一帧
    fragment_size: 1048576 // 1MB 分片大小，避免 /map 大消息被拆成多片导致丢片
  });
};

// ============ 取消订阅 ============

RosBridge.prototype._unsubscribe = function(topic) {
  delete this._subs[topic];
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
  '/cmd_vel': 'geometry_msgs/msg/Twist',
  '/goal_pose': 'geometry_msgs/msg/PoseStamped',
  '/initialpose': 'geometry_msgs/msg/PoseWithCovarianceStamped',
  '/user_control': 'std_msgs/msg/String',
  '/nav_status': 'std_msgs/msg/String'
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

var SERVICE_TIMEOUT = 15000; // 服务调用超时 15 秒（停止功能需要 kill 进程，给足时间）

RosBridge.prototype.callService = function(service, args, callback) {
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
    }, SERVICE_TIMEOUT);
    this._pending[id] = function(res) {
      clearTimeout(timer);
      try { callback(res); } catch(e) {}
    };
  }
  this._send({ op: 'call_service', service: service, args: args || {}, id: id });
};

// ============ 发送原始消息 ============

RosBridge.prototype._send = function(obj) {
  if (!this.connected || !this.ws) return;
  try {
    this.ws.send({
      data: JSON.stringify(obj),
      fail: function(err) {
        console.warn('[rosbridge] send fail:', err);
      }
    });
  } catch(e) {
    console.warn('[rosbridge] send error:', e);
  }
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
      console.log('[map] raw' +
        ' res=' + (mapInfo.resolution || '?') + ' dataLen=' + (msg.data ? msg.data.length : 0));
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
      // 更新全局缓存的 map 帧位置
      this._updateGlobalMapPose(data);
      break;

    case '/tts_text':
      data = {
        type: 'tts_text',
        data: msg.data || ''
      };
      this._globalDataCache.tts_text = data;
      break;

    case '/asr_text':
      data = {
        type: 'asr_text',
        data: msg.data || ''
      };
      this._globalDataCache.asr_text = data;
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
    }
  } catch(e) {}
};

// 四元数转 yaw 角
RosBridge.prototype._quatToYaw = function(x, y, z, w) {
  var siny_cosp = 2 * (w * z + x * y);
  var cosy_cosp = 1 - 2 * (y * y + z * z);
  return Math.atan2(siny_cosp, cosy_cosp);
};

// ============ 控制接口 ============

RosBridge.prototype.sendMotion = function(vx, steer, omega) {
  this.publish('/cmd_vel', 'geometry_msgs/msg/Twist', {
    linear: { x: vx, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: omega }
  });
};

RosBridge.prototype.emergencyStop = function() {
  this.sendMotion(0, 0, 0);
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
  // 发布一个空的 goal_pose 来取消当前导航
  // Nav2 也支持通过 action client cancel，但 rosbridge 不直接支持 action
  // 使用 Nav2 的 cancel 服务
  this.callService('/navigate_to_pose/_action/cancel_goal', {});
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
  // slam_toolbox/srv/SaveMap 的请求格式: { name: { data: "绝对路径（不含.yaml后缀）" } }
  this.callService('/slam_toolbox/save_map', { name: { data: fullPath } }, function(res) {
    if (callback) callback(res);
  });
};

/** 加载地图并启动导航 (通过 r3plus_manager 传入地图路径)
 *  🔧 修复：先停止当前导航再启动，防止第二次导航加载失败
 */
RosBridge.prototype.loadMap = function(mapName, callback) {
  var self = this;
  // 地图路径映射：mapName → 完整路径
  var mapPath = mapName;
  if (mapName.indexOf('/') === -1) {
    mapPath = '/home/sunrise/ros_car/maps/' + mapName + '.yaml';
  }

  // 🔧 先尝试停止当前导航（如果正在运行），防止重复启动冲突
  // 不等 stop 完成，直接发请求即可——r3plus_manager 内部会先清理再启动
  this.callService('/stop_navigation', {}, function() {
    // stop 请求发出后，立即启动导航（r3plus_manager 的 launch 方法会先 kill_stale_processes）
    self.callService('/r3plus/launch', { name: 'navigation:' + mapPath }, function(res) {
      if (callback) callback(res);
    });
  });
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
  this.callService(serviceName, {}, function(res) {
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
 * @param {Array} waypoints - 点位数组，每项 { name, x, y, yaw }
 */
RosBridge.prototype.publishWaypoints = function(waypoints) {
  this.publish('/waypoints', 'std_msgs/msg/String', {
    data: JSON.stringify(waypoints || [])
  });
};

module.exports = new RosBridge();
