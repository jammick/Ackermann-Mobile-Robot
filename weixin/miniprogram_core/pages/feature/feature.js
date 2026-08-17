// pages/feature/feature.js
var ros = require('../../utils/rosbridge');
var storage = require('../../utils/storage');
var voiceRuntime = require('../../utils/voiceRuntime');
var musicApi = require('../../utils/musicApi');

var LISTENER_ID = 'feature';

// 快捷功能（不含语音，语音在主面板）
var QUICK_FEATURES = [
  { key: 'follow',  icon: '🚶', name: '人体跟随', service: 'follow', tip: '站在摄像头前，小车会自动跟随' },
  { key: 'gesture', icon: '🤚', name: '手势控制', service: 'gesture', tip: '在摄像头前比出手势即可控制' },
  { key: 'vision',  icon: '📷', name: '展牌识别', service: 'vision', tip: '读取展牌编号并播报对应讲解' }
];

// 手势控制说明
var GESTURE_GUIDE = [
  { gesture: '👌', name: 'OK', action: '激活/唤醒' },
  { gesture: '👍', name: '竖大拇指', action: '前进' },
  { gesture: '✌️', name: '比耶', action: '后退' },
  { gesture: '👎左', name: '拇指向左', action: '左转' },
  { gesture: '👎右', name: '拇指向右', action: '右转' },
  { gesture: '✋', name: '张开手掌', action: '停止' }
];

// TTS 音色映射表
var VOICE_MAP = {
  'Vivi': 'zh_female_vv_uranus_bigtts',
  '大壹': 'zh_male_dayi_saturn_bigtts',
  '儒雅逸辰': 'zh_male_ruyayichen_saturn_bigtts',
  '咪仔': 'zh_female_mizai_saturn_bigtts',
  '鸡汤女': 'zh_female_jitangnv_saturn_bigtts',
  '魅力女友': 'zh_female_meilinvyou_saturn_bigtts',
  '流畅女声': 'zh_female_santongyongns_saturn_bigtts'
};

var VOICE_NAMES = ['Vivi', '大壹', '儒雅逸辰', '咪仔', '鸡汤女', '魅力女友', '流畅女声'];

// 预设固定对话
var PRESET_DIALOGUES = [
  { trigger: '讲个笑话', response: '为什么程序员喜欢暗色模式？因为光吸引bug！', action: '' },
  { trigger: '你叫什么', response: '我是展厅导览机器人，你的专属助手！', action: '' },
  { trigger: '停车', response: '好的，已停车', action: 'stop' }
];

Page({
  data: {
    connected: false,
    // 快捷功能
    quickFeatures: [],
    // 语音状态
    voiceActive: false,
    voiceDesiredEnabled: false,
    voiceState: '',    // 'wakeup' / 'active' / ''
    voiceLoading: false,
    chatRecords: [],
    // 弹窗
    showGestureGuide: false,
    gestureGuide: GESTURE_GUIDE,
    activeTip: '',     // 当前启动功能的提示
    followStatus: {
      state: 'stopped', reason: '未启动', description: '跟随未启动',
      bindingProgress: 0, bindingRequired: 15, distance: 0,
      candidateCount: 0, matchConfidence: 0, depthState: 'unknown',
      clearance: 0, selectedArc: '', canResume: false
    },
    followVisible: false,
    gestureStatus: { state: 'stopped' },
    visionStatus: { state: 'stopped', message: '未运行' },
    visionResult: null,
    exhibitCatalog: [],
    ocrExhibitCatalog: [],
    showExhibitEdit: false,
    exhibitEditDraft: null,
    showOcrExhibitEdit: false,
    ocrExhibitDraft: null,
    // 在线/离线模式
    onlineMode: false, // 是否有 LLM API Key（在线模式）
    onlineTTS: false,  // 是否有 TTS API Key（在线语音合成）
    // 设置 Tab
    settingsTab: 'guide',
    mapOptions: [],
    selectedGuideMapIndex: 0,
    selectedGuideMapName: '',
    selectedGuideMapLabel: '暂无地图',
    guideConfig: { narrationEnabled: true, advanceMode: 'voice_confirm', autoAdvance: false, advanceDelay: 1, defaultRouteId: '' },
    defaultRouteOptions: [{ id: '', name: '未设置' }],
    selectedDefaultRouteIndex: 0,
    selectedDefaultRouteLabel: '未设置',
    canSelectDefaultRoute: false,
    advanceModeOptions: [
      { value: 'auto', label: '自动推进' },
      { value: 'voice_confirm', label: '语音确认' },
      { value: 'manual', label: '手动推进' }
    ],
    guideStats: { routes: 0, points: 0, explained: 0 },
    guideStatus: { state: 'idle', label: '未运行', waypointName: '', displayIndex: 0, total: 0 },
    guideVisible: false,
    musicServiceReady: false,
    musicServiceLoading: false,
    musicTracks: [],
    musicStatus: {
      state: 'stopped', trackId: '', name: '', position: 0, duration: 0,
      volume: 70, mode: 'list_loop', reason: ''
    },
    musicStateLabel: '未运行',
    musicUploading: false,
    musicUploadProgress: 0,
    musicUploadCurrent: 0,
    musicUploadTotal: 0,
    musicUploadSucceeded: 0,
    musicUploadFailed: 0,
    musicStorageText: '0 MB / 1024 MB',
    musicModes: [
      { value: 'list_loop', label: '列表循环' },
      { value: 'single_loop', label: '单曲循环' },
      { value: 'shuffle', label: '随机播放' }
    ],
    showMusicRename: false,
    renameMusicId: '',
    renameMusicName: '',
    llmStatus: { state: 'idle', message: '' },
    asrStatus: { state: 'listening', message: '' },
    voiceRuntimeStatus: { state: 'idle', remainingSeconds: 0, message: '', errorCode: '', configReady: false },
    voiceRuntimeLabel: '未运行',
    voiceRuntimeClass: 'idle',
    audioStatus: { mode: 'unavailable', message: '' },
    audioModeLabel: '音频链路未就绪',
    llmTesting: false,
    // 语音交互配置
    voiceConfig: {
      personality: 'friendly',
      language: 'zh',
      llmApiKey: '',
      llmModel: 'doubao-seed-evolving',
      webSearchEnabled: true,
      cmdDuration: 2.0,
      vx: 0.3,
      wz: 0.5,
      wakeupEnabled: true,
      wakeupWord: '你好小车',
      wakeupAliases: ''
    },
    // TTS 配置
    ttsConfig: {
      speaker: 'Vivi',
      speed: 0,
      volume: 0,
      ttsApiKey: ''
    },
    // 选项列表
    personalityOptions: ['friendly', 'professional', 'cute', 'calm'],
    personalityLabels: { friendly: '友好', professional: '专业', cute: '可爱', calm: '冷静' },
    languageOptions: ['zh', 'en', 'ja'],
    languageLabels: { zh: '中文', en: 'English', ja: '日本語' },
    voiceNames: VOICE_NAMES,
    // 固定对话
    fixedDialogues: [],
    newTrigger: '',
    newResponse: '',
    newAction: '',
    actionOptions: ['', 'stop', 'follow', 'gesture', 'navigate'],
    actionLabels: { '': '无动作', 'stop': '停车', 'follow': '跟随', 'gesture': '手势', 'navigate': '导航到点位' },
    // 导航栏适配
    navHeight: 88,
    menuBtnRight: 110
  },

  // 防抖定时器
  _voiceConfigTimer: null,
  _ttsConfigTimer: null,
  _voiceLoadingTimer: null,
  _voiceHeartbeatTimer: null,
  _musicVolumeTimer: null,
  _musicCommandCallbacks: null,
  _visualFeatureReadyTimers: null,
  _pendingExhibitRequest: false,
  _lastChatMessage: null,
  _seenConversationIds: null,

  onLoad: function() {
    this._initQuickFeatures();
    this._loadSettings();
    this._loadGuideContext();
    this._loadExhibitCatalog();

    try {
      var sysInfo = wx.getWindowInfo();
      var menuBtn = wx.getMenuButtonBoundingClientRect();
      var navHeight = menuBtn.bottom + (menuBtn.top - sysInfo.statusBarHeight);
      this.setData({
        navHeight: navHeight,
        menuBtnRight: sysInfo.windowWidth - menuBtn.left
      });
    } catch(e) {
      this.setData({ navHeight: 88, menuBtnRight: 110 });
    }
  },

  onShow: function() {
    var self = this;
    this.setData({ connected: ros.connected });
    this._startVoiceHeartbeatWatchdog();

    ros.addStateListener(LISTENER_ID, function(s) {
      var ready = s === 'ready';
      var updates = {
        connected: ready,
        musicServiceReady: ready ? self.data.musicServiceReady : false
      };
      if (!ready) {
        updates.followVisible = false;
        updates.followStatus = Object.assign({}, self.data.followStatus, {
          state: 'stopped', label: '未运行', reason: '连接已断开',
          description: '重新连接后需重新启动并绑定目标'
        });
      }
      self.setData(updates);
      if (ready) self._pushWaypoints();
    });

    ros.addListener(LISTENER_ID, function(data) {
      if (data.type === 'feature_status') {
        self._handleFeatureStatus(data.data);
      }
      if (data.type === 'follow_status') {
        self._handleFollowStatus(data.status || {});
      }
      if (data.type === 'gesture_status') {
        self._handleGestureStatus(data.status || {});
      }
      if (data.type === 'exhibit_status') {
        self._handleExhibitStatus(data.status || {});
      }
      if (data.type === 'exhibit_recognition') {
        self._handleExhibitRecognition(data.result || {});
      }
      if (data.type === 'asr_status') {
        self._handleAsrStatus(data.status || {});
      }
      if (data.type === 'guide_status') {
        self._handleGuideStatus(data.status || {});
      }
      if (data.type === 'music_status') {
        self._handleMusicStatus(data.status || {});
      }
      if (data.type === 'music_library') {
        self._applyMusicLibrary(data.library || {});
      }
      if (data.type === 'music_command_result') {
        self._handleMusicCommandResult(data.result || {});
      }
      if (data.type === 'llm_status') {
        self._handleLlmStatus(data.status || {});
      }
      if (data.type === 'voice_runtime_status') {
        self._handleVoiceRuntimeStatus(data.status || {});
      }
      if (data.type === 'conversation_event') {
        self._handleConversationEvent(data.event || {});
      }
      if (data.type === 'asr_text') {
        self._handleAsrText(data.data || '');
      }
      if (data.type === 'tts_text') {
        self._handleTtsText(data.data || '');
      }
      if (data.type === 'llm_response') {
        self._handleLlmResponse(data.response || {});
      }
      if (data.type === 'audio_status') {
        self._handleAudioStatus(data.status || {});
      }
    });

    if (typeof this.getTabBar === 'function' && this.getTabBar()) {
      this.getTabBar().setData({ selected: 3 });
    }

    // 🔧 无条件调用订阅函数（先设标志，连接后自动订阅）
    // 避免页面加载时 WebSocket 未连接导致订阅被跳过，_onOpen 恢复时因标志未设而遗漏
    ros.subscribeFeatureStatus();
    ros.subscribeFollowStatus();
    ros.subscribeGestureStatus();
    ros.subscribeExhibitVision();
    ros.subscribeAsrStatus();
    ros.subscribeGuideStatus(LISTENER_ID);
    ros.subscribeMusic();
    ros.subscribeLlmStatus();
    ros.subscribeVoiceRuntimeStatus(LISTENER_ID);
    ros.subscribeConversation(LISTENER_ID);
    ros.subscribeAudioStatus(LISTENER_ID);

    this._restoreFeatureStates();
    this._restoreChatCache();
    this._loadGuideContext(this.data.selectedGuideMapName);
    var cachedGuide = ros.getCachedData && ros.getCachedData('guide_status');
    var cachedFollow = ros.getCachedData && ros.getCachedData('follow_status');
    var cachedGesture = ros.getCachedData && ros.getCachedData('gesture_status');
    if (cachedFollow && cachedFollow.status) this._handleFollowStatus(cachedFollow.status);
    if (cachedGesture && cachedGesture.status) this._handleGestureStatus(cachedGesture.status);
    if (cachedGuide && cachedGuide.status) this._handleGuideStatus(cachedGuide.status);
    var cachedMusic = ros.getCachedData && ros.getCachedData('music_status');
    var cachedVisionStatus = ros.getCachedData && ros.getCachedData('exhibit_status');
    var cachedVisionResult = ros.getCachedData && ros.getCachedData('exhibit_recognition');
    if (cachedVisionStatus && cachedVisionStatus.status) this._handleExhibitStatus(cachedVisionStatus.status);
    if (cachedVisionResult && cachedVisionResult.result) this._handleExhibitRecognition(cachedVisionResult.result);
    this._pushExhibitCatalog();
    if (cachedMusic && cachedMusic.status) this._handleMusicStatus(cachedMusic.status);
    var cachedLibrary = ros.getCachedData && ros.getCachedData('music_library');
    if (cachedLibrary && cachedLibrary.library) this._applyMusicLibrary(cachedLibrary.library);
    var cachedLlmStatus = ros.getCachedData && ros.getCachedData('llm_status');
    if (cachedLlmStatus && cachedLlmStatus.status) this._handleLlmStatus(cachedLlmStatus.status);
    var cachedVoiceRuntime = ros.getCachedData && ros.getCachedData('voice_runtime_status');
    if (cachedVoiceRuntime && cachedVoiceRuntime.status) {
      this._handleVoiceRuntimeStatus(cachedVoiceRuntime.status);
    }
    var cachedAudioStatus = ros.getCachedData && ros.getCachedData('audio_status');
    if (cachedAudioStatus && cachedAudioStatus.status) {
      this._handleAudioStatus(cachedAudioStatus.status);
    }
    var cachedAsrStatus = ros.getCachedData && ros.getCachedData('asr_status');
    if (cachedAsrStatus && cachedAsrStatus.status) {
      this.setData({ asrStatus: cachedAsrStatus.status });
    }
  },

  onHide: function() {
    this._clearVoiceLoadingTimer();
    this._stopVoiceHeartbeatWatchdog();
    clearTimeout(this._musicVolumeTimer);
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeGuideStatus(LISTENER_ID);
    ros.unsubscribeMusic();
    ros.unsubscribeLlmStatus();
    ros.unsubscribeVoiceRuntimeStatus(LISTENER_ID);
    ros.unsubscribeConversation(LISTENER_ID);
    ros.unsubscribeAudioStatus(LISTENER_ID);
    ros.unsubscribeAsrStatus();
    ros.unsubscribeFollowStatus();
    ros.unsubscribeGestureStatus();
  },

  onUnload: function() {
    this._clearVoiceLoadingTimer();
    this._stopVoiceHeartbeatWatchdog();
    clearTimeout(this._musicVolumeTimer);
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeGuideStatus(LISTENER_ID);
    ros.unsubscribeMusic();
    ros.unsubscribeLlmStatus();
    ros.unsubscribeVoiceRuntimeStatus(LISTENER_ID);
    ros.unsubscribeConversation(LISTENER_ID);
    ros.unsubscribeAudioStatus(LISTENER_ID);
    ros.unsubscribeAsrStatus();
    ros.unsubscribeFollowStatus();
    ros.unsubscribeGestureStatus();
  },

  // ============ 快捷功能初始化 ============

  _initQuickFeatures: function() {
    var states = storage.getFeatureStates();
    var list = [];
    for (var i = 0; i < QUICK_FEATURES.length; i++) {
      var f = QUICK_FEATURES[i];
      list.push({
        key: f.key, icon: f.icon, name: f.name,
        service: f.service, tip: f.tip || '',
        active: states[f.key] || false,
        loading: false, dev: !!f.dev
      });
    }
    this.setData({ quickFeatures: list });
  },

  _restoreFeatureStates: function() {
    var preference = storage.getVoicePreference();
    var list = this.data.quickFeatures.slice();
    for (var i = 0; i < list.length; i++) {
      list[i].active = false;
    }
    this.setData({
      quickFeatures: list,
      followVisible: false,
      followStatus: Object.assign({}, this.data.followStatus, {
        state: 'stopped', label: '未运行', reason: '未启动', description: '跟随未启动'
      }),
      voiceActive: false,
      voiceDesiredEnabled: preference.enabled,
      voiceLoading: false,
      voiceState: '',
      voiceRuntimeLabel: preference.enabled ? '等待车端语音就绪' : '未运行',
      voiceRuntimeClass: preference.enabled ? 'thinking' : 'idle'
    });
  },

  // ============ 功能状态回调 ============

  _handleFeatureStatus: function(statusStr) {
    if (!statusStr) return;
    var parts = statusStr.split(',');
    var updates = {};
    for (var i = 0; i < parts.length; i++) {
      var kv = parts[i].split(':');
      if (kv.length === 2) {
        updates[kv[0].trim()] = kv[1].trim();
      }
    }

    // Follow, gesture and OCR each publish a dedicated heartbeat with richer
    // states. The compact feature_status message is emitted by voice control
    // and can be stale, so it must never overwrite a confirmed visual state.
    var list = this.data.quickFeatures.slice();
    for (var j = 0; j < list.length; j++) {
      if (list[j].key === 'voice' && updates.hasOwnProperty(list[j].key)) {
        list[j].active = (updates[list[j].key] === 'active' || updates[list[j].key] === 'wakeup');
        list[j].loading = false;
        storage.updateFeatureState(list[j].key, list[j].active);
      }
    }

    var voiceRunning = updates.voice === 'active' || updates.voice === 'wakeup';
    var voiceUpdate = {};
    if (updates.hasOwnProperty('voice')) {
      voiceUpdate = {
        voiceActive: voiceRunning,
        voiceLoading: false,
        voiceState: updates.voice === 'wakeup' ? 'wakeup' : (voiceRunning ? 'active' : ''),
        voiceRuntimeLabel: updates.voice === 'wakeup' ? '待唤醒' : (voiceRunning ? '已开启' : '未运行'),
        voiceRuntimeClass: updates.voice === 'wakeup' ? 'waiting' : (voiceRunning ? 'active' : 'idle')
      };
      getApp().globalData.featureStates.voice = voiceRunning;
      if (!voiceRunning && ros.clearVoiceRuntimeCache) {
        ros.clearVoiceRuntimeCache();
      }
    }
    this.setData(Object.assign({
      quickFeatures: list,
      voiceDesiredEnabled: storage.getVoicePreference().enabled
    }, voiceUpdate));
  },

  _handleTtsText: function(text) {
    if (this._lastLlmResponseText === text && Date.now() - this._lastLlmResponseAt < 30000) return;
    this._markChatCacheSeen('bot', text);
    this._appendChatRecord('bot', text);
  },

  _handleLlmStatus: function(status) {
    var state = status.state || 'idle';
    var labels = {
      ready: '服务就绪', searching: '正在联网搜索', thinking: '正在思考',
      incomplete: '回答不完整，正在重试', fallback: '已切换兼容模式',
      unauthorized: '鉴权失败',
      rate_limited: '请求频繁', timeout: '响应超时', model_error: '模型错误',
      model_not_open: '模型未开通',
      search_unavailable: '未开通联网搜索', idle: '未测试'
    };
    this.setData({
      llmStatus: { state: state, message: status.message || labels[state] || state },
      llmTesting: ['searching', 'thinking', 'incomplete', 'fallback'].indexOf(state) >= 0
    });
  },

  _handleVoiceRuntimeStatus: function(status) {
    var heartbeatAt = Number(status.heartbeatAt || 0);
    if (heartbeatAt && Math.abs(Date.now() - heartbeatAt) > 10000) return;
    var state = status.state || 'idle';
    var labels = {
      waiting_wakeup: '待唤醒',
      stopped: '未运行',
      starting: '启动中',
      configuring: '配置中',
      queued: '等待播报',
      listening: status.remainingSeconds > 0 ? '已唤醒' : '对话中',
      recognizing: '识别中',
      thinking: '思考中',
      speaking: '播报中',
      error: '调用失败',
      idle: '未运行'
    };
    var classes = {
      waiting_wakeup: 'waiting',
      starting: 'thinking',
      configuring: 'thinking',
      queued: 'thinking',
      listening: 'active',
      recognizing: 'thinking',
      thinking: 'thinking',
      speaking: 'active',
      error: 'error',
      idle: 'idle'
    };
    var label = labels[state] || state;
    if (state === 'listening' && status.remainingSeconds > 0) {
      label = '已唤醒 ' + status.remainingSeconds + 's';
    }
    var ready = status.conversationalReady === true;
    var enabled = status.enabled === true;
    if (ready || state === 'error') this._clearVoiceLoadingTimer();
    this.setData({
      voiceRuntimeStatus: status,
      voiceRuntimeLabel: ready ? label : (state === 'error' ? label : (enabled ? '语音服务准备中' : label)),
      voiceRuntimeClass: ready ? (classes[state] || 'active') : (state === 'error' ? 'error' : (enabled ? 'thinking' : 'idle')),
      voiceActive: ready,
      voiceLoading: enabled && !ready && state !== 'error',
      voiceState: ready ? (state === 'waiting_wakeup' ? 'wakeup' : 'active') : ''
    });
    getApp().globalData.featureStates.voice = ready;
  },

  _startVoiceHeartbeatWatchdog: function() {
    this._stopVoiceHeartbeatWatchdog();
    var self = this;
    this._voiceHeartbeatTimer = setInterval(function() {
      var status = self.data.voiceRuntimeStatus || {};
      var heartbeatAt = Number(status.heartbeatAt || 0);
      var state = status.state || 'idle';
      if (!heartbeatAt || ['idle', 'stopped'].indexOf(state) >= 0) return;
      if (Date.now() - heartbeatAt <= 5000) return;
      if (ros.clearVoiceRuntimeCache) ros.clearVoiceRuntimeCache();
      self.setData({
        voiceRuntimeStatus: {
          state: 'stopped',
          message: '语音服务未运行',
          heartbeatAt: Date.now()
        },
        voiceRuntimeLabel: '未运行',
        voiceRuntimeClass: 'idle',
        voiceActive: false,
        voiceLoading: false,
        voiceState: ''
      });
      getApp().globalData.featureStates.voice = false;
    }, 1000);
  },

  _stopVoiceHeartbeatWatchdog: function() {
    if (this._voiceHeartbeatTimer) {
      clearInterval(this._voiceHeartbeatTimer);
      this._voiceHeartbeatTimer = null;
    }
  },

  _handleAudioStatus: function(status) {
    var mode = status.mode || 'unavailable';
    var labels = {
      aec: '回声消除已启用，唤醒后可进行语音交互',
      strict_wakeup: '回声消除降级，音乐播放时需说唤醒词',
      mic_disconnected: 'Newmine 麦克风未连接，音乐仍可使用',
      output_error: '扬声器输出异常，请检查音频设备',
      unavailable: '正在检测音频设备'
    };
    this.setData({
      audioStatus: status,
      audioModeLabel: status.message || labels[mode] || labels.unavailable
    });
  },

  _handleConversationEvent: function(event) {
    if (!event || !event.id || !event.text) return;
    this._seenConversationIds = this._seenConversationIds || {};
    if (this._seenConversationIds[event.id]) return;
    this._seenConversationIds[event.id] = true;
    var type = event.role === 'user' ? 'user' : 'bot';
    this._appendChatRecord(
      type, event.text, event.sources || [], event.id, event.at);
  },

  _handleLlmResponse: function(response) {
    var text = response.text || '';
    if (!text) return;
    this._lastLlmResponseText = text;
    this._lastLlmResponseAt = Date.now();
    this._markChatCacheSeen('bot', text);
    this._appendChatRecord('bot', text, response.sources || []);
  },

  _handleAsrText: function(text) {
    this._markChatCacheSeen('user', text);
    this._appendChatRecord('user', text);
  },

  _handleAsrStatus: function(status) {
    this.setData({ asrStatus: status });
  },

  _appendChatRecord: function(type, text, sources, id, at) {
    if (!text) return;
    var now = Date.now();
    if (this._lastChatMessage && this._lastChatMessage.type === type &&
        this._lastChatMessage.text === text && now - this._lastChatMessage.at < 3000) return;
    var records = this.data.chatRecords.slice();
    records.push({
      id: id || ('local_' + now),
      type: type,
      text: text,
      time: this._shortTime(at),
      sources: sources || []
    });
    if (records.length > 30) records = records.slice(records.length - 30);
    this._lastChatMessage = { type: type, text: text, at: now };
    this.setData({ chatRecords: records });
  },

  _restoreChatCache: function() {
    var events = ros.getConversationEvents ? ros.getConversationEvents() : [];
    this._seenConversationIds = {};
    var records = [];
    for (var i = 0; i < events.length; i++) {
      var event = events[i];
      if (!event || !event.id || !event.text) continue;
      this._seenConversationIds[event.id] = true;
      records.push({
        id: event.id,
        type: event.role === 'user' ? 'user' : 'bot',
        text: event.text,
        time: this._shortTime(event.at),
        sources: event.sources || []
      });
    }
    this.setData({ chatRecords: records.slice(-30) });
  },

  _hasSeenChatCache: function(type, text) {
    return !!(this._seenChatCache && this._seenChatCache[type] === text);
  },

  _markChatCacheSeen: function(type, text) {
    if (!text) return;
    this._seenChatCache = this._seenChatCache || {};
    this._seenChatCache[type] = text;
  },

  _shortTime: function(at) {
    var d = new Date(at || Date.now());
    return (d.getHours() < 10 ? '0' : '') + d.getHours() + ':' +
           (d.getMinutes() < 10 ? '0' : '') + d.getMinutes();
  },

  // ============ 导览总览与设置 ============

  _loadGuideContext: function(preferredMapName) {
    var maps = storage.getMapList();
    var target = preferredMapName || storage.getLastMap() || '';
    var selectedIndex = 0;
    for (var i = 0; i < maps.length; i++) {
      if (maps[i].mapName === target) { selectedIndex = i; break; }
    }
    var selected = maps[selectedIndex] || null;
    var mapName = selected ? selected.mapName : '';
    var points = mapName ? storage.getWaypoints(mapName) : [];
    var routes = mapName ? storage.getTourRoutes(mapName) : [];
    var guideConfig = storage.getTourGuideConfig(mapName);
    var routeOptions = [{ id: '', name: '未设置' }].concat(routes);
    var defaultRouteIndex = 0;
    for (var r = 0; r < routeOptions.length; r++) {
      if (routeOptions[r].id === guideConfig.defaultRouteId) {
        defaultRouteIndex = r;
        break;
      }
    }
    var explained = 0;
    for (var p = 0; p < points.length; p++) {
      if ((points[p].explainText || '').trim()) explained++;
    }
    this.setData({
      mapOptions: maps,
      selectedGuideMapIndex: selectedIndex,
      selectedGuideMapName: mapName,
      selectedGuideMapLabel: selected ? selected.name : '暂无地图',
      guideConfig: guideConfig,
      defaultRouteOptions: routeOptions,
      selectedDefaultRouteIndex: defaultRouteIndex,
      selectedDefaultRouteLabel: routeOptions[defaultRouteIndex].name || '未设置',
      canSelectDefaultRoute: !!mapName && routeOptions.length > 1,
      guideStats: { routes: routes.length, points: points.length, explained: explained }
    });
  },

  onGuideMapChange: function(e) {
    var index = Number(e.detail.value) || 0;
    var item = this.data.mapOptions[index];
    this._loadGuideContext(item ? item.mapName : '');
    if (ros.connected) this._pushWaypoints();
  },

  _saveGuideConfig: function(config) {
    var mapName = this.data.selectedGuideMapName;
    if (!mapName) return;
    storage.saveTourGuideConfig(mapName, config);
    this._loadGuideContext(mapName);
    if (ros.connected) this._pushWaypoints();
  },

  onGuideNarrationChange: function(e) {
    var config = Object.assign({}, this.data.guideConfig);
    config.narrationEnabled = !!e.detail.value;
    this._saveGuideConfig(config);
  },

  onGuideAdvanceModeSelect: function(e) {
    if (!this.data.selectedGuideMapName) return;
    var config = Object.assign({}, this.data.guideConfig);
    config.advanceMode = e.currentTarget.dataset.mode || 'voice_confirm';
    config.autoAdvance = config.advanceMode === 'auto';
    this._saveGuideConfig(config);
  },

  onGuideDefaultRouteChange: function(e) {
    var index = Number(e.detail.value) || 0;
    var route = this.data.defaultRouteOptions[index] || { id: '' };
    var config = Object.assign({}, this.data.guideConfig);
    config.defaultRouteId = route.id || '';
    this._saveGuideConfig(config);
  },

  onGuideDelayChange: function(e) {
    var config = Object.assign({}, this.data.guideConfig);
    config.advanceDelay = Number(e.detail.value) || 0;
    this._saveGuideConfig(config);
  },

  onManageRoutes: function() {
    if (!this.data.selectedGuideMapName) {
      wx.showToast({ title: '暂无可管理的地图', icon: 'none' });
      return;
    }
    getApp().globalData.pendingMapAction = {
      type: 'manageRoutes', mapName: this.data.selectedGuideMapName
    };
    wx.switchTab({ url: '/pages/map/map' });
  },

  _handleGuideStatus: function(status) {
    var labels = {
      starting: '准备导航', navigating: '前往中', explaining: '讲解中',
      waiting_next: '等待下一站',
      waiting_clearance: '等待人员让行 ' + Number(status.promptCount || 0) + '/3',
      paused: '已暂停', failed: '需要处理',
      completed: '已完成', stopped: '已停止', idle: '未运行'
    };
    status.label = labels[status.state] || '未运行';
    status.displayIndex = status.total ? Math.min((status.index || 0) + 1, status.total) : 0;
    if (status.reason === 'person_blocking_path') {
      status.reason = '前方人员占用行驶路径，车辆已停车';
    } else if (status.reason === 'person_blocked_after_3_prompts') {
      status.reason = '人员持续阻挡，本次导航失败';
    }
    var visible = [
      'starting', 'navigating', 'explaining', 'waiting_next',
      'waiting_clearance', 'paused', 'failed'
    ].indexOf(status.state) >= 0;
    this.setData({ guideStatus: status, guideVisible: visible });
    getApp().globalData.guideStatus = status;
  },

  onGuidePause: function() { ros.sendGuideCommand('pause'); },
  onGuideResume: function() { ros.sendGuideCommand('resume'); },
  onGuideRetry: function() { ros.sendGuideCommand('retry'); },
  onGuideNext: function() { ros.sendGuideCommand('next'); },
  onGuideStop: function() { ros.sendGuideCommand('stop'); },

  // ============ 音乐播放与曲库 ============

  _formatMusicTime: function(seconds) {
    seconds = Math.max(0, Math.floor(Number(seconds) || 0));
    var minutes = Math.floor(seconds / 60);
    var remain = seconds % 60;
    return minutes + ':' + (remain < 10 ? '0' : '') + remain;
  },

  _handleMusicStatus: function(status) {
    var labels = {
      playing: '播放中', paused: '已暂停', paused_focus: '语音暂停',
      stopped: '已停止', error: '播放异常'
    };
    status.position = Number(status.position) || 0;
    status.duration = Number(status.duration) || 0;
    status.positionText = this._formatMusicTime(status.position);
    status.durationText = this._formatMusicTime(status.duration);
    status.volume = Number(status.volume) || 0;
    status.mode = status.mode || 'list_loop';
    this.setData({
      musicStatus: status,
      musicStateLabel: labels[status.state] || '未运行',
      musicServiceReady: true,
      musicServiceLoading: false
    });
  },

  _applyMusicLibrary: function(library) {
    var tracks = library.tracks || [];
    for (var i = 0; i < tracks.length; i++) {
      tracks[i].durationText = this._formatMusicTime(tracks[i].duration);
      tracks[i].sizeText = ((Number(tracks[i].size) || 0) / 1024 / 1024).toFixed(1) + ' MB';
    }
    var used = (Number(library.totalBytes) || 0) / 1024 / 1024;
    var max = (Number(library.maxBytes) || 1024 * 1024 * 1024) / 1024 / 1024;
    var musicStatus = Object.assign({}, this.data.musicStatus);
    if (library.volume !== undefined) musicStatus.volume = Number(library.volume) || 0;
    if (library.mode) musicStatus.mode = library.mode;
    var update = {
      musicTracks: tracks,
      musicStorageText: used.toFixed(1) + ' MB / ' + Math.round(max) + ' MB',
      musicServiceReady: true,
      musicServiceLoading: false,
      musicStatus: musicStatus
    };
    this.setData(update);
  },

  _ensureMusicService: function(callback) {
    var self = this;
    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      if (callback) callback(false);
      return;
    }
    if (this.data.musicServiceReady) {
      if (callback) callback(true);
      return;
    }
    if (this.data.musicServiceLoading) return;
    this.setData({ musicServiceLoading: true });
    ros.startFeature('music', function() {
      self._pollMusicService(0, callback);
    });
  },

  _pollMusicService: function(attempt, callback) {
    var self = this;
    musicApi.health(function(err) {
      if (!err) {
        self.setData({ musicServiceReady: true, musicServiceLoading: false });
        self._refreshMusicLibrary();
        if (callback) callback(true);
        return;
      }
      if (attempt < 9) {
        setTimeout(function() { self._pollMusicService(attempt + 1, callback); }, 600);
        return;
      }
      self.setData({ musicServiceReady: false, musicServiceLoading: false });
      wx.showToast({ title: '音乐服务启动失败', icon: 'none' });
      if (callback) callback(false);
    });
  },

  _refreshMusicLibrary: function(callback) {
    var self = this;
    musicApi.listTracks(function(err, data) {
      if (!err) self._applyMusicLibrary(data);
      if (callback) callback(!err);
    });
  },

  onMusicUpload: function() {
    var self = this;
    if (this.data.musicUploading) return;
    this._ensureMusicService(function(ready) {
      if (!ready) return;
      musicApi.chooseAudio(function(err, files) {
        if (err) {
          wx.showToast({ title: err.message, icon: 'none' });
          return;
        }
        self._uploadMusicQueue(files || []);
      });
    });
  },

  _uploadMusicQueue: function(files) {
    var self = this;
    var total = Math.min(files.length, 20);
    var succeeded = 0;
    var failed = 0;
    var failures = [];
    this.setData({
      musicUploading: true, musicUploadProgress: 0,
      musicUploadCurrent: total ? 1 : 0, musicUploadTotal: total,
      musicUploadSucceeded: 0, musicUploadFailed: 0
    });

    var finish = function() {
      self.setData({
        musicUploading: false, musicUploadProgress: 100,
        musicUploadSucceeded: succeeded, musicUploadFailed: failed
      });
      self._refreshMusicLibrary();
      var content = '成功 ' + succeeded + ' 首，失败 ' + failed + ' 首';
      if (failures.length) content += '\n' + failures.slice(0, 5).join('\n');
      wx.showModal({ title: '批量上传完成', content: content, showCancel: false });
      setTimeout(function() { self.setData({ musicUploadProgress: 0 }); }, 1200);
    };

    var uploadAt = function(index) {
      if (index >= total) {
        finish();
        return;
      }
      var file = files[index] || {};
      var fileName = String(file.name || ('音乐 ' + (index + 1)));
      self.setData({ musicUploadCurrent: index + 1 });
      if (Number(file.size) > 50 * 1024 * 1024) {
        failed++;
        failures.push(fileName + '：超过 50 MB');
        self.setData({
          musicUploadFailed: failed,
          musicUploadProgress: Math.round((index + 1) * 100 / total)
        });
        uploadAt(index + 1);
        return;
      }
      var displayName = fileName.replace(/\.(mp3|wav)$/i, '');
      musicApi.upload(file, displayName, function(progress) {
        self.setData({
          musicUploadProgress: Math.round((index + progress / 100) * 100 / total)
        });
      }, function(uploadError) {
        if (uploadError) {
          failed++;
          failures.push(fileName + '：' + uploadError.message);
        } else {
          succeeded++;
        }
        self.setData({
          musicUploadSucceeded: succeeded,
          musicUploadFailed: failed,
          musicUploadProgress: Math.round((index + 1) * 100 / total)
        });
        uploadAt(index + 1);
      });
    };
    if (!total) finish();
    else uploadAt(0);
  },

  _sendMusicAction: function(action, extra, callback) {
    var self = this;
    this._ensureMusicService(function(ready) {
      if (ready) {
        var payload = Object.assign({}, extra || {});
        var requestId = 'music_' + Date.now() + '_' + Math.floor(Math.random() * 10000);
        payload.requestId = requestId;
        if (callback) {
          self._musicCommandCallbacks = self._musicCommandCallbacks || {};
          self._musicCommandCallbacks[requestId] = callback;
          setTimeout(function() {
            if (!self._musicCommandCallbacks || !self._musicCommandCallbacks[requestId]) return;
            delete self._musicCommandCallbacks[requestId];
            callback({ success: false, message: '音乐服务未返回确认' });
          }, 5000);
        }
        ros.sendMusicCommand(action, payload);
      }
      else self.setData({ musicServiceReady: false });
    });
  },

  _handleMusicCommandResult: function(result) {
    if (result.status) this._handleMusicStatus(result.status);
    var callbacks = this._musicCommandCallbacks || {};
    var callback = callbacks[result.requestId];
    if (callback) {
      delete callbacks[result.requestId];
      callback(result);
    }
  },

  onMusicPlayTrack: function(e) {
    this._sendMusicAction('play', { trackId: e.currentTarget.dataset.id });
  },

  onMusicPlayPause: function() {
    var state = this.data.musicStatus.state;
    this._sendMusicAction(state === 'playing' ? 'pause' : 'resume');
  },

  onMusicPrevious: function() { this._sendMusicAction('previous'); },
  onMusicNext: function() { this._sendMusicAction('next'); },
  onMusicStop: function() { this._sendMusicAction('stop'); },

  _setLocalMusicStatus: function(updates) {
    this.setData({ musicStatus: Object.assign({}, this.data.musicStatus, updates || {}) });
  },

  _sendMusicVolume: function(value, finalUpdate) {
    var self = this;
    this._sendMusicAction('set_volume', { volume: value }, function(result) {
      if (!result.success) wx.showToast({ title: result.message || '音量设置失败', icon: 'none' });
      if (finalUpdate) self._refreshMusicLibrary();
    });
  },

  onMusicVolumeChanging: function(e) {
    var self = this;
    var value = Number(e.detail.value) || 0;
    this._setLocalMusicStatus({ volume: value });
    clearTimeout(this._musicVolumeTimer);
    this._musicVolumeTimer = setTimeout(function() {
      self._sendMusicVolume(value, false);
    }, 150);
  },

  onMusicVolumeChange: function(e) {
    var value = Number(e.detail.value) || 0;
    clearTimeout(this._musicVolumeTimer);
    this._setLocalMusicStatus({ volume: value });
    this._sendMusicVolume(value, true);
  },

  onMusicModeSelect: function(e) {
    var self = this;
    var mode = e.currentTarget.dataset.mode;
    var previous = this.data.musicStatus.mode;
    this._setLocalMusicStatus({ mode: mode });
    this._sendMusicAction('set_mode', { mode: mode }, function(result) {
      if (!result.success) {
        self._setLocalMusicStatus({ mode: previous });
        wx.showToast({ title: result.message || '播放模式设置失败', icon: 'none' });
      }
      self._refreshMusicLibrary();
    });
  },

  onShowMusicRename: function(e) {
    var id = e.currentTarget.dataset.id;
    var track = null;
    for (var i = 0; i < this.data.musicTracks.length; i++) {
      if (this.data.musicTracks[i].id === id) track = this.data.musicTracks[i];
    }
    if (!track) return;
    this.setData({ showMusicRename: true, renameMusicId: id, renameMusicName: track.name });
  },

  onMusicRenameInput: function(e) { this.setData({ renameMusicName: e.detail.value }); },
  onHideMusicRename: function() { this.setData({ showMusicRename: false }); },

  onSaveMusicRename: function() {
    var self = this;
    var name = String(this.data.renameMusicName || '').trim().replace(/\s+/g, ' ');
    if (!name) {
      wx.showToast({ title: '请输入曲目名称', icon: 'none' });
      return;
    }
    musicApi.renameTrack(this.data.renameMusicId, name, function(err) {
      if (err) {
        wx.showToast({ title: err.message, icon: 'none' });
        return;
      }
      self.setData({ showMusicRename: false });
      self._refreshMusicLibrary();
    });
  },

  onDeleteMusic: function(e) {
    var self = this;
    var id = e.currentTarget.dataset.id;
    var name = e.currentTarget.dataset.name || '这首音乐';
    wx.showModal({
      title: '删除音乐', content: '确认删除“' + name + '”？', confirmColor: '#d9404e',
      success: function(result) {
        if (!result.confirm) return;
        musicApi.deleteTrack(id, function(err) {
          if (err) wx.showToast({ title: err.message, icon: 'none' });
          else self._refreshMusicLibrary();
        });
      }
    });
  },

  // ============ 语音交互开关 ============

  _clearVoiceLoadingTimer: function() {
    clearTimeout(this._voiceLoadingTimer);
    this._voiceLoadingTimer = null;
  },

  _startVoiceLoadingTimer: function(actionLabel) {
    var self = this;
    this._clearVoiceLoadingTimer();
    this._voiceLoadingTimer = setTimeout(function() {
      self._voiceLoadingTimer = null;
      if (!self.data.voiceLoading) return;
      self.setData({ voiceLoading: false });
      wx.showToast({
        title: (actionLabel || '语音服务') + '等待超时，请检查车端服务',
        icon: 'none', duration: 3000
      });
    }, 20000);
  },

  onToggleVoice: function(e) {
    var self = this;
    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }
    if (this.data.voiceLoading) {
      wx.showToast({ title: '语音服务正在处理中', icon: 'none' });
      return;
    }

    var desired = e && e.detail ? !!e.detail.value : !this.data.voiceDesiredEnabled;
    this.setData({ voiceLoading: false, voiceDesiredEnabled: desired });

    if (!desired) {
      storage.saveVoicePreference(false);
      getApp()._clearVoiceConfigSync();
      self.setData({
        voiceActive: false,
        voiceDesiredEnabled: false,
        voiceLoading: false,
        voiceState: '',
        voiceRuntimeLabel: '未运行',
        voiceRuntimeClass: 'idle'
      });
      getApp().globalData.featureStates.voice = false;
      // 停止语音（follow/gesture可与voice共存，不停止它们）
      ros.stopFeature('voice', function(res) {
        var ok = res && res.values && res.values.success;
        if (ok) {
          wx.showToast({ title: '已停止语音', icon: 'success' });
        } else {
          wx.showToast({ title: '停止指令已发送', icon: 'none' });
        }
      });
    } else {
      // 检查冲突
      this._checkConflict('voice', function(allowed) {
        if (!allowed) {
          self._clearVoiceLoadingTimer();
          self.setData({ voiceLoading: false, voiceDesiredEnabled: false });
          return;
        }
        storage.saveVoicePreference(true);
        self.setData({
          voiceDesiredEnabled: true,
          voiceActive: false,
          voiceLoading: true,
          voiceState: '',
          voiceRuntimeLabel: '语音服务准备中',
          voiceRuntimeClass: 'thinking'
        });
        getApp().globalData.featureStates.voice = false;
        self._startVoiceLoadingTimer('语音服务');
        getApp()._beginVoiceConfigSync(voiceRuntime, ros._connectId);
        ros.startFeature('voice', function(res) {
          var values = res && (res.values || res);
          if (values && values.success === false) {
            self.setData({
              voiceActive: false,
              voiceRuntimeLabel: '启动失败',
              voiceRuntimeClass: 'error'
            });
            getApp().globalData.featureStates.voice = false;
            wx.showToast({ title: values.message || '语音启动失败', icon: 'none', duration: 3000 });
          } else {
            wx.showToast({ title: '语音服务正在准备', icon: 'none' });
          }
        });
      });
    }
  },

  // ============ 快捷功能开关 ============

  onToggleQuickFeature: function(e) {
    var key = e.currentTarget.dataset.key;
    if (!key) return;

    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }

    var list = this.data.quickFeatures.slice();
    var idx = -1;
    for (var i = 0; i < list.length; i++) {
      if (list[i].key === key) { idx = i; break; }
    }
    if (idx < 0) return;

    var feature = list[idx];
    if (feature.loading || feature.dev) return;

    if (feature.active) {
      this._runQuickFeature(idx, false);
    } else {
      var self = this;
      this._checkConflict(key, function(allowed) {
        if (allowed) self._runQuickFeature(idx, true);
      });
    }
  },

  _handleFollowStatus: function(status) {
    var state = status.state || 'stopped';
    // The follow protocol is intentionally closed: unknown/legacy states are
    // rendered as stopped rather than reviving a stale session after reconnect.
    var labels = {
      binding: '正在绑定目标',
      tracking: '已锁定目标',
      reassociating: '遮挡重识别，车辆已停车',
      target_lost: '目标丢失',
      avoiding: '避障中，继续跟随原目标',
      blocked: '通道阻塞，车辆已停车',
      paused: '跟随已暂停',
      stopped: '未运行'
    };
    if (!labels[state]) state = 'stopped';
    var descriptions = {
      binding: '请站在车辆前方，正在选择并锁定跟随目标',
      tracking: Number(status.candidateCount || 0) > 1 ?
        '多人环境中仍跟随已锁定的原目标' : '目标已锁定，正在保持安全距离',
      reassociating: '目标暂时被遮挡，正在重新识别；车辆保持停车',
      target_lost: '无法确认原目标，请重新绑定后再跟随',
      avoiding: '正在安全绕行，绕行期间保持原目标',
      blocked: status.canResume === true ?
        '前方通道暂时阻塞，确认安全后可继续' : '前方通道阻塞，当前不可继续',
      paused: '车辆已停车，可继续跟随或重新绑定',
      stopped: '跟随未启动'
    };
    // POI narration pauses the follower deliberately.  Surface that state
    // separately so it is not mistaken for a lost target or a failed follow.
    if (status.poiState === 'asking_explanation') {
      state = 'paused';
      labels[state] = '已到达讲解点';
      descriptions[state] = '已靠近 ' + (status.poiName || '当前点位') + '，请选择是否讲解';
    } else if (status.poiState === 'explaining') {
      state = 'paused';
      labels[state] = '正在讲解';
      descriptions[state] = '正在讲解 ' + (status.poiName || '当前点位') + '，结束后可继续跟随';
    } else if (status.poiState === 'completed' && state === 'reassociating') {
      labels[state] = '讲解结束，正在恢复跟随';
      descriptions[state] = '正在重新确认原跟随目标，随后自动继续';
    } else if (status.poiState === 'awaiting_resume') {
      state = 'paused';
      labels[state] = '等待继续跟随';
      descriptions[state] = '讲解已结束，请手动继续跟随';
    }
    var normalized = Object.assign({}, this.data.followStatus, status, {
      state: state,
      label: labels[state],
      description: descriptions[state],
      distance: Number(status.distance) || 0,
      candidateCount: Number(status.candidateCount) || 0,
      matchConfidence: Number(status.matchConfidence) || 0,
      clearance: Number(status.clearance) || 0,
      depthState: status.depthState || 'unknown',
      selectedArc: status.selectedArc || '',
      canResume: status.canResume === true
    });
    var list = this.data.quickFeatures.slice();
    for (var i = 0; i < list.length; i++) {
      if (list[i].key === 'follow') {
        list[i].active = state !== 'stopped';
        list[i].loading = false;
      }
    }
    if (state !== 'stopped') this._clearVisualFeatureReadyTimer('follow');
    // A follow request initiated by voice never passes through the manual
    // button handler. Re-push the current map catalogue on its first live
    // heartbeat so nearby narrated points are available in either path.
    var mapState = getApp().globalData.mapState || {};
    var followScope = mapState.mapName && mapState.sessionId ?
      (mapState.mapName + ':' + mapState.sessionId) : '';
    if (state !== 'stopped' && followScope &&
        this._followContextScope !== followScope) {
      this._followContextScope = followScope;
      voiceRuntime.pushFollowContext();
    } else if (state === 'stopped') {
      this._followContextScope = '';
    }
    storage.updateFeatureState('follow', state !== 'stopped');
    this.setData({
      followStatus: normalized,
      followVisible: state !== 'stopped',
      quickFeatures: list
    });
  },

  _handleGestureStatus: function(status) {
    var state = status.state || 'ready';
    var detail = '';
    if (state === 'manual_paused') {
      detail = '遥控正在接管，手势输出已暂停';
    } else if (state === 'active') {
      detail = '已识别手势，正在发送运动命令';
    } else if (Number(status.lastMessageAt) > 0) {
      detail = '已收到手势画面，等待稳定识别';
    } else if (state !== 'stopped') {
      detail = '等待手势画面，请在摄像头前举手';
    }
    var normalized = Object.assign({}, status, {
      state: state,
      detail: detail,
      candidateFrames: Number(status.candidateFrames) || 0,
      holdFrames: Number(status.holdFrames) || 0,
      lastGesture: status.lastGesture === undefined || status.lastGesture === null ? '--' : status.lastGesture
    });
    var list = this.data.quickFeatures.slice();
    for (var i = 0; i < list.length; i++) {
      if (list[i].key === 'gesture') {
        list[i].active = state !== 'stopped';
        list[i].loading = false;
      }
    }
    this._clearVisualFeatureReadyTimer('gesture');
    storage.updateFeatureState('gesture', state !== 'stopped');
    this.setData({ gestureStatus: normalized, quickFeatures: list });
  },

  _loadExhibitCatalog: function() {
    this.setData({
      exhibitCatalog: storage.getExhibitCatalog(),
      ocrExhibitCatalog: storage.getOcrExhibitCatalog()
    });
  },

  _pushExhibitCatalog: function() {
    if (ros.connected && ros.publishExhibitCatalog) {
      ros.publishExhibitCatalog({
        ocrItems: this.data.ocrExhibitCatalog || storage.getOcrExhibitCatalog()
      });
    }
  },

  _handleExhibitStatus: function(status) {
    var list = this.data.quickFeatures.slice();
    var running = ['loading_ocr', 'waiting_camera', 'ready', 'recognizing'].indexOf(status.state) >= 0;
    for (var i = 0; i < list.length; i++) {
      if (list[i].key === 'vision') {
        // Loading the OCR model and waiting for the first camera frame are
        // real running states, not a failed start.
        list[i].active = running;
        list[i].loading = false;
      }
    }
    if (status.state === 'ready' || status.state === 'recognizing' ||
        status.state === 'waiting_camera' || status.state === 'loading_ocr') {
      this._clearVisualFeatureReadyTimer('vision');
    }
    this.setData({ visionStatus: status, quickFeatures: list });
    if (status.state === 'ready' && this._pendingExhibitRequest) {
      this._pendingExhibitRequest = false;
      this._pushExhibitCatalog();
      ros.requestExhibitRecognition();
    }
  },

  _handleExhibitRecognition: function(result) {
    this.setData({ visionResult: result });
    if (result.state === 'recognized') {
      var displayName = result.displayName || result.name || '展品';
      var message = result.narration || ('已识别到 ' + displayName + '，尚未配置讲解内容。');
      this._appendChatRecord('bot', message);
      return;
    }
  },

  onRequestExhibitRecognition: function() {
    if (!this.data.connected) return;
    var visionState = (this.data.visionStatus || {}).state || '';
    var followActive = ((this.data.followStatus || {}).state || 'stopped') !== 'stopped';
    var self = this;
    var request = function() {
      self.setData({
        visionResult: { state: 'pending', reason: '正在获取展牌画面' },
        visionStatus: Object.assign({}, self.data.visionStatus, {
          state: 'waiting_camera', message: '正在获取展牌画面'
        })
      });
      self._pushExhibitCatalog();
      ros.requestExhibitRecognition();
    };
    // `ready` now means both OCR and a fresh camera frame are available.
    // A retained overlay without frames is restarted through the manager.
    if (visionState === 'ready') { request(); return; }
    this._pendingExhibitRequest = true;
    this._pushExhibitCatalog();
    // Follow and navigation own a pre-warmed OCR child. Do not ask the
    // manager to start the standalone mode here: it is mutually exclusive
    // with follow and used to tear down the live tracking session.
    if (followActive || visionState === 'waiting_camera' || visionState === 'loading_ocr') {
      this.setData({
        visionResult: { state: 'pending', reason: '正在准备展牌识别' },
        visionStatus: Object.assign({}, this.data.visionStatus, {
          state: visionState || 'waiting_camera', message: '正在准备展牌识别'
        })
      });
      setTimeout(function() {
        if (self._pendingExhibitRequest) {
          self._pendingExhibitRequest = false;
          self.setData({ visionResult: { state: 'error', reason: '展牌识别准备超时' } });
          wx.showToast({ title: '展牌识别准备超时，请检查相机', icon: 'none' });
        }
      }, 20000);
      return;
    }
    ros.startFeature('vision', function(res) {
      var values = res && (res.values || res);
      if (values && values.success === false) {
        self._pendingExhibitRequest = false;
        wx.showToast({ title: (values && values.message) || '展品识别启动失败', icon: 'none' });
      } else {
        // The recognition request is sent by _handleExhibitStatus only after
        // the node has loaded the model and received a camera frame.
        setTimeout(function() {
          if (self._pendingExhibitRequest) {
            self._pendingExhibitRequest = false;
            self.setData({ visionResult: { state: 'error', reason: 'Exhibit recognition preparation timed out' } });
            wx.showToast({ title: '展品识别准备超时，请重试', icon: 'none' });
          }
        }, 20000);
      }
    });
  },

  onEditExhibit: function(e) {
    var classId = Number(e.currentTarget.dataset.classId);
    var items = storage.getExhibitCatalog();
    for (var i = 0; i < items.length; i++) {
      if (Number(items[i].classId) === classId) {
        this.setData({ showExhibitEdit: true, exhibitEditDraft: Object.assign({}, items[i]) });
        return;
      }
    }
  },

  onCloseExhibitEdit: function() {
    this.setData({ showExhibitEdit: false, exhibitEditDraft: null });
  },

  onExhibitDraftNameInput: function(e) {
    this.setData({ 'exhibitEditDraft.displayName': e.detail.value });
  },

  onExhibitDraftTextInput: function(e) {
    this.setData({ 'exhibitEditDraft.explainText': e.detail.value });
  },

  onExhibitDraftEnabledChange: function(e) {
    this.setData({ 'exhibitEditDraft.enabled': !!e.detail.value });
  },

  onExhibitDraftThresholdChange: function(e) {
    this.setData({ 'exhibitEditDraft.threshold': Number(e.detail.value) / 100 });
  },

  onSaveExhibitEdit: function() {
    var draft = this.data.exhibitEditDraft;
    if (!draft) return;
    var displayName = storage.normalizeName(draft.displayName);
    if (!displayName) {
      wx.showToast({ title: '请填写展示名称', icon: 'none' });
      return;
    }
    var items = storage.getExhibitCatalog();
    for (var i = 0; i < items.length; i++) {
      if (Number(items[i].classId) === Number(draft.classId)) {
        items[i] = Object.assign({}, items[i], {
          displayName: displayName,
          name: displayName,
          explainText: String(draft.explainText || '').slice(0, 2000),
          enabled: draft.enabled !== false,
          threshold: Math.max(0.05, Math.min(0.99, Number(draft.threshold) || 0.65))
        });
        break;
      }
    }
    storage.saveExhibitCatalog(items);
    this.setData({ exhibitCatalog: storage.getExhibitCatalog(), showExhibitEdit: false, exhibitEditDraft: null });
    this._pushExhibitCatalog();
    wx.showToast({ title: '展品资料已保存', icon: 'success' });
  },

  onCreateOcrExhibit: function() {
    this.setData({
      showOcrExhibitEdit: true,
      ocrExhibitDraft: {
        id: '', code: '', name: '', aliasesText: '', explainText: '',
        enabled: true
      }
    });
  },

  onEditOcrExhibit: function(e) {
    var id = String(e.currentTarget.dataset.id || '');
    var items = storage.getOcrExhibitCatalog();
    for (var i = 0; i < items.length; i++) {
      if (String(items[i].id) === id) {
        this.setData({
          showOcrExhibitEdit: true,
          ocrExhibitDraft: Object.assign({}, items[i], {
            aliasesText: (items[i].aliases || []).join('、')
          })
        });
        return;
      }
    }
  },

  onCloseOcrExhibitEdit: function() {
    this.setData({ showOcrExhibitEdit: false, ocrExhibitDraft: null });
  },

  onOcrExhibitCodeInput: function(e) {
    this.setData({ 'ocrExhibitDraft.code': e.detail.value });
  },

  onOcrExhibitNameInput: function(e) {
    this.setData({ 'ocrExhibitDraft.name': e.detail.value });
  },

  onOcrExhibitAliasesInput: function(e) {
    this.setData({ 'ocrExhibitDraft.aliasesText': e.detail.value });
  },

  onOcrExhibitTextInput: function(e) {
    this.setData({ 'ocrExhibitDraft.explainText': e.detail.value });
  },

  onOcrExhibitEnabledChange: function(e) {
    this.setData({ 'ocrExhibitDraft.enabled': !!e.detail.value });
  },

  onSaveOcrExhibit: function() {
    var draft = this.data.ocrExhibitDraft;
    if (!draft) return;
    var code = storage.normalizeExhibitCode(draft.code);
    var name = storage.normalizeName(draft.name);
    if (!storage.isValidExhibitCode(code)) {
      wx.showToast({ title: '编号格式应为 A-001', icon: 'none' });
      return;
    }
    if (!name) {
      wx.showToast({ title: '请填写展品名称', icon: 'none' });
      return;
    }
    var items = storage.getOcrExhibitCatalog();
    for (var i = 0; i < items.length; i++) {
      if (items[i].code === code && String(items[i].id) !== String(draft.id || '')) {
        wx.showToast({ title: '展品编号已存在', icon: 'none' });
        return;
      }
    }
    var aliases = String(draft.aliasesText || '').split(/[、,，\n]/);
    var record = {
      id: draft.id || ('exhibit_' + code.replace(/[^A-Z0-9]/g, '_')),
      code: code,
      name: name,
      aliases: aliases,
      explainText: String(draft.explainText || '').slice(0, 2000),
      enabled: draft.enabled !== false,
      updatedAt: Date.now()
    };
    var updated = false;
    for (var j = 0; j < items.length; j++) {
      if (String(items[j].id) === String(record.id)) {
        items[j] = record;
        updated = true;
        break;
      }
    }
    if (!updated) items.push(record);
    if (!storage.saveOcrExhibitCatalog(items)) {
      wx.showToast({ title: '展品资料保存失败', icon: 'none' });
      return;
    }
    this.setData({
      ocrExhibitCatalog: storage.getOcrExhibitCatalog(),
      showOcrExhibitEdit: false,
      ocrExhibitDraft: null
    });
    this._pushExhibitCatalog();
    wx.showToast({ title: '展品资料已保存', icon: 'success' });
  },

  onDeleteOcrExhibit: function(e) {
    var id = String(e.currentTarget.dataset.id || '');
    var name = String(e.currentTarget.dataset.name || '该展品');
    var self = this;
    wx.showModal({
      title: '删除展品资料',
      content: '确认删除“' + name + '”吗？',
      success: function(result) {
        if (!result.confirm) return;
        var items = storage.getOcrExhibitCatalog().filter(function(item) {
          return String(item.id) !== id;
        });
        storage.saveOcrExhibitCatalog(items);
        self.setData({ ocrExhibitCatalog: storage.getOcrExhibitCatalog() });
        self._pushExhibitCatalog();
      }
    });
  },

  _clearVisualFeatureReadyTimer: function(featureKey) {
    var timers = this._visualFeatureReadyTimers || {};
    if (timers[featureKey]) clearTimeout(timers[featureKey]);
    delete timers[featureKey];
    this._visualFeatureReadyTimers = timers;
  },

  _awaitVisualFeatureReady: function(featureKey) {
    var self = this;
    this._clearVisualFeatureReadyTimer(featureKey);
    var latestStatus = featureKey === 'follow' ? this.data.followStatus :
      (featureKey === 'gesture' ? this.data.gestureStatus : this.data.visionStatus);
    var readyStates = featureKey === 'follow' ?
      ['binding', 'tracking', 'avoiding', 'blocked', 'paused'] :
      (featureKey === 'gesture' ? ['ready', 'active', 'manual_paused'] :
        ['ready', 'recognizing', 'waiting_camera', 'loading_ocr']);
    // A retained first heartbeat can arrive before the async service callback.
    // Do not arm a timeout after a real ready state has already been received.
    if (latestStatus && readyStates.indexOf(latestStatus.state) >= 0) {
      var existing = this.data.quickFeatures.slice();
      for (var e = 0; e < existing.length; e++) {
        if (existing[e].key === featureKey) {
          existing[e].active = true;
          existing[e].loading = false;
        }
      }
      this.setData({ quickFeatures: existing, activeTip: '' });
      return;
    }
    this._visualFeatureReadyTimers = this._visualFeatureReadyTimers || {};
    this._visualFeatureReadyTimers[featureKey] = setTimeout(function() {
      var list = self.data.quickFeatures.slice();
      for (var i = 0; i < list.length; i++) {
        if (list[i].key === featureKey && list[i].loading) {
          list[i].loading = false;
          list[i].active = false;
        }
      }
      self.setData({ quickFeatures: list, activeTip: '' });
      wx.showToast({ title: featureKey === 'follow' ?
        '跟随服务未就绪，请检查相机和跟随服务' :
        '手势服务未就绪，请检查相机和识别服务', icon: 'none', duration: 3000 });
    }, 10000);
  },

  _markVisualFeatureStopped: function(featureKey) {
    this._clearVisualFeatureReadyTimer(featureKey);
    var list = this.data.quickFeatures.slice();
    for (var i = 0; i < list.length; i++) {
      if (list[i].key === featureKey) {
        list[i].active = false;
        list[i].loading = false;
      }
    }
    var updates = { quickFeatures: list, activeTip: '' };
    if (featureKey === 'follow') {
      updates.followVisible = false;
      updates.followStatus = Object.assign({}, this.data.followStatus, {
        state: 'stopped', label: '未运行', reason: '已停止跟随'
      });
    }
    this.setData(updates);
  },

  onFollowCommand: function(e) {
    var command = e.currentTarget.dataset.command;
    if (!command || !this.data.connected) return;
    var status = this.data.followStatus || {};
    if (status.state === 'target_lost' && command !== 'rebind' && command !== 'stop') return;
    if (command === 'resume' && status.state === 'blocked' && status.canResume !== true) {
      wx.showToast({ title: '通道仍被阻塞，暂不可继续', icon: 'none' });
      return;
    }
    if (command === 'stop') {
      // Stop motion first, then ask the manager to tear down every visual
      // child.  The local UI is reset even when the manager only finds an
      // orphaned process from an earlier session.
      ros.sendFollowCommand('stop');
      ros.emergencyStop();
      this._markVisualFeatureStopped('follow');
      ros.stopFeature('follow');
      return;
    }
    ros.sendFollowCommand(command);
  },

  _runQuickFeature: function(index, shouldStart) {
    var self = this;
    var list = this.data.quickFeatures.slice();
    var feature = list[index];
    if (!feature || feature.loading) return;

    feature.loading = true;
    list[index] = feature;
    this.setData({ quickFeatures: list });

    if (shouldStart && feature.key === 'follow' && voiceRuntime.pushFollowContext) {
      // Refresh the active map catalogue immediately before a new follow
      // session so nearby narrated POIs cannot depend on an old page visit.
      voiceRuntime.pushFollowContext();
    }

    if (!shouldStart && (feature.key === 'follow' || feature.key === 'gesture')) {
      if (feature.key === 'follow') ros.sendFollowCommand('stop');
      this._markVisualFeatureStopped(feature.key);
      ros.emergencyStop();
    }

    var callback = function(res) {
      var values = res && (res.values || res);
      var ok = values && values.success === true;
      var latest = self.data.quickFeatures.slice();
      var latestIndex = -1;
      for (var i = 0; i < latest.length; i++) {
        if (latest[i].key === feature.key) {
          latestIndex = i;
          break;
        }
      }
      if (latestIndex < 0) return;
      var visualFeature = feature.key === 'follow' || feature.key === 'gesture' || feature.key === 'vision';
      latest[latestIndex].loading = ok && shouldStart && visualFeature;
      if (ok) latest[latestIndex].active = shouldStart && !visualFeature;
      if (!ok || !shouldStart || !visualFeature) {
        storage.updateFeatureState(feature.key, latest[latestIndex].active);
      }
      self.setData({
        quickFeatures: latest,
        activeTip: ok && shouldStart ? (feature.tip || '') : ''
      });
      if (ok) {
        if (shouldStart && feature.key === 'follow') {
          ros.sendFollowCommand('bind');
        }
        if (shouldStart && visualFeature) {
          self._awaitVisualFeatureReady(feature.key);
        }
        wx.showToast({
          title: shouldStart ? '已启动' : '已停止',
          icon: 'success'
        });
      } else {
        wx.showToast({
          title: (values && values.message) ||
            (shouldStart ? '启动失败，请重试' : '停止失败，请重试'),
          icon: 'none',
          duration: 3000
        });
      }
    };

    if (shouldStart) {
      if (feature.key === 'follow') {
        // Nav2 stays loaded for map pose only; cancel any active goal before
        // the follower becomes the sole automatic /cmd_vel publisher.
        ros.publishUserControl('idle');
        ros.sendGuideCommand('stop');
        ros.emergencyStop();
        setTimeout(function() {
          ros.startFeature(feature.service, function(res) {
            callback(res);
            var values = res && (res.values || res);
            if (values && values.success === true) {
              ros.sendFollowCommand('bind');
              voiceRuntime.pushFollowContext();
              setTimeout(function() { voiceRuntime.pushFollowContext(); }, 600);
              setTimeout(function() { voiceRuntime.pushFollowContext(); }, 1600);
            }
          });
        }, 300);
        return;
      }
      ros.startFeature(feature.service, callback);
    } else {
      ros.stopFeature(feature.service, callback);
    }
  },

  _checkConflict: function(featureKey, callback) {
    var app = getApp();
    if (app.globalData.mapState && app.globalData.mapState.mappingActive) {
      wx.showModal({
        title: '功能冲突',
        content: '建图模式正在运行，启动此功能可能导致冲突。是否继续？',
        confirmText: '继续', cancelText: '取消',
        success: function(r) { callback(r.confirm); }
      });
      return;
    }

    // 跟随/手势互斥（voice可与两者共存）
    var mutualExclusive = ['follow', 'gesture', 'vision'];
    var conflictName = '';
    var featureName = this._getFeatureName(featureKey);

    // 检查快捷功能冲突（仅 follow↔gesture 互斥）
    var list = this.data.quickFeatures;
    for (var i = 0; i < list.length; i++) {
      if (list[i].active && list[i].key !== featureKey &&
          mutualExclusive.indexOf(list[i].key) >= 0 && mutualExclusive.indexOf(featureKey) >= 0) {
        conflictName = list[i].name;
        break;
      }
    }

    if (conflictName) {
      var self = this;
      wx.showModal({
        title: '功能冲突',
        content: '「' + conflictName + '」正在运行，启动「' + featureName + '」将自动停止前者。是否继续？',
        confirmText: '继续', cancelText: '取消',
        success: function(r) {
          if (r.confirm) {
            // 停止冲突的快捷功能（仅 follow↔gesture）
            for (var j = 0; j < list.length; j++) {
              if (list[j].active && list[j].key !== featureKey &&
                  mutualExclusive.indexOf(list[j].key) >= 0 && mutualExclusive.indexOf(featureKey) >= 0) {
                ros.stopFeature(list[j].service);
                list[j].active = false;
                storage.updateFeatureState(list[j].key, false);
              }
            }
            self.setData({ quickFeatures: list });
            callback(true);
          } else {
            callback(false);
          }
        }
      });
      return;
    }
    callback(true);
  },

  _getFeatureName: function(key) {
    if (key === 'voice') return '语音交互';
    for (var i = 0; i < QUICK_FEATURES.length; i++) {
      if (QUICK_FEATURES[i].key === key) return QUICK_FEATURES[i].name;
    }
    return key;
  },

  // ============ 设置 ============

  _loadSettings: function() {
    var vc = storage.getVoiceConfig();
    var tc = storage.getTTSConfig();
    var fd = storage.getFixedDialogues();
    // 合并默认值，确保旧存储数据缺少新字段时有默认值
    var defaultVc = {
      personality: 'friendly', language: 'zh', llmApiKey: '',
      llmModel: 'doubao-seed-evolving', webSearchEnabled: true,
      cmdDuration: 2.0, vx: 0.3, wz: 0.5,
      wakeupEnabled: true, wakeupWord: '你好小车', wakeupAliases: ''
    };
    var defaultTc = { speaker: 'Vivi', speed: 0, volume: 0, ttsApiKey: '' };
    // 旧版 speed/volume 范围是 [-5, 5]，新版范围是 [-50, 100]
    // 如果旧存储的值在 [-5, 5] 范围内，映射到新范围
    if (tc.speed !== undefined && tc.speed !== null && tc.speed >= -5 && tc.speed <= 5) {
      // 线性映射: -5→-50, 0→0, 5→100
      tc.speed = tc.speed <= 0 ? tc.speed * 10 : tc.speed * 20;
    }
    if (tc.volume !== undefined && tc.volume !== null && tc.volume >= -5 && tc.volume <= 5) {
      tc.volume = tc.volume <= 0 ? tc.volume * 10 : tc.volume * 20;
    }
    for (var k in defaultVc) {
      if (vc[k] === undefined || vc[k] === null) vc[k] = defaultVc[k];
    }
    for (var k2 in defaultTc) {
      if (tc[k2] === undefined || tc[k2] === null) tc[k2] = defaultTc[k2];
    }
    this.setData({
      voiceConfig: vc,
      ttsConfig: tc,
      fixedDialogues: fd,
      onlineMode: !!vc.llmApiKey,
      onlineTTS: !!tc.ttsApiKey
    });
  },

  onSwitchSettingsTab: function(e) {
    var tab = e.currentTarget.dataset.tab;
    this.setData({ settingsTab: tab });
    if (tab === 'music') {
      var self = this;
      this._ensureMusicService(function(ready) {
        if (ready) self._refreshMusicLibrary();
      });
    }
  },

  // --- 语音交互配置 ---

  onSelectPersonality: function(e) {
    var val = this.data.personalityOptions[e.currentTarget.dataset.index];
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.personality = val;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._pushVoiceConfig();
  },

  onSelectLanguage: function(e) {
    var val = this.data.languageOptions[e.currentTarget.dataset.index];
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.language = val;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._pushVoiceConfig();
  },

  onWakeupToggle: function(e) {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.wakeupEnabled = !!e.detail.value;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._pushVoiceConfig();
  },

  onWakeupWordInput: function(e) {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.wakeupWord = e.detail.value;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._debouncePushVoiceConfig();
  },

  onWakeupWordConfirm: function() {
    this._pushVoiceConfig();
  },

  onWakeupAliasesInput: function(e) {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.wakeupAliases = e.detail.value;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._debouncePushVoiceConfig();
  },

  onWakeupAliasesConfirm: function() {
    this._pushVoiceConfig();
  },

  onSelectVoice: function(e) {
    var idx = e.currentTarget.dataset.index;
    var name = VOICE_NAMES[idx];
    var tc = Object.assign({}, this.data.ttsConfig);
    tc.speaker = name;
    this.setData({ ttsConfig: tc });
    storage.saveTTSConfig(tc);
    this._pushTTSConfig();
  },

  onTtsSpeedChange: function(e) {
    var tc = Object.assign({}, this.data.ttsConfig);
    tc.speed = parseInt(e.detail.value) || 0;
    this.setData({ ttsConfig: tc });
    storage.saveTTSConfig(tc);
    this._pushTTSConfig();
  },

  onTtsVolumeChange: function(e) {
    var tc = Object.assign({}, this.data.ttsConfig);
    tc.volume = parseInt(e.detail.value) || 0;
    this.setData({ ttsConfig: tc });
    storage.saveTTSConfig(tc);
    this._pushTTSConfig();
  },

  // --- 固定对话 ---

  onNewTriggerInput: function(e) { this.setData({ newTrigger: e.detail.value }); },
  onNewResponseInput: function(e) { this.setData({ newResponse: e.detail.value }); },
  onNewActionSelect: function(e) {
    var idx = e.detail.value;
    this.setData({ newAction: this.data.actionOptions[idx] });
  },

  onAddDialogue: function() {
    var trigger = this.data.newTrigger.trim();
    var response = this.data.newResponse.trim();
    if (!trigger || !response) {
      wx.showToast({ title: '请输入触发词和回复', icon: 'none' });
      return;
    }
    var list = storage.addFixedDialogue({
      trigger: trigger,
      response: response,
      action: this.data.newAction
    });
    this.setData({ fixedDialogues: list, newTrigger: '', newResponse: '', newAction: '' });
    this._pushVoiceConfig();
    wx.showToast({ title: '已添加', icon: 'success' });
  },

  onDeleteDialogue: function(e) {
    var id = e.currentTarget.dataset.id;
    var list = storage.deleteFixedDialogue(id);
    this.setData({ fixedDialogues: list });
    this._pushVoiceConfig();
  },

  onImportPresets: function() {
    var current = storage.getFixedDialogues();
    var existing = {};
    for (var i = 0; i < current.length; i++) {
      existing[current[i].trigger] = true;
    }
    var added = 0;
    for (var j = 0; j < PRESET_DIALOGUES.length; j++) {
      if (!existing[PRESET_DIALOGUES[j].trigger]) {
        storage.addFixedDialogue(PRESET_DIALOGUES[j]);
        added++;
      }
    }
    this.setData({ fixedDialogues: storage.getFixedDialogues() });
    this._pushVoiceConfig();
    wx.showToast({ title: added > 0 ? '已导入' + added + '条' : '已全部存在', icon: 'none' });
  },

  // --- 高级设置 ---

  onLlmApiKeyInput: function(e) {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.llmApiKey = e.detail.value;
    this.setData({ voiceConfig: vc, onlineMode: !!e.detail.value });
    storage.saveVoiceConfig(vc);
    this._debouncePushVoiceConfig();
  },

  onLlmApiKeyConfirm: function() {
    this.setData({ onlineMode: !!this.data.voiceConfig.llmApiKey });
    this._pushVoiceConfig();
  },

  onLlmModelInput: function(e) {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.llmModel = e.detail.value;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._debouncePushVoiceConfig();
  },

  onLlmModelConfirm: function() {
    this._pushVoiceConfig();
  },

  onWebSearchChange: function(e) {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.webSearchEnabled = !!e.detail.value;
    this.setData({ voiceConfig: vc });
    storage.saveVoiceConfig(vc);
    this._pushVoiceConfig();
  },

  onTestLlmSearch: function() {
    if (!ros.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }
    if (!this.data.voiceConfig.llmApiKey) {
      wx.showToast({ title: '请先填写 LLM API Key', icon: 'none' });
      return;
    }
    this._pushVoiceConfig();
    this.setData({ llmTesting: true, llmStatus: { state: 'searching', message: '正在联网测试' } });
    ros.requestLlmTest('search');
  },

  onTestLlmModel: function() {
    if (!ros.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }
    if (!this.data.voiceConfig.llmApiKey || !this.data.voiceConfig.llmModel) {
      wx.showToast({ title: '请先填写 API Key 和模型 ID', icon: 'none' });
      return;
    }
    this._pushVoiceConfig();
    this.setData({
      llmTesting: true,
      llmStatus: { state: 'thinking', message: '正在验证模型' }
    });
    ros.requestLlmTest('model');
  },

  onTtsApiKeyInput: function(e) {
    var tc = Object.assign({}, this.data.ttsConfig);
    tc.ttsApiKey = e.detail.value;
    this.setData({ ttsConfig: tc, onlineTTS: !!e.detail.value });
    storage.saveTTSConfig(tc);
    this._debouncePushTTSConfig();
  },

  onTtsApiKeyConfirm: function() {
    this._pushTTSConfig();
  },

  // ============ 空操作 ============

  _noop: function() {
    // 用于 catchtouchmove 阻止事件冒泡到滚动容器
  },

  // ============ 配置推送 ============

  _debouncePushVoiceConfig: function() {
    if (this._voiceConfigTimer) {
      clearTimeout(this._voiceConfigTimer);
    }
    var self = this;
    this._voiceConfigTimer = setTimeout(function() {
      self._pushVoiceConfig();
    }, 500);
  },

  _debouncePushTTSConfig: function() {
    if (this._ttsConfigTimer) {
      clearTimeout(this._ttsConfigTimer);
    }
    var self = this;
    this._ttsConfigTimer = setTimeout(function() {
      self._pushTTSConfig();
    }, 500);
  },

  _pushVoiceConfig: function() {
    voiceRuntime.pushVoiceConfig();
  },

  _pushTTSConfig: function() {
    voiceRuntime.pushTTSConfig();
  },

  /** 推送当前导览地图的点位、路线、配置与建图起点。 */
  _pushWaypoints: function() {
    voiceRuntime.pushGuideContext();
  },

  /** 显示手势控制说明弹窗 */
  onShowGestureGuide: function() {
    this.setData({ showGestureGuide: true });
  },

  /** 关闭手势控制说明弹窗 */
  onHideGestureGuide: function() {
    this.setData({ showGestureGuide: false });
  },

  onModalContentTap: function() {},

  /** 关闭功能提示 */
  onHideTip: function() {
    this.setData({ activeTip: '' });
  }
});
