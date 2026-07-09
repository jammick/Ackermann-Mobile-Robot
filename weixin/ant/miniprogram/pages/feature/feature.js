// pages/feature/feature.js
var ros = require('../../utils/rosbridge');
var storage = require('../../utils/storage');

var LISTENER_ID = 'feature';

// 快捷功能（不含语音，语音在主面板）
var QUICK_FEATURES = [
  { key: 'follow',  icon: '🚶', name: '人体跟随', service: 'follow', tip: '站在摄像头前，小车会自动跟随' },
  { key: 'gesture', icon: '🤚', name: '手势控制', service: 'gesture', tip: '在摄像头前比出手势即可控制' },
  { key: 'vision',  icon: '📷', name: '视觉识别', service: 'vision', tip: '功能开发中', dev: true }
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
  { trigger: '你叫什么', response: '我是R3 PLUS智能小车，你的专属助手！', action: '' },
  { trigger: '停车', response: '好的，已停车', action: 'stop' }
];

Page({
  data: {
    connected: false,
    // 快捷功能
    quickFeatures: [],
    // 语音状态
    voiceActive: false,
    voiceState: '',    // 'wakeup' / 'active' / ''
    voiceLoading: false,
    chatRecords: [],
    // 弹窗
    showGestureGuide: false,
    gestureGuide: GESTURE_GUIDE,
    activeTip: '',     // 当前启动功能的提示
    // 在线/离线模式
    onlineMode: false, // 是否有 LLM API Key（在线模式）
    onlineTTS: false,  // 是否有 TTS API Key（在线语音合成）
    // 设置 Tab
    settingsTab: 'voice',
    // 语音交互配置
    voiceConfig: {
      personality: 'friendly',
      language: 'zh',
      llmApiKey: '',
      llmModel: 'doubao-seed-evolving',
      cmdDuration: 2.0,
      vx: 0.3,
      wz: 0.5,
      wakeupEnabled: true,
      wakeupWord: '你好小车'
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
    actionOptions: ['', 'stop', 'follow', 'navigation', 'slam', 'gesture', 'navigate'],
    actionLabels: { '': '无动作', 'stop': '停车', 'follow': '跟随', 'navigation': '导航', 'slam': '建图', 'gesture': '手势', 'navigate': '导航到点位' },
    // 导航栏适配
    navHeight: 88,
    menuBtnRight: 110
  },

  // 防抖定时器
  _voiceConfigTimer: null,
  _ttsConfigTimer: null,
  _voiceConfigPushNeeded: false,  // 是否需要在 voice 节点就绪后推送配置

  onLoad: function() {
    this._initQuickFeatures();
    this._loadSettings();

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

    ros.addStateListener(LISTENER_ID, function(s) {
      self.setData({ connected: s === 'ready' });
    });

    ros.addListener(LISTENER_ID, function(data) {
      if (data.type === 'feature_status') {
        self._handleFeatureStatus(data.data);
      }
      if (data.type === 'tts_text') {
        self._handleTtsText(data.data);
      }
      if (data.type === 'asr_text') {
        self._handleAsrText(data.data);
      }
    });

    if (typeof this.getTabBar === 'function' && this.getTabBar()) {
      this.getTabBar().setData({ selected: 3 });
    }

    if (ros.connected) {
      ros.subscribeFeatureStatus();
      ros.subscribeTtsText();
      ros.subscribeAsrText();
    }

    this._restoreFeatureStates();
  },

  onHide: function() {
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeFeatureStatus();
    ros.unsubscribeTtsText();
    ros.unsubscribeAsrText();
  },

  onUnload: function() {
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
  },

  // ============ 快捷功能初始化 ============

  _initQuickFeatures: function() {
    var states = storage.getFeatureStates();
    var list = [];
    for (var i = 0; i < QUICK_FEATURES.length; i++) {
      var f = QUICK_FEATURES[i];
      list.push({
        key: f.key, icon: f.icon, name: f.name,
        service: f.service, active: states[f.key] || false
      });
    }
    this.setData({ quickFeatures: list });
  },

  _restoreFeatureStates: function() {
    var states = storage.getFeatureStates();
    var list = this.data.quickFeatures.slice();
    for (var i = 0; i < list.length; i++) {
      list[i].active = states[list[i].key] || false;
    }
    this.setData({
      quickFeatures: list,
      voiceActive: states.voice || false,
      voiceState: states.voice ? 'wakeup' : ''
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

    // 更新快捷功能
    var list = this.data.quickFeatures.slice();
    for (var j = 0; j < list.length; j++) {
      if (updates.hasOwnProperty(list[j].key)) {
        list[j].active = (updates[list[j].key] === 'active' || updates[list[j].key] === 'wakeup');
        storage.updateFeatureState(list[j].key, list[j].active);
      }
    }

    // 语音状态
    var voiceState = '';
    if (updates.voice === 'wakeup') {
      voiceState = 'wakeup';
    } else if (updates.voice === 'active') {
      voiceState = 'active';
    }

    this.setData({
      quickFeatures: list,
      voiceActive: !!updates.voice && updates.voice !== 'idle',
      voiceLoading: false,
      voiceState: voiceState
    });

    // 当 voice 节点首次出现在 feature_status 中，说明节点已就绪
    // 此时推送配置（解决启动后节点未就绪时推送丢失的问题）
    if (updates.voice && updates.voice !== 'idle' && this._voiceConfigPushNeeded) {
      this._voiceConfigPushNeeded = false;
      var self = this;
      // 延迟500ms再推，确保订阅完全就绪
      setTimeout(function() {
        self._pushVoiceConfig();
        self._pushTTSConfig();
        self._pushWaypoints();
        // 2秒后再推一次确保可靠
        setTimeout(function() {
          self._pushVoiceConfig();
          self._pushTTSConfig();
          self._pushWaypoints();
        }, 2000);
      }, 500);
    }
  },

  _handleTtsText: function(text) {
    if (!text) return;
    var records = this.data.chatRecords.slice();
    records.push({ type: 'bot', text: text, time: this._shortTime() });
    if (records.length > 10) records = records.slice(records.length - 10);
    this.setData({ chatRecords: records });
  },

  _handleAsrText: function(text) {
    if (!text) return;
    var records = this.data.chatRecords.slice();
    records.push({ type: 'user', text: text, time: this._shortTime() });
    if (records.length > 10) records = records.slice(records.length - 10);
    this.setData({ chatRecords: records });
  },

  _shortTime: function() {
    var d = new Date();
    return (d.getHours() < 10 ? '0' : '') + d.getHours() + ':' +
           (d.getMinutes() < 10 ? '0' : '') + d.getMinutes();
  },

  // ============ 语音交互开关 ============

  onToggleVoice: function() {
    var self = this;
    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }
    if (this.data.voiceLoading) return;

    this.setData({ voiceLoading: true });

    if (this.data.voiceActive) {
      // 停止语音（follow/gesture可与voice共存，不停止它们）
      ros.stopFeature('voice', function(res) {
        var ok = res && res.values && res.values.success;
        self.setData({
          voiceActive: false,
          voiceLoading: false,
          voiceState: '',
          chatRecords: []
        });
        storage.updateFeatureState('voice', false);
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
          self.setData({ voiceLoading: false });
          return;
        }
        ros.startFeature('voice', function(res) {
          var ok = res && res.values && res.values.success;
          self.setData({
            voiceActive: true,
            voiceLoading: false,
            voiceState: 'wakeup'
          });
          storage.updateFeatureState('voice', true);
          if (ok) {
            wx.showToast({ title: '语音已启动', icon: 'success' });
          } else {
            wx.showToast({ title: '启动指令已发送，请确认小车端r3plus_manager在运行', icon: 'none', duration: 3000 });
          }

          // 标记需要推送配置，等 voice 节点就绪后（收到 feature_status）再推送
          // 这样避免了节点未就绪时推送丢失的问题（唤醒词设置等）
          self._voiceConfigPushNeeded = true;

          // 同时也立即推送一次（以防节点已经就绪）
          self._pushVoiceConfig();
          self._pushTTSConfig();
          self._pushWaypoints();
        });
      });
    }
  },

  // ============ 快捷功能开关 ============

  onToggleQuickFeature: function(e) {
    var self = this;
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

    if (feature.active) {
      // 停止
      list[idx].active = false;
      storage.updateFeatureState(key, false);
      self.setData({ quickFeatures: list, activeTip: '' });
      ros.stopFeature(feature.service, function(res) {
        var ok = res && res.values && res.values.success;
        if (ok) {
          wx.showToast({ title: '已停止', icon: 'success' });
        } else {
          wx.showToast({ title: '停止指令已发送', icon: 'none' });
        }
      });
    } else {
      // 视觉识别开发中提示
      if (feature.dev) {
        wx.showToast({ title: '视觉识别功能开发中', icon: 'none', duration: 2000 });
        return;
      }
      // 检查冲突
      this._checkConflict(key, function(allowed) {
        if (!allowed) return;
        ros.startFeature(feature.service, function(res) {
          var ok = res && res.values && res.values.success;
          list[idx].active = true;
          storage.updateFeatureState(key, true);
          // 显示功能提示
          var tip = feature.tip || '';
          self.setData({ quickFeatures: list, activeTip: tip });
          if (ok) {
            wx.showToast({ title: '已启动', icon: 'success' });
          } else {
            wx.showToast({ title: '启动指令已发送', icon: 'none', duration: 2000 });
          }
        });
      });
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
    var mutualExclusive = ['follow', 'gesture'];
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
      llmModel: 'doubao-seed-evolving', cmdDuration: 2.0, vx: 0.3, wz: 0.5,
      wakeupEnabled: true, wakeupWord: '你好小车'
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
    this.setData({ settingsTab: e.currentTarget.dataset.tab });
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

  onWakeupToggle: function() {
    var vc = Object.assign({}, this.data.voiceConfig);
    vc.wakeupEnabled = !vc.wakeupEnabled;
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
    if (!ros.connected) return;
    var vc = this.data.voiceConfig;
    var fd = storage.getFixedDialogues();
    var config = {
      personality: vc.personality || 'friendly',
      language: vc.language || 'zh',
      cmd_duration: (vc.cmdDuration !== undefined && vc.cmdDuration !== null) ? vc.cmdDuration : 2.0,
      vx: (vc.vx !== undefined && vc.vx !== null) ? vc.vx : 0.3,
      wz: (vc.wz !== undefined && vc.wz !== null) ? vc.wz : 0.5,
      wakeup_enabled: (vc.wakeupEnabled !== undefined && vc.wakeupEnabled !== null) ? vc.wakeupEnabled : true,
      wakeup_word: vc.wakeupWord || '你好小车',
      fixed_dialogues: fd || []
    };
    // 只有用户填写了 API Key 才推送，避免空字符串覆盖 launch 文件里的默认值
    if (vc.llmApiKey) {
      config.llm_api_key = vc.llmApiKey;
    }
    if (vc.llmModel) {
      config.llm_model = vc.llmModel;
    }
    ros.publishVoiceConfig(config);
  },

  _pushTTSConfig: function() {
    if (!ros.connected) return;
    var tc = this.data.ttsConfig;
    var config = {
      speaker: VOICE_MAP[tc.speaker] || tc.speaker || 'zh_female_vv_uranus_bigtts',
      speed: (tc.speed !== undefined && tc.speed !== null) ? tc.speed : 0,
      volume: (tc.volume !== undefined && tc.volume !== null) ? tc.volume : 0
    };
    // 只有用户填写了 TTS API Key 才推送，避免空字符串覆盖默认值
    if (tc.ttsApiKey) {
      config.api_key = tc.ttsApiKey;
    }
    ros.publishTTSConfig(config);
  },

  /** 推送点位列表到 /waypoints 话题（仅推送当前地图的点位） */
  _pushWaypoints: function() {
    if (!ros.connected) return;
    var currentMap = storage.getLastMap();
    var waypoints = storage.getWaypoints(currentMap || undefined);
    // 只发送必要字段：name, x, y, yaw
    var simplified = [];
    for (var i = 0; i < waypoints.length; i++) {
      var wp = waypoints[i];
      simplified.push({
        name: wp.name || '',
        x: wp.x || 0,
        y: wp.y || 0,
        yaw: wp.yaw || 0
      });
    }
    ros.publishWaypoints(simplified);
  },

  /** 显示手势控制说明弹窗 */
  onShowGestureGuide: function() {
    this.setData({ showGestureGuide: true });
  },

  /** 关闭手势控制说明弹窗 */
  onHideGestureGuide: function() {
    this.setData({ showGestureGuide: false });
  },

  /** 关闭功能提示 */
  onHideTip: function() {
    this.setData({ activeTip: '' });
  }
});
