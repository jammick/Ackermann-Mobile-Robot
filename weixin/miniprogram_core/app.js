// app.js
App({
  onLaunch: function() {
    var storage = require('./utils/storage');
    var ros = require('./utils/rosbridge');
    var voiceRuntime = require('./utils/voiceRuntime');
    storage.migrateData();
    ros.clearVoiceChatCache();
    this._appSessionId = 'app_' + Date.now() + '_' + Math.floor(Math.random() * 100000);
    voiceRuntime.setSessionId(this._appSessionId);
    this._foreground = true;
    this._voiceRestoreGeneration = 0;
    this._voiceRestoreConnectionId = -1;
    this._voiceRestoreInFlightId = -1;
    this._voiceConfigTimers = [];
    this.globalData = {
      carState: {
        battery: 0, voltage: 0, speed: 0, heading: 0, steerAngle: 0,
        x: 0, y: 0, yaw: 0,
        mapX: null, mapY: null, mapYaw: null, mapPoseAt: 0,
        mapToOdom: null
      },
      carParams: { wheelbase: 0.1433, maxSpeed: 1.5, maxSteerAngle: 30 },
      speedLevels: [0.3, 0.8, 1.5],
      // 地图相关状态
      mapState: {
        loaded: false, mappingActive: false, mapName: '',
        localizationReady: false, sessionId: ''
      },
      // 导航状态（跨页面共享）
      navigating: false,
      guideStatus: { state: 'idle', index: 0, total: 0, waypointName: '' },
      pendingMapAction: null,
      // 功能状态
      featureStates: { follow: false, gesture: false, voice: false, vision: false }
    };
    this._loadSettings();
    var self = this;
    ros.subscribeConversation('_app_conversation_cache');
    // Keep the legacy text topics as a fallback. rosbridge merges them into
    // the same conversation cache and removes duplicates.
    ros.subscribeAsrText();
    ros.subscribeTtsText();
    ros.subscribeAudioStatus('_app_audio_status');
    ros.addStateListener('_app_voice_restore', function(state) {
      if (state === 'ready') {
        if (self._foreground) {
          ros.publishClientLifecycle(
            'foreground', 0, self._appSessionId);
        }
        self._restoreVoiceAfterConnect(voiceRuntime);
      } else if (state === 'disconnected') {
        self._voiceRestoreGeneration++;
        self._clearVoiceConfigSync();
        self._voiceRestoreConnectionId = -1;
        self._voiceRestoreInFlightId = -1;
        self.globalData.mapState = {
          loaded: false, mappingActive: false, mapName: '',
          localizationReady: false, sessionId: ''
        };
        self.globalData.navigating = false;
        self.globalData.guideStatus = { state: 'idle', index: 0, total: 0, waypointName: '' };
        ros.clearNavigationCache();
      }
    });
  },

  _restoreVoiceAfterConnect: function(voiceRuntime) {
    var ros = require('./utils/rosbridge');
    var storage = require('./utils/storage');
    if (!this._foreground || !ros.connected) return;
    if (this._voiceRestoreConnectionId === ros._connectId) return;
    if (this._voiceRestoreInFlightId === ros._connectId) return;
    var preference = storage.getVoicePreference();
    if (!preference.enabled) return;

    var self = this;
    this._voiceRestoreInFlightId = ros._connectId;
    var generation = ++this._voiceRestoreGeneration;
    this._voiceRestoreConnectionId = ros._connectId;
    this.globalData.featureStates.voice = true;
    this._beginVoiceConfigSync(voiceRuntime, ros._connectId);
    ros.startFeature('voice', function(res) {
      if (generation !== self._voiceRestoreGeneration || !self._foreground || !ros.connected ||
          !storage.getVoicePreference().enabled) return;
      self._voiceRestoreInFlightId = -1;
      var values = res && (res.values || res);
      if (values && values.success === false) {
        self.globalData.featureStates.voice = false;
      }
    });
  },

  _clearVoiceConfigSync: function() {
    var timers = this._voiceConfigTimers || [];
    for (var i = 0; i < timers.length; i++) clearTimeout(timers[i]);
    this._voiceConfigTimers = [];
  },

  _beginVoiceConfigSync: function(voiceRuntime, connectionId) {
    var ros = require('./utils/rosbridge');
    var storage = require('./utils/storage');
    if (!ros.connected || !storage.getVoicePreference().enabled) return;
    this._clearVoiceConfigSync();
    var self = this;
    var configId = voiceRuntime.beginConfigSync();
    function push() {
      if (connectionId !== ros._connectId || !ros.connected ||
          !storage.getVoicePreference().enabled) return;
      voiceRuntime.pushAll(configId);
    }
    push();
    this._voiceConfigTimers = [
      setTimeout(push, 1500),
      setTimeout(push, 3500)
    ];
  },

  _loadSettings: function() {
    try {
      var params = wx.getStorageSync('carParams');
      if (params) {
        this.globalData.carParams.wheelbase = params.wheelbase || 0.1433;
        this.globalData.carParams.maxSpeed = params.maxSpeed || 1.5;
        this.globalData.carParams.maxSteerAngle = params.maxSteerAngle || 30;
      }
    } catch (e) {}
  },

  onHide: function() {
    // Backgrounding is not a disconnect. Keep the socket and robot features alive.
    this._foreground = false;
  },

  onShow: function() {
    var ros = require('./utils/rosbridge');
    this._foreground = true;
    if (ros.connected) {
      ros.publishClientLifecycle(
        'foreground', 0, this._appSessionId);
      this._restoreVoiceAfterConnect(require('./utils/voiceRuntime'));
    } else {
      ros.resumeConnection();
    }
  },

  saveSettings: function() {
    try { wx.setStorageSync('carParams', this.globalData.carParams); } catch (e) {}
  },

  globalData: {}
});
