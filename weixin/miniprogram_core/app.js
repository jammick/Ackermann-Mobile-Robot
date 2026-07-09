// app.js
App({
  onLaunch: function() {
    this.globalData = {
      carState: { battery: 0, voltage: 0, speed: 0, heading: 0, steerAngle: 0, x: 0, y: 0, yaw: 0, mapX: null, mapY: null, mapYaw: null },
      carParams: { wheelbase: 0.1433, maxSpeed: 1.5, maxSteerAngle: 30 },
      speedLevels: [0.3, 0.8, 1.5],
      // 地图相关状态
      mapState: { loaded: false, mappingActive: false, mapName: '' },
      // 导航状态（跨页面共享）
      navigating: false,
      // 功能状态
      featureStates: { follow: false, gesture: false, voice: false, vision: false }
    };
    this._loadSettings();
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
    // 小程序进入后台 → 主动断开连接，释放小车端 rosbridge 资源
    // 避免 WebSocket 残留连接导致其他设备（如平板）无法连接
    var ros = require('./utils/rosbridge');
    if (ros.connected) {
      ros.emergencyStop();   // 先停车，确保安全
      ros.disconnect();       // 断开 WebSocket，释放小车端资源
    }
  },

  onShow: function() {
    // 小程序回到前台 → 如果有页面监听器在等待数据，自动重连
    var ros = require('./utils/rosbridge');
    if (!ros.connected) {
      var hasListeners = Object.keys(ros._listeners).length > 0 ||
                         Object.keys(ros._stateListeners).length > 0;
      if (hasListeners) {
        ros.connect();
      }
    }
  },

  saveSettings: function() {
    try { wx.setStorageSync('carParams', this.globalData.carParams); } catch (e) {}
  },

  globalData: {}
});
