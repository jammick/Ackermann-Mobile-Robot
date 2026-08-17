// pages/control/control.js
var ros = require('../../utils/rosbridge');
var ackermann = require('../../utils/ackermann');

var SEND_INTERVAL = 80;
var LISTENER_ID = 'control'; // 监听器唯一标识

Page({
  data: {
    connected: false,
    controlMode: 'joystick',
    speedLevelIndex: 0,
    currentSpeedLimit: 0.3,
    currentVx: '0.00',
    currentSteer: '0.0',
    dpadActive: '',
    baseReady: false,
    baseStatus: '等待连接',
    navHeight: 88,
    menuBtnRight: 110
  },

  _lastSendTime: 0,
  _dpadTimer: null,
  _navigationActive: false, // 是否有导航目标在执行
  _pendingMotion: null,
  _manualTakeoverActive: false,
  _ensureBaseGeneration: 0,
  _pageVisible: false,

  onLoad: function() {
    var app = getApp();
    var idx = wx.getStorageSync('speedLevel') || 0;
    this.setData({
      speedLevelIndex: idx,
      currentSpeedLimit: app.globalData.speedLevels[idx],
      controlMode: wx.getStorageSync('controlMode') || 'joystick'
    });

    try {
      var sysInfo = wx.getWindowInfo();
      var menuBtn = wx.getMenuButtonBoundingClientRect();
      var navHeight = menuBtn.bottom + (menuBtn.top - sysInfo.statusBarHeight);
      this.setData({
        statusBarHeight: sysInfo.statusBarHeight || 44,
        navHeight: navHeight,
        menuBtnRight: sysInfo.windowWidth - menuBtn.left
      });
    } catch(e) {
      this.setData({ navHeight: 88, menuBtnRight: 110 });
    }
  },

  onShow: function() {
    var self = this;
    this._pageVisible = true;
    this.setData({
      connected: ros.connected,
      baseReady: ros.connected,
      baseStatus: ros.connected ? '底盘可控制' : '等待连接'
    });

    // 🔧 从 globalData 读取导航状态（跨页面同步）
    this._navigationActive = getApp().globalData.navigating || false;

    // 🔧 如果正在导航，订阅 navStatus 以检测导航完成
    if (this._navigationActive && ros.connected) {
      ros.subscribeNavStatus();
    }

    ros.addStateListener(LISTENER_ID, function(s) {
      var connected = s === 'ready';
      self.setData({
        connected: connected,
        baseReady: connected,
        baseStatus: connected ? '底盘可控制' : '等待连接'
      });
      if (connected) self._ensureBase(0);
    });

    // 注册数据监听器（多监听器模式）
    ros.addListener(LISTENER_ID, function(data) {
      if (data.type === 'nav_status') {
        // 🔧 导航完成/失败时更新本地状态
        if (data.done) {
          self._navigationActive = false;
          getApp().globalData.navigating = false;
          ros.unsubscribeNavStatus();
        }
      }
    });

    if (typeof this.getTabBar === 'function' && this.getTabBar()) {
      this.getTabBar().setData({ selected: 1 });
    }
    if (ros.connected) this._ensureBase(0);
  },

  onHide: function() {
    this._pageVisible = false;
    this._ensureBaseGeneration++;
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeNavStatus();
    this._stop();
  },

  onUnload: function() {
    this._pageVisible = false;
    this._ensureBaseGeneration++;
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeNavStatus();
    this._stop();
  },

  // 摇杆
  onJoystickChange: function(e) {
    if (!this.data.connected) return;
    var x = e.detail.x, y = e.detail.y;

    // 摇杆归零（松手）→ 发送停车 + 通知用户控制结束
    if (Math.abs(x) < 0.01 && Math.abs(y) < 0.01) {
      this._stop();
      this.setData({ currentVx: '0.00', currentSteer: '0.0' });
      return;
    }

    var app = getApp();
    var p = {
      wheelbase: app.globalData.carParams.wheelbase,
      maxSpeed: app.globalData.carParams.maxSpeed,
      maxSteerAngle: app.globalData.carParams.maxSteerAngle,
      currentSpeedLimit: this.data.currentSpeedLimit
    };
    var m = ackermann.joystickToMotion(x, y, p);
    this.setData({ currentVx: m.vx.toFixed(2), currentSteer: m.steer.toFixed(1) });
    this._throttled(m.vx, m.steer, m.omega);
  },

  // 方向键
  onDpadDown: function(e) {
    if (!this.data.connected) return;
    var dir = e.currentTarget.dataset.dir;
    this.setData({ dpadActive: dir });
    var m = ackermann.dpadToMotion(dir, this.data.currentSpeedLimit);
    this.setData({ currentVx: m.vx.toFixed(2), currentSteer: m.steer.toFixed(1) });
    var self = this;
    this._requestMotion(m.vx, m.steer, m.omega);
    clearInterval(this._dpadTimer);
    this._dpadTimer = setInterval(function() {
      self._requestMotion(m.vx, m.steer, m.omega);
    }, SEND_INTERVAL);
  },

  onDpadUp: function() {
    this.setData({ dpadActive: '' });
    clearInterval(this._dpadTimer);
    this._stop();
  },

  // 速度档位
  onSpeedLow: function() {
    this.setData({ speedLevelIndex: 0, currentSpeedLimit: 0.3 });
    wx.setStorageSync('speedLevel', 0);
  },
  onSpeedMid: function() {
    this.setData({ speedLevelIndex: 1, currentSpeedLimit: 0.8 });
    wx.setStorageSync('speedLevel', 1);
  },
  onSpeedHigh: function() {
    this.setData({ speedLevelIndex: 2, currentSpeedLimit: 1.5 });
    wx.setStorageSync('speedLevel', 2);
  },

  // 模式切换
  onModeToggle: function() {
    var m = this.data.controlMode === 'joystick' ? 'dpad' : 'joystick';
    this.setData({ controlMode: m });
    wx.setStorageSync('controlMode', m);
  },

  // 紧急停车
  onEmergencyStop: function() {
    this._stop();
    if (ros.connected) ros.emergencyStop();
  },

  /** 手动控制时取消导航目标 */
  _cancelNavigationIfActive: function() {
    if (this._navigationActive) {
      ros.cancelNavigation();
      this._navigationActive = false;
      getApp().globalData.navigating = false;
    }
  },

  _ensureBase: function(attempt) {
    if (!this._pageVisible || !ros.connected) return;
    var self = this;
    this.setData({ baseReady: true, baseStatus: '底盘可控制' });
    ros.ensureBase(function(res) {
      if (!self._pageVisible || !ros.connected) return;
      var values = res && (res.values || res);
      var success = !!(values && values.success);
      if (success) {
        self.setData({ baseReady: true, baseStatus: '底盘已就绪' });
        var pending = self._pendingMotion;
        self._pendingMotion = null;
        if (pending) {
          ros.sendMotion(pending.vx, pending.steer, pending.omega);
        }
        return;
      }
      if (attempt < 1) {
        setTimeout(function() {
          if (self._pageVisible && ros.connected) self._ensureBase(attempt + 1);
        }, 1000);
        return;
      }
      self.setData({ baseReady: true, baseStatus: '底盘可控制' });
    });
  },

  _activateManualTakeover: function() {
    if (this._manualTakeoverActive) return;
    this._manualTakeoverActive = true;
    ros.publishUserControl('active');
    ros.stopFeature('follow');
    ros.stopFeature('gesture');
    this._cancelNavigationIfActive();
  },

  _requestMotion: function(vx, steer, omega) {
    if (!ros.connected) return;
    // Touch/joystick release events also pass through this method with zero
    // values. They must not repeatedly stop follow and gesture modes.
    if (Math.abs(vx) > 0.01 || Math.abs(omega) > 0.02) {
      this._activateManualTakeover();
    }
    ros.sendMotion(vx, steer, omega);
  },

  _throttled: function(vx, steer, omega) {
    var now = Date.now();
    if (now - this._lastSendTime < SEND_INTERVAL) return;
    this._lastSendTime = now;
    this._requestMotion(vx, steer, omega);
  },

  _stop: function() {
    clearInterval(this._dpadTimer);
    this._pendingMotion = null;
    this._manualTakeoverActive = false;
    if (ros.connected) {
      ros.emergencyStop();
      // 通知语音节点：用户停止手动控制，语音运动指令可以恢复
      ros.publishUserControl('idle');
    }
    this.setData({ currentVx: '0.00', currentSteer: '0.0', dpadActive: '' });
  }
});
