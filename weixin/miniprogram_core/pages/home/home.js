// pages/home/home.js
var ros = require('../../utils/rosbridge');
var storage = require('../../utils/storage');
var discovery = require('../../utils/discovery');
var voiceRuntime = require('../../utils/voiceRuntime');

var LISTENER_ID = 'home'; // 监听器唯一标识

Page({
  data: {
    connected: false,
    stateText: '未连接',
    scanning: false,
    devices: [],
    noDevice: false,
    battery: 0,
    voltage: '0.00',
    speed: '0.00',
    heading: '0.0',
    odomYaw: '0.0',
    statusBarHeight: 44,
    // 手动连接
    showManual: false,
    manualIp: '',
    // 连接中状态
    connecting: false,
    connectTarget: '',
    // 上次设备
    lastDevice: null,
    // 导航栏适配
    navHeight: 88,
    menuBtnRight: 110
  },

  onLoad: function() {
    var self = this;

    try {
      var sysInfo = wx.getWindowInfo();
      var menuBtn = wx.getMenuButtonBoundingClientRect();
      // 计算自定义导航栏高度：胶囊按钮底部 + 胶囊距状态栏的间距
      var navHeight = menuBtn.bottom + (menuBtn.top - sysInfo.statusBarHeight);
      this.setData({
        statusBarHeight: sysInfo.statusBarHeight || 44,
        navHeight: navHeight,
        menuBtnRight: sysInfo.windowWidth - menuBtn.left // 胶囊右侧到页面右边的距离
      });
    } catch(e) {
      this.setData({ statusBarHeight: 44, navHeight: 88, menuBtnRight: 110 });
    }

    // 加载上次设备
    var last = storage.getLastDevice();
    if (last && last.ip) {
      this.setData({ lastDevice: last });
    }

    // 注册连接状态变化回调
    ros.addStateListener(LISTENER_ID, function(s) {
      var connected = s === 'ready';
      self.setData({
        connected: connected,
        connecting: false,
        stateText: connected ? '已连接' : '未连接'
      });
      if (connected) {
        // 连接成功，保存设备
        storage.saveLastDevice({ ip: self.data.connectTarget || ros._url });
        // 连接后尝试启动基础节点（不等待，守护节点可能不存在）
        ros.launchNode('base');
        // 连接后立即从 globalData 刷新首页数据
        self._refreshFromGlobalData();
      }
    });

    // 注册数据监听器
    ros.addListener(LISTENER_ID, function(data) { self._onData(data); });

    discovery.setOnDeviceFound(function(device) {
      var list = self.data.devices.slice();
      var exists = false;
      for (var i = 0; i < list.length; i++) {
        if (list[i].ip === device.ip) { list[i] = device; exists = true; break; }
      }
      if (!exists) list.push(device);
      self.setData({ devices: list });
    });

    discovery.setOnScanComplete(function(list) {
      self.setData({ scanning: false, devices: list, noDevice: list.length === 0 });
    });
  },

  onShow: function() {
    // 确保监听器注册（切回首页时）
    var self = this;
    ros.addListener(LISTENER_ID, function(data) { self._onData(data); });

    this.setData({ connected: ros.connected });

    // 从 globalData 刷新数据（确保切页后首页信息是最新的）
    if (ros.connected) {
      this._refreshFromGlobalData();
    }

    if (typeof this.getTabBar === 'function' && this.getTabBar()) {
      this.getTabBar().setData({ selected: 0 });
    }
  },

  onHide: function() {
    // 移除监听器，避免后台处理
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
  },

  onUnload: function() {
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    this._disconnectSafely();
  },

  /** 从 globalData 刷新首页显示（确保切页回来时数据是最新的） */
  _refreshFromGlobalData: function() {
    var cs = getApp().globalData.carState;
    var h = ((cs.yaw * 180 / Math.PI % 360) + 360) % 360;
    this.setData({
      battery: cs.battery || 0,
      voltage: (cs.voltage || 0).toFixed(1),
      speed: Math.abs(cs.speed || 0).toFixed(2),
      heading: h.toFixed(1)
    });
  },

  onScan: function() {
    if (this.data.scanning) return;
    this.setData({ scanning: true, devices: [], noDevice: false });
    discovery.startScan(5000);
  },

  onDeviceSelect: function(e) {
    var self = this;
    var idx = e.currentTarget.dataset.index;
    var device = this.data.devices[idx];
    if (!device) return;
    this._connectDevice(device.ip, device.rosbridgePort || 9090);
  },

  /** 点击上次设备快速重连 */
  onReconnectLast: function() {
    var last = this.data.lastDevice;
    if (!last || !last.ip) return;
    this._connectDevice(last.ip, last.rosbridgePort || 9090);
  },

  /** 显示手动输入 */
  onShowManual: function() {
    this.setData({ showManual: true, manualIp: '' });
  },

  /** 隐藏手动输入 */
  onHideManual: function() {
    this.setData({ showManual: false });
  },

  /** 手动IP输入 */
  onIpInput: function(e) {
    this.setData({ manualIp: e.detail.value });
  },

  /** 手动连接 */
  onManualConnect: function() {
    var ip = (this.data.manualIp || '').trim();
    if (!ip) {
      wx.showToast({ title: '请输入 IP 地址', icon: 'none' });
      return;
    }
    // 简单校验 IP 格式
    var ipReg = /^\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}$/;
    if (!ipReg.test(ip)) {
      wx.showToast({ title: 'IP 格式不正确', icon: 'none' });
      return;
    }
    this.setData({ showManual: false });
    this._connectDevice(ip, 9090);
  },

  /** 通用连接方法 */
  _connectDevice: function(ip, port) {
    var self = this;
    // ros.connect 内部会自动处理旧连接的关闭
    var url = 'ws://' + ip + ':' + (port || 9090);
    this.setData({
      connecting: true,
      connectTarget: ip,
      noDevice: false
    });
    ros.connect(url);
    // 超时检测
    setTimeout(function() {
      if (!ros.connected && self.data.connecting) {
        self.setData({ connecting: false });
        ros.disconnect();
        wx.showToast({ title: '连接超时，请检查网络', icon: 'none', duration: 2500 });
      }
    }, 8000);
  },

  onDisconnect: function() {
    this._disconnectSafely();
    this.setData({
      connecting: false,
      battery: 0, voltage: '0.00', speed: '0.00',
      heading: '0.0', odomYaw: '0.0'
    });
  },

  _disconnectSafely: function() {
    var app = getApp();
    app.globalData.mapState = {
      loaded: false, mappingActive: false, mapName: '',
      localizationReady: false, sessionId: ''
    };
    app.globalData.navigating = false;
    app.globalData.guideStatus = { state: 'idle', index: 0, total: 0, waypointName: '' };
    if (ros.clearNavigationCache) ros.clearNavigationCache();
    if (ros.clearVoiceChatCache) ros.clearVoiceChatCache();
    if (!ros.connected) {
      ros.disconnect();
      return;
    }
    voiceRuntime.clearGuideContext();
    var finished = false;
    var disconnect = function() {
      if (finished) return;
      finished = true;
      ros.disconnect();
    };
    ros.stopAllRobotFunctions(disconnect);
    setTimeout(disconnect, 500);
  },

  _onData: function(data) {
    var app = getApp();
    switch (data.type) {
      case 'odom':
        var headingDeg = ((data.yaw * 180 / Math.PI % 360) + 360) % 360;
        this.setData({
          speed: Math.abs(data.vx).toFixed(2),
          heading: headingDeg.toFixed(1)
        });
        app.globalData.carState.x = data.x;
        app.globalData.carState.y = data.y;
        app.globalData.carState.yaw = data.yaw;
        app.globalData.carState.speed = Math.abs(data.vx);
        break;
      case 'battery':
        this.setData({ battery: Math.round(data.percent), voltage: data.voltage.toFixed(1) });
        app.globalData.carState.battery = Math.round(data.percent);
        app.globalData.carState.voltage = data.voltage;
        break;
      case 'imu':
        var h = ((data.yaw * 180 / Math.PI % 360) + 360) % 360;
        this.setData({ heading: h.toFixed(1) });
        break;
    }
  },

  onBeep: function() {
    if (!ros.connected) { wx.showToast({ title: '请先连接', icon: 'none' }); return; }
    ros.sendBeep();
  },

  onEmergencyStop: function() {
    if (!ros.connected) return;
    ros.emergencyStop();
  }
});
