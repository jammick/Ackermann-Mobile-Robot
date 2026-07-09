// pages/map/map.js
var ros = require('../../utils/rosbridge');
var storage = require('../../utils/storage');
var MapRenderer = require('../../utils/mapRenderer');
var ackermann = require('../../utils/ackermann');

var MAPPING_SPEED = 0.3; // 建图模式默认低速
var LISTENER_ID = 'map'; // 监听器唯一标识

Page({
  data: {
    connected: false,
    // 模式：nav=导航, mapping=建图
    mode: 'nav',
    modeLabel: '导航模式',
    mappingActive: false,
    // 当前加载的地图名（ROS端文件名，如 map_xxx）
    currentMapName: null,
    // 地图状态
    mapLoaded: false,
    mapInfo: '',
    mapUpdateCount: 0,
    // 当前位置
    currentX: '0.00',
    currentY: '0.00',
    currentYaw: '0.0',
    // 点位
    waypoints: [],
    showAdd: false,
    showWaypointList: false,
    newName: '',
    icons: ['📍', '🏠', '⚡', '🎯', '🅿️', '📌'],
    selectedIcon: '📍',
    // 地图列表
    mapList: [],
    showMapPicker: false,
    // 保存地图弹窗
    showSaveMap: false,
    newMapName: '',
    followCar: false,
    // 导航状态
    navigating: false,  // 是否正在导航中
    // 导航栏适配
    navHeight: 88,
    menuBtnRight: 110
  },

  _renderer: null,
  _canvas: null,
  _offscreen: null,
  _mapSubscribed: false,
  _pendingWaypointPos: null,
  _mappingLastSend: 0,
  _offscreenRetryCount: 0,
  _canvasReady: false,
  _navTimeout: null,  // 导航超时定时器
  _poseSaveInterval: null,  // 导航中定期保存位姿定时器

  onLoad: function() {
    this._renderer = new MapRenderer();
    this._loadWaypoints();
    this._loadMapList();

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
    this._loadWaypoints();
    this._loadMapList();

    // TabBar 高亮
    if (typeof this.getTabBar === 'function' && this.getTabBar()) {
      this.getTabBar().setData({ selected: 2 });
    }

    // 从 globalData 读取最新位置（确保切页后数据不丢失）
    var cs = getApp().globalData.carState;
    this.setData({
      currentX: (cs.x || 0).toFixed(2),
      currentY: (cs.y || 0).toFixed(2),
      currentYaw: ((cs.yaw || 0) * 180 / Math.PI).toFixed(1)
    });

    // 更新渲染器中的小车位置
    if (this._renderer) {
      this._renderer.updateCarPose(cs.x || 0, cs.y || 0, cs.yaw || 0);
    }

    // 注册数据监听器（多监听器模式，不会覆盖其他页面的回调）
    ros.addListener(LISTENER_ID, function(data) { self._onData(data); });
    ros.addStateListener(LISTENER_ID, function(s) {
      self.setData({ connected: s === 'ready' });
    });

    // 订阅地图
    if (ros.connected && !this._mapSubscribed) {
      this._subscribeMap();
    }
    // 订阅 AMCL 位姿（Nav2 运行时获取 map 帧精确位置）
    if (ros.connected) {
      ros.subscribeAmclPose();
    }
    // 🔧 恢复导航路径订阅（onHide 会取消，切页回来需重新订阅）
    if (ros.connected && this.data.mapLoaded) {
      ros.subscribePlan();
      ros.subscribeNavStatus();
    }

    // 主动初始化 Canvas（不依赖 bindready）
    this._initCanvasIfNeeded();

    // 🔧 切页返回时：如果渲染器有地图数据，触发重绘恢复显示
    if (this._renderer && this._renderer._mapData && this._canvasReady) {
      this._renderer._requestRender();
    }
  },

  onHide: function() {
    // 🔧 导航中保留数据监听器和 navStatus 订阅 — 页面隐藏后仍需检测导航完成
    // 同时保留 _navTimeout 作为兜底（不清除）
    if (!this.data.navigating) {
      ros.removeListener(LISTENER_ID);
      ros.removeStateListener(LISTENER_ID);
      ros.unsubscribeNavStatus();
      clearTimeout(this._navTimeout);
      this._navTimeout = null;
      clearInterval(this._poseSaveInterval);
      this._poseSaveInterval = null;
    }
    // 取消 AMCL 订阅
    ros.unsubscribeAmclPose();
    // 取消规划路径订阅
    ros.unsubscribePlan();
    // 清理地图加载超时定时器
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    if (ros.connected && this.data.mappingActive) {
      ros.emergencyStop();
    }
  },

  onUnload: function() {
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeAmclPose();
    ros.unsubscribePlan();
    ros.unsubscribeNavStatus();
    // 清理超时定时器
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    clearTimeout(this._navTimeout);
    this._navTimeout = null;
    clearInterval(this._poseSaveInterval);
    this._poseSaveInterval = null;
    if (this._mapSubscribed) {
      ros.unsubscribeMap();
      this._mapSubscribed = false;
    }
  },

  // ============ Canvas 初始化 ============

  onCanvasReady: function() {
    var self = this;
    var query = this.createSelectorQuery();
    query.select('#mapCanvas')
      .fields({ node: true, size: true })
      .exec(function(res) {
        if (!res || !res[0] || !res[0].node) {
          console.warn('[map] mapCanvas not found');
          return;
        }
        var canvas = res[0].node;
        var ctx = canvas.getContext('2d');
        var dpr = wx.getWindowInfo().pixelRatio || 2;

        // 记录逻辑尺寸（CSS 像素）
        var logicalW = res[0].width;
        var logicalH = res[0].height;

        // 设置 Canvas 物理尺寸
        canvas.width = logicalW * dpr;
        canvas.height = logicalH * dpr;

        self._canvas = canvas;
        // 传入逻辑尺寸和 DPR，不再使用 ctx.scale
        self._renderer.init(canvas, logicalW, logicalH, dpr);
        self._canvasReady = true;

        // 主 Canvas 就绪后，主动初始化离屏 Canvas（不依赖 bindready）
        self._initOffscreenWithRetry();
      });
  },

  /** 离屏 Canvas 初始化（bindready 触发时调用） */
  onOffscreenReady: function() {
    this._initOffscreen();
  },

  /** 离屏 Canvas 初始化实现 */
  _initOffscreen: function() {
    if (this._offscreen) return; // 已初始化
    var self = this;
    var query = this.createSelectorQuery();
    query.select('#offscreenCanvas')
      .fields({ node: true, size: true })
      .exec(function(res) {
        if (!res || !res[0] || !res[0].node) {
          console.warn('[map] offscreenCanvas not found');
          return;
        }
        var offscreen = res[0].node;
        self._offscreen = offscreen;
        self._renderer.setOffscreen(offscreen);
        self._offscreenRetryCount = 0; // 重置重试计数
      });
  },

  /** 带重试的离屏 Canvas 初始化 */
  _initOffscreenWithRetry: function() {
    if (this._offscreen) return; // 已初始化
    this._offscreenRetryCount = this._offscreenRetryCount || 0;
    if (this._offscreenRetryCount >= 5) {
      // 重试 5 次后放弃离屏 Canvas，启用 fallback 渲染
      console.warn('[map] offscreen canvas init failed after retries, using fallback');
      this._renderer.enableFallback();
      return;
    }
    this._offscreenRetryCount++;
    this._initOffscreen();
    // 检查是否初始化成功，未成功则延迟重试
    var self = this;
    setTimeout(function() {
      if (!self._offscreen) {
        self._initOffscreenWithRetry();
      }
    }, 300);
  },

  /** 主动初始化主 Canvas 和离屏 Canvas（不依赖 bindready 事件） */
  _initCanvasIfNeeded: function() {
    if (this._canvasReady) return; // 主 Canvas 已就绪

    var self = this;
    var initedMain = false;
    var initedOffscreen = false;

    // 主动查询主 Canvas 节点
    var query1 = this.createSelectorQuery();
    query1.select('#mapCanvas')
      .fields({ node: true, size: true })
      .exec(function(res) {
        if (!res || !res[0] || !res[0].node) return;
        var canvas = res[0].node;
        var dpr = wx.getWindowInfo().pixelRatio || 2;
        var logicalW = res[0].width;
        var logicalH = res[0].height;

        if (!self._canvasReady) {
          canvas.width = logicalW * dpr;
          canvas.height = logicalH * dpr;
          self._canvas = canvas;
          self._renderer.init(canvas, logicalW, logicalH, dpr);
          self._canvasReady = true;
        }
        initedMain = true;
      });

    // 主动查询离屏 Canvas 节点
    var query2 = this.createSelectorQuery();
    query2.select('#offscreenCanvas')
      .fields({ node: true, size: true })
      .exec(function(res) {
        if (!res || !res[0] || !res[0].node) return;
        if (!self._offscreen) {
          self._offscreen = res[0].node;
          self._renderer.setOffscreen(res[0].node);
          self._offscreenRetryCount = 0;
        }
        initedOffscreen = true;
      });

    // 延迟检查是否都初始化成功，未成功则重试
    setTimeout(function() {
      if (!self._canvasReady || !self._offscreen) {
        self._initCanvasIfNeeded();
      }
    }, 500);
  },

  // ============ 地图触摸交互 ============

  onMapTouchStart: function(e) {
    if (!this._renderer || !this._canvas) return;
    if (e.touches && e.touches.length > 0) {
      var touches = this._convertTouches(e.touches);
      this._renderer.onTouchStart(touches);
    }
  },

  onMapTouchMove: function(e) {
    if (!this._renderer || !this._canvas) return;
    if (e.touches && e.touches.length > 0) {
      var touches = this._convertTouches(e.touches);
      this._renderer.onTouchMove(touches);
    }
  },

  onMapTouchEnd: function(e) {
    if (!this._renderer || !this._canvas) return;
    if (e.touches && e.touches.length > 0) {
      var touches = this._convertTouches(e.touches);
      this._renderer.onTouchEnd(touches);
    } else {
      this._renderer.onTouchEnd([]);
    }
  },

  /** 长按地图：导航模式弹出选项，建图模式直接添加点位 */
  onMapLongPress: function(e) {
    if (!this._renderer) return;
    var touch = e.touches ? e.touches[0] : (e.changedTouches ? e.changedTouches[0] : null);
    if (!touch) return;

    var worldPos = this._renderer.screenToWorld(touch.x, touch.y);
    this._pendingWaypointPos = { x: worldPos.x, y: worldPos.y };

    if (this.data.mode === 'nav' && this.data.mapLoaded) {
      var self = this;
      wx.showActionSheet({
        itemList: ['🎯 导航到这里', '📌 添加点位'],
        success: function(res) {
          if (res.tapIndex === 0) {
            var cs = getApp().globalData.carState;
            // 🔧 计算朝向目标点的方向角，而非使用小车当前朝向
            // 这样 Nav2 会规划一条朝向目标的路径，避免到达后原地旋转
            var carX = cs.mapX != null ? cs.mapX : (cs.x || 0);
            var carY = cs.mapY != null ? cs.mapY : (cs.y || 0);
            var dx = worldPos.x - carX;
            var dy = worldPos.y - carY;
            var yaw = Math.sqrt(dx * dx + dy * dy) > 0.05 ? Math.atan2(dy, dx) : (cs.mapYaw != null ? cs.mapYaw : (cs.yaw || 0));
            if (self._renderer) {
              self._renderer.clearPlan();
              self._renderer.setGoal(worldPos.x, worldPos.y);
            }
            ros.sendUserActive();
            ros.sendGoalPose(worldPos.x, worldPos.y, yaw);
            self.setData({ navigating: true });
            getApp().globalData.navigating = true;
            self._startNavTimeout();
            wx.showToast({ title: '已发送目标点', icon: 'success' });
          } else if (res.tapIndex === 1) {
            self.setData({ showAdd: true, newName: '', selectedIcon: '📍' });
          }
        }
      });
    } else {
      // 建图模式直接添加点位
      this.setData({ showAdd: true, newName: '', selectedIcon: '📍' });
    }
  },

  /** 单击地图设置目标点 */
  onMapTap: function(e) {
    if (!this._renderer) return;

    // 双击检测
    var touch = e.changedTouches ? e.changedTouches[0] : null;
    if (!touch) return;
    var now = Date.now();
    if (now - this._lastTapTime < 300 &&
        Math.abs(touch.x - this._lastTapX) < 30 &&
        Math.abs(touch.y - this._lastTapY) < 30) {
      // 双击放大
      this._renderer.onDoubleTap(touch.x, touch.y);
      this._lastTapTime = 0;
      return;
    }
    this._lastTapTime = now;
    this._lastTapX = touch.x;
    this._lastTapY = touch.y;
  },

  /** 触摸坐标转换：不再乘 DPR，使用逻辑坐标 */
  _convertTouches: function(touches) {
    var result = [];
    for (var i = 0; i < touches.length; i++) {
      result.push({ x: touches[i].x, y: touches[i].y });
    }
    return result;
  },

  // ============ 数据处理 ============

  _onData: function(data) {
    var app = getApp();
    switch (data.type) {
      case 'odom':
        this.setData({
          currentX: data.x.toFixed(2),
          currentY: data.y.toFixed(2),
          currentYaw: (data.yaw * 180 / Math.PI).toFixed(1)
        });
        app.globalData.carState.x = data.x;
        app.globalData.carState.y = data.y;
        app.globalData.carState.yaw = data.yaw;
        app.globalData.carState.vx = data.vx;
        // 🔧 渲染器小车位置优先使用 AMCL map 帧坐标（更精确）
        // odom 坐标仅在无 AMCL 数据时使用，避免 odom 与 map 帧偏移导致小车在地图外
        if (this._renderer) {
          var cs3 = app.globalData.carState;
          var renderX = cs3.mapX != null ? cs3.mapX : data.x;
          var renderY = cs3.mapY != null ? cs3.mapY : data.y;
          var renderYaw = cs3.mapYaw != null ? cs3.mapYaw : data.yaw;
          this._renderer.updateCarPose(renderX, renderY, renderYaw);
        }
        break;
      case 'map':
        // 🔧 收到地图数据，清除加载超时检测
        if (this._mapLoadTimeout) {
          clearTimeout(this._mapLoadTimeout);
          this._mapLoadTimeout = null;
        }
        if (this._renderer) {
          this._renderer.updateMap(data);
          var info = this._renderer.getMapInfo();
          var count = this.data.mapUpdateCount + 1;
          this.setData({
            mapLoaded: info.hasData,
            mapInfo: info.width + '×' + info.height + ' | ' + (info.resolution * 100).toFixed(1) + 'cm/px',
            mapUpdateCount: count
          });
          // 🔧 首帧地图数据到达时，自动居中并开启跟踪（建图和导航模式都适用）
          if (info.hasData && count === 1) {
            this._renderer.autoFit();
            this._renderer.setFollowCar(true);
            this.setData({ followCar: true });
          }
        }
        break;
      case 'feature_status':
        this._handleFeatureStatus(data.data);
        break;
      case 'amcl_pose':
        // AMCL 定位数据 — map 帧下的精确位置
        // 更新 globalData（rosbridge 已处理），此处仅更新 UI 显示
        var cs2 = getApp().globalData.carState;
        this.setData({
          currentX: (cs2.mapX != null ? cs2.mapX : cs2.x || 0).toFixed(2),
          currentY: (cs2.mapY != null ? cs2.mapY : cs2.y || 0).toFixed(2),
          currentYaw: ((cs2.mapYaw != null ? cs2.mapYaw : cs2.yaw || 0) * 180 / Math.PI).toFixed(1)
        });
        // 用 AMCL 位姿更新渲染器中的小车位置（比 odom 更精确）
        if (this._renderer && cs2.mapX != null) {
          this._renderer.updateCarPose(cs2.mapX, cs2.mapY, cs2.mapYaw);
        }
        break;
      case 'plan':
        // Nav2 全局规划路径 — 更新渲染器显示导航路径线
        if (this._renderer) {
          this._renderer.updatePlan(data.poses);
        }
        break;
      case 'nav_status':
        // Nav2 导航 action 状态 — 导航完成/失败时恢复语音控制
        if (data.done && this.data.navigating) {
          // 保存当前 AMCL 位姿作为 lastKnownPose
          var cs = getApp().globalData.carState || {};
          var mapName = this.data.currentMapName;
          if (mapName && (cs.mapX || cs.mapY || cs.mapYaw)) {
            storage.saveLastKnownPose(mapName, cs.mapX, cs.mapY, cs.mapYaw);
          }
          this.setData({ navigating: false });
          getApp().globalData.navigating = false;
          clearTimeout(this._navTimeout);
          this._navTimeout = null;
          clearInterval(this._poseSaveInterval);
          this._poseSaveInterval = null;
          ros.sendUserIdle();
          if (this._renderer) {
            this._renderer.clearPlan();
          }
          wx.showToast({ title: '导航已结束', icon: 'none', duration: 2000 });
        }
        break;
    }
  },

  _handleFeatureStatus: function(statusStr) {
    // 格式: "follow:active,gesture:idle,voice:idle,vision:idle"
    var app = getApp();
    if (!statusStr) return;
    var parts = statusStr.split(',');
    for (var i = 0; i < parts.length; i++) {
      var kv = parts[i].split(':');
      if (kv.length === 2) {
        var key = kv[0].trim();
        var active = kv[1].trim() === 'active';
        app.globalData.featureStates[key] = active;
      }
    }
  },

  // ============ 地图订阅 ============

  _subscribeMap: function() {
    ros.subscribeMap();
    this._mapSubscribed = true;
  },

  // ============ 模式切换 ============

  onModeNav: function() {
    if (this.data.mode === 'nav') return;
    // 从建图模式切回导航模式（_stopMapping 内部会设置 mode）
    this._stopMapping();
  },

  onModeMapping: function() {
    if (this.data.mode === 'mapping') return;
    // 检查是否有功能正在运行（冲突检查）
    var app = getApp();
    var featureStates = app.globalData.featureStates;
    var activeFeatures = [];
    var featureNames = { follow: '人体跟随', gesture: '手势控制', voice: '语音控制', vision: '视觉识别' };
    for (var key in featureNames) {
      if (featureStates[key]) {
        activeFeatures.push(featureNames[key]);
      }
    }
    if (activeFeatures.length > 0) {
      wx.showModal({
        title: '功能冲突',
        content: '以下功能正在运行：' + activeFeatures.join('、') + '。建图模式可能与这些功能冲突，是否继续？',
        confirmText: '继续',
        cancelText: '取消',
        success: function(r) {
          if (!r.confirm) return;
          this.setData({ mode: 'mapping', modeLabel: '建图模式' });
        }.bind(this)
      });
      return;
    }
    this.setData({ mode: 'mapping', modeLabel: '建图模式' });
  },

  /** 点击"开始建图"按钮 */
  onStartMapping: function() {
    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }
    if (this.data.mappingActive) return;
    this._startMapping();
  },

  _startMapping: function() {
    var self = this;
    // 重置渲染器状态，清除旧地图
    if (this._renderer) {
      this._renderer.reset();
      this._renderer.setMappingActive(true);
    }
    this.setData({ mapLoaded: false, mapUpdateCount: 0 });

    // 订阅地图话题
    this._subscribeMap();

    // 🔧 如果正在导航中，先停止导航再启动建图（避免 Nav2 和 SLAM 冲突）
    if (this.data.navigating) {
      ros.cancelNavigation();
      ros.sendUserIdle();
      clearTimeout(this._navTimeout);
      this._navTimeout = null;
      clearInterval(this._poseSaveInterval);
      this._poseSaveInterval = null;
      this.setData({ navigating: false });
      getApp().globalData.navigating = false;
    }
    // 只通过 r3plus_manager 启动 SLAM（会自动清理冲突节点和残留进程）
    ros.startSlam(function(res) {
      if (res && (res.result === true || res.result === 0)) {
        self.setData({ mappingActive: true });
        // 通知机器人端用户正在遥控，暂停语音控制的运动指令避免 /cmd_vel 冲突
        ros.sendUserActive();
        wx.showToast({ title: '建图已启动', icon: 'success' });
      } else if (res === null) {
        // 服务调用超时（15秒无响应）
        self.setData({ mappingActive: true });
        ros.sendUserActive();
        wx.showToast({ title: '建图请求超时，仍可尝试遥控', icon: 'none', duration: 3000 });
      } else {
        // 服务返回失败（可能与导航等冲突）
        self.setData({ mappingActive: true });
        ros.sendUserActive();
        wx.showToast({ title: '建图启动可能失败，仍可尝试遥控', icon: 'none', duration: 3000 });
      }

      // 🔧 SLAM 启动后等几秒，如果还没收到地图数据则重新订阅（SLAM 节点启动需要时间）
      clearTimeout(self._mapLoadTimeout);
      self._mapLoadTimeout = setTimeout(function() {
        if (self.data.mappingActive && !self.data.mapLoaded) {
          if (self._mapSubscribed) {
            ros.unsubscribeMap();
          }
          self._subscribeMap();
          // 再等 8 秒
          self._mapLoadTimeout = setTimeout(function() {
            if (self.data.mappingActive && !self.data.mapLoaded) {
              wx.showModal({
                title: '未收到地图数据',
                content: 'SLAM 可能未成功启动，或 /map 话题无数据。\n\n请在小车终端执行：\nros2 topic echo /map --once\n\n如无输出，请手动启动：\nros2 launch yahboomcar_ctrl all_sensors.launch.py use_slam:=true',
                showCancel: false,
                confirmText: '知道了'
              });
            }
          }, 8000);
        }
      }, 5000);
    });
  },

  _stopMapping: function() {
    var self = this;
    // 🔧 如果当前没有在主动建图（只是点了一下"建图"标签但没开始），直接切回导航模式
    if (!this.data.mappingActive) {
      this.setData({ mode: 'nav', modeLabel: '导航模式' });
      return;
    }

    // 先停车
    if (ros.connected) ros.emergencyStop();

    // 完成停止后的清理工作（重置渲染器、切回导航模式）
    var finishStop = function() {
      self.setData({ mappingActive: false, mapUpdateCount: 0, mapLoaded: false });
      if (self._renderer) {
        self._renderer.setMappingActive(false);
        self._renderer.reset();
      }
      // 🔧 取消地图话题订阅，避免后台持续接收无用数据
      if (self._mapSubscribed) {
        ros.unsubscribeMap();
        self._mapSubscribed = false;
      }
      // 清理超时定时器
      clearTimeout(self._mapLoadTimeout);
      self._mapLoadTimeout = null;
      // 通知机器人端用户已停止遥控，恢复语音控制的运动指令
      ros.sendUserIdle();
      // 切回导航模式
      self.setData({ mode: 'nav', modeLabel: '导航模式' });
    };

    // 有地图数据时弹保存框（SLAM 正在运行，需要保存或放弃）
    if (this.data.mapLoaded) {
      wx.showModal({
        title: '保存地图',
        content: '是否保存当前地图？',
        confirmText: '保存',
        cancelText: '不保存',
        success: function(r) {
          if (r.confirm) {
            self._pendingStopSlam = true;
            self.setData({ showSaveMap: true, newMapName: '' });
          } else {
            ros.stopSlam(function(res) {
              finishStop();
            });
          }
        }
      });
    } else {
      // 没有地图数据，直接停止 SLAM
      ros.stopSlam(function(res) {
        finishStop();
      });
    }
  },

  // ============ 地图管理 ============

  onShowMapPicker: function() {
    this._loadMapList();
    this.setData({ showMapPicker: true });
  },

  onHideMapPicker: function() {
    this.setData({ showMapPicker: false });
  },

  onSelectMap: function(e) {
    var self = this;
    var idx = e.currentTarget.dataset.index;
    var mapItem = this.data.mapList[idx];
    if (!mapItem) return;

    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }

    // 🔧 加载前重置渲染器状态，清除旧地图数据（解决第二次导航加载问题）
    if (this._renderer) {
      this._renderer.reset();
    }
    this.setData({ mapLoaded: false, mapUpdateCount: 0 });

    // 🔧 强制取消旧地图订阅，确保重新订阅后收到新数据
    if (this._mapSubscribed) {
      ros.unsubscribeMap();
      this._mapSubscribed = false;
    }

    wx.showLoading({ title: '加载地图并启动导航...', mask: true });
    // loadMap 内部会通过 r3plus_manager 传入地图路径启动导航
    ros.loadMap(mapItem.mapName, function(res) {
      wx.hideLoading();
      if (res && (res.result === true || res.result === 0)) {
        storage.saveLastMap(mapItem.mapName);
        // 🔧 设置当前地图名，点位将按此过滤
        self.setData({ showMapPicker: false, currentMapName: mapItem.mapName });
        // 同步到 globalData，供其他页面（如 feature）读取
        var app = getApp();
        if (app.globalData.mapState) app.globalData.mapState.mapName = mapItem.mapName;
        self._loadWaypoints();
        // 记录加载开始时间，用于超时检测
        self._mapLoadStartTime = Date.now();
        // 订阅 AMCL 位姿获取 map 帧精确坐标
        ros.subscribeAmclPose();
        // 订阅 Nav2 规划路径
        ros.subscribePlan();
        // 订阅 Nav2 导航状态（检测导航完成/失败）
        ros.subscribeNavStatus();
        // 🔧 重新订阅地图话题（上面已取消旧订阅，此处重新订阅确保收到新数据）
        self._subscribeMap();

        // 🔧 自动发送初始位姿给 AMCL（解决导航偏差问题）
        // 优先级：用户设置的起点航点 > lastKnownPose > 当前AMCL位姿 > 不发送(让AMCL自行收敛)
        setTimeout(function() {
          var startWp = storage.getStartPose(mapItem.mapName);
          var lastPose = storage.getLastKnownPose(mapItem.mapName);
          var cs = getApp().globalData.carState;
          var curX = cs.mapX != null ? cs.mapX : (cs.x || null);
          var curY = cs.mapY != null ? cs.mapY : (cs.y || null);
          var curYaw = cs.mapYaw != null ? cs.mapYaw : (cs.yaw || 0);
          if (startWp) {
            ros.sendInitialPose(startWp.x, startWp.y, startWp.yaw);
          } else if (lastPose) {
            ros.sendInitialPose(lastPose.x, lastPose.y, lastPose.yaw);
          } else if (curX !== null && curY !== null) {
            // 使用当前 AMCL 位姿作为初始位姿（比 0,0 准确得多）
            ros.sendInitialPose(curX, curY, curYaw);
          }
          // 如果都没有，不发送——让 AMCL 用默认值或上次的位置
        }, 5000); // 等5秒让 AMCL lifecycle 节点完全激活后再发送初始位姿

        wx.showToast({ title: '导航已启动，正在定位...', icon: 'none', duration: 3000 });
        // 🔧 超时检测：5 秒内无地图数据则尝试重新订阅（Nav2 可能延迟发布）
        clearTimeout(self._mapLoadTimeout);
        self._mapLoadTimeout = setTimeout(function() {
          if (!self.data.mapLoaded) {
            if (self._mapSubscribed) {
              ros.unsubscribeMap();
              self._mapSubscribed = false;
            }
            self._subscribeMap();
            // 再等 5 秒，仍未加载则提示失败
            self._mapLoadTimeout = setTimeout(function() {
              if (!self.data.mapLoaded) {
                wx.showToast({ title: '地图加载失败，请检查小车端导航是否正常', icon: 'none', duration: 4000 });
              }
            }, 5000);
          }
        }, 5000);
      } else {
        self.setData({ showMapPicker: false });
        wx.showToast({ title: '导航启动失败，请重试', icon: 'none', duration: 3000 });
      }
    });
  },

  onDeleteMap: function(e) {
    var self = this;
    var idx = e.currentTarget.dataset.index;
    var mapItem = this.data.mapList[idx];
    if (!mapItem) return;

    wx.showModal({
      title: '删除地图',
      content: '删除 "' + mapItem.name + '" 及其所有点位？',
      confirmText: '删除',
      confirmColor: '#ff4757',
      success: function(r) {
        if (r.confirm) {
          storage.deleteMap(mapItem.id);
          // 🔧 同时删除该地图关联的所有点位
          if (mapItem.mapName) {
            storage.deleteWaypointsByMap(mapItem.mapName);
          }
          self._loadMapList();
          self._loadWaypoints();
        }
      }
    });
  },

  // 保存地图弹窗
  onSaveMapInput: function(e) {
    this.setData({ newMapName: e.detail.value });
  },

  onSaveMapConfirm: function() {
    var self = this;
    var name = this.data.newMapName.trim();
    if (!name) { wx.showToast({ title: '请输入地图名称', icon: 'none' }); return; }

    // 🔧 重名检查
    var duplicate = storage.findMapByName(name);

    var doSave = function() {
      wx.showLoading({ title: '保存中...', mask: true });
      // 🔧 修复：此时 SLAM 还活着，/slam_toolbox/save_map 服务可用
      // 🔧 文件名安全化：使用 map_时间戳 作为 ROS 端文件名，避免中文/空格问题
      var safeMapName = 'map_' + Date.now();
      ros.saveMap(safeMapName, function(res) {
        wx.hideLoading();
        // 🔧 兼容判断：rosbridge 可能返回 result=true（通信成功）或 result=0（服务层成功码）
        // slam_toolbox SaveMap 响应: uint8 result, RESULT_SUCCESS=0
        if (res && (res.result === true || res.result === 0)) {
          storage.addMap({ name: name, mapName: safeMapName });
          storage.saveLastMap(safeMapName);
          // 🔧 将建图期间保存的点位（mapName=null）关联到新地图
          storage.updateWaypointMapName(null, safeMapName);
          self.setData({ showSaveMap: false, currentMapName: safeMapName });
          // 同步到 globalData，供其他页面（如 feature）读取
          var app = getApp();
          if (app.globalData.mapState) app.globalData.mapState.mapName = safeMapName;
          self._loadMapList();
          self._loadWaypoints();
          wx.showToast({ title: '地图已保存', icon: 'success' });
        } else {
          // 即使 Service 调用失败，也保存到本地列表
          storage.addMap({ name: name, mapName: safeMapName });
          // 🔧 同样关联点位
          storage.updateWaypointMapName(null, safeMapName);
          self.setData({ showSaveMap: false, currentMapName: safeMapName });
          self._loadMapList();
          self._loadWaypoints();
          wx.showToast({ title: '已记录（小车端可能未保存）', icon: 'none', duration: 2000 });
        }
        // 🔧 保存完成后（无论成功失败）停止 SLAM 并清理
        if (self._pendingStopSlam) {
          self._pendingStopSlam = false;
          ros.stopSlam(function(stopRes) {
            self.setData({ mappingActive: false, mapUpdateCount: 0, mapLoaded: false });
            if (self._renderer) {
              self._renderer.setMappingActive(false);
              self._renderer.reset();
            }
            // 🔧 取消地图话题订阅
            if (self._mapSubscribed) {
              ros.unsubscribeMap();
              self._mapSubscribed = false;
            }
            // 🔧 清理超时定时器
            clearTimeout(self._mapLoadTimeout);
            self._mapLoadTimeout = null;
            // 🔧 通知机器人端用户已停止遥控
            ros.sendUserIdle();
            self.setData({ mode: 'nav', modeLabel: '导航模式' });
          });
        }
      });
    };

    if (duplicate) {
      // 同名地图存在，提示覆盖
      wx.showModal({
        title: '地图已存在',
        content: '已存在同名地图 "' + name + '"，是否覆盖？',
        confirmText: '覆盖',
        cancelText: '取消',
        success: function(r) {
          if (r.confirm) {
            // 删除旧条目后重新保存
            storage.deleteMap(duplicate.id);
            doSave();
          }
        }
      });
    } else {
      doSave();
    }
  },

  onSaveMapCancel: function() {
    // 🔧 修复：取消保存时也要停止 SLAM
    if (this._pendingStopSlam) {
      this._pendingStopSlam = false;
      var self = this;
      ros.stopSlam(function(res) {
        self.setData({ mappingActive: false, mapUpdateCount: 0, mapLoaded: false });
        if (self._renderer) {
          self._renderer.setMappingActive(false);
          self._renderer.reset();
        }
        // 🔧 取消地图话题订阅
        if (self._mapSubscribed) {
          ros.unsubscribeMap();
          self._mapSubscribed = false;
        }
        // 🔧 清理超时定时器
        clearTimeout(self._mapLoadTimeout);
        self._mapLoadTimeout = null;
        // 🔧 通知机器人端用户已停止遥控
        ros.sendUserIdle();
        self.setData({ mode: 'nav', modeLabel: '导航模式' });
      });
    }
    this.setData({ showSaveMap: false });
  },

  // ============ 点位列表弹窗 ============

  onShowWaypointList: function() {
    this._loadWaypoints();
    this.setData({ showWaypointList: true });
  },

  onHideWaypointList: function() {
    this.setData({ showWaypointList: false });
  },

  // ============ 点位管理 ============

  _loadWaypoints: function() {
    // 🔧 加载当前地图的点位 + 未关联地图的点位（建图期间新增的）
    var mapName = this.data.currentMapName;
    var raw;
    if (mapName) {
      // 合并：该地图的点位 + 未关联地图的点位
      var mapWps = storage.getWaypoints(mapName);
      var nullWps = storage.getWaypoints(null);
      // 去重（按 id）
      var seen = {};
      raw = [];
      for (var i = 0; i < mapWps.length; i++) {
        if (!seen[mapWps[i].id]) { raw.push(mapWps[i]); seen[mapWps[i].id] = true; }
      }
      for (var j = 0; j < nullWps.length; j++) {
        if (!seen[nullWps[j].id]) { raw.push(nullWps[j]); seen[nullWps[j].id] = true; }
      }
    } else {
      // 无当前地图，只加载未关联点位
      raw = storage.getWaypoints(null);
    }
    var list = [];
    for (var k = 0; k < raw.length; k++) {
      var w = raw[k];
      list.push({
        id: w.id, name: w.name, icon: w.icon, time: w.time,
        xStr: w.x.toFixed(2), yStr: w.y.toFixed(2),
        yawStr: (w.yaw * 180 / Math.PI).toFixed(1),
        x: w.x, y: w.y, yaw: w.yaw,
        isStartPose: !!w.isStartPose
      });
    }
    this.setData({ waypoints: list });
    if (this._renderer) {
      this._renderer.updateWaypoints(list);
    }
  },

  _loadMapList: function() {
    var raw = storage.getMapList();
    this.setData({ mapList: raw });
  },

  onShowAdd: function() {
    this._pendingWaypointPos = null; // 从当前位置保存
    // 建图模式下关闭点位列表弹窗
    if (this.data.showWaypointList) {
      this.setData({ showWaypointList: false });
    }
    this.setData({ showAdd: true, newName: '', selectedIcon: '📍' });
  },

  onHideAdd: function() { this.setData({ showAdd: false }); },
  onNameInput: function(e) { this.setData({ newName: e.detail.value }); },
  onIconSelect: function(e) { this.setData({ selectedIcon: this.data.icons[e.currentTarget.dataset.index] }); },

  onSave: function() {
    if (!this.data.newName.trim()) { wx.showToast({ title: '请输入名称', icon: 'none' }); return; }

    var x, y, yaw;
    var cs = getApp().globalData.carState;
    if (this._pendingWaypointPos) {
      // 从地图长按位置保存 — 坐标已在 map 帧下（由 screenToWorld 转换）
      x = this._pendingWaypointPos.x;
      y = this._pendingWaypointPos.y;
      // 使用当前车辆朝向作为默认朝向，而非硬编码 0
      yaw = cs.mapYaw != null ? cs.mapYaw : (cs.yaw || 0);
    } else {
      // 从当前位置保存 — 优先使用 AMCL map 帧坐标（Nav2 导航时更精确）
      if (cs.mapX != null && cs.mapY != null && cs.mapYaw != null) {
        x = cs.mapX;
        y = cs.mapY;
        yaw = cs.mapYaw;
      } else {
        // 无 AMCL 数据时使用 odom 坐标，并提示精度可能受影响
        x = cs.x || 0;
        y = cs.y || 0;
        yaw = cs.yaw || 0;
        console.warn('[map] 保存航点使用 odom 坐标，精度可能受漂移影响');
      }
    }

    // 🔧 保存时附带当前地图名（建图时为 null，表示未关联）
    var currentMapName = this.data.currentMapName || null;
    storage.addWaypoint({ name: this.data.newName.trim(), icon: this.data.selectedIcon, x: x, y: y, yaw: yaw, mapName: currentMapName });
    this.setData({ showAdd: false });
    this._loadWaypoints();
    wx.showToast({ title: '已保存' });
  },

  // 前往点位
  onGoTo: function(e) {
    var wp = this.data.waypoints[e.currentTarget.dataset.index];
    var self = this;
    if (!this.data.connected) { wx.showToast({ title: '请先连接小车', icon: 'none' }); return; }
    if (!this.data.mapLoaded) { wx.showToast({ title: '请先加载地图', icon: 'none' }); return; }
    wx.showModal({
      title: '前往点位',
      content: '前往 "' + wp.name + '" (' + wp.xStr + ', ' + wp.yStr + ')',
      confirmText: '前往',
      cancelText: '取消',
      success: function(r) {
          if (r.confirm) {
          if (self._renderer) {
            self._renderer.clearPlan();
            self._renderer.setGoal(wp.x, wp.y);
          }
          // 通知机器人端用户正在控制，避免语音控制运动指令干扰导航
          ros.sendUserActive();
          // 🔧 使用原始数值坐标，避免字符串舍入精度损失
          ros.sendGoalPose(wp.x, wp.y, wp.yaw);
          self.setData({ navigating: true });
          getApp().globalData.navigating = true;
          self._startNavTimeout();
          wx.showToast({ title: '已发送' });
        }
      }
    });
  },

  // 删除点位
  onDelete: function(e) {
    var wp = this.data.waypoints[e.currentTarget.dataset.index];
    var self = this;
    wx.showModal({
      title: '删除',
      content: '删除 "' + wp.name + '"？',
      confirmText: '删除',
      confirmColor: '#ff4757',
      success: function(r) { if (r.confirm) { storage.deleteWaypoint(wp.id); self._loadWaypoints(); } }
    });
  },

  // 设置点位为导航起点（同一地图只有一个起点，选中后其他自动取消）
  onSetStartPose: function(e) {
    var wp = this.data.waypoints[e.currentTarget.dataset.index];
    var mapName = this.data.currentMapName;
    if (!mapName) {
      wx.showToast({ title: '请先加载地图', icon: 'none' });
      return;
    }
    storage.setStartPose(wp.id, mapName);
    this._loadWaypoints();
    // 不再自动发送初始位姿 — 用户需遥控到起点位置后再点击"📍定位"
    wx.showToast({ title: '已设为起点，遥控到位后点击定位', icon: 'none', duration: 2000 });
  },

  // 📍定位 — 遥控小车到达起点位置后，发送初始位姿给 AMCL 完成定位
  onLocateStart: function(e) {
    var wp = this.data.waypoints[e.currentTarget.dataset.index];
    if (!this.data.connected) { wx.showToast({ title: '请先连接小车', icon: 'none' }); return; }
    if (!wp.isStartPose) { wx.showToast({ title: '请先设为起点', icon: 'none' }); return; }
    if (!this.data.mapLoaded) { wx.showToast({ title: '请先加载地图', icon: 'none' }); return; }
    wx.showModal({
      title: '发送初始位姿',
      content: '确认小车已到达起点 "' + wp.name + '" 位置？发送后 AMCL 将以此点定位小车。',
      confirmText: '确认定位',
      cancelText: '取消',
      success: function(r) {
        if (r.confirm) {
          ros.sendInitialPose(wp.x, wp.y, wp.yaw);
          wx.showToast({ title: '初始位姿已发送', icon: 'success' });
        }
      }
    });
  },

  // 回原点
  // 回原点 — 导航到起点位姿，无起点则回世界坐标原点
  onGoHome: function() {
    if (!this.data.connected) { wx.showToast({ title: '请先连接小车', icon: 'none' }); return; }
    if (!this.data.mapLoaded) { wx.showToast({ title: '请先加载地图', icon: 'none' }); return; }
    if (this._renderer) {
      this._renderer.clearPlan();
    }
    // 通知机器人端用户正在控制，避免语音控制运动指令干扰导航
    ros.sendUserActive();
    var startWp = storage.getStartPose(this.data.currentMapName);
    this.setData({ navigating: true });
    getApp().globalData.navigating = true;
    this._startNavTimeout();
    if (startWp) {
      if (this._renderer) this._renderer.setGoal(startWp.x, startWp.y);
      ros.sendGoalPose(startWp.x, startWp.y, startWp.yaw);
      wx.showToast({ title: '已发送：返回起点', icon: 'success' });
    } else {
      if (this._renderer) this._renderer.setGoal(0, 0);
      ros.sendGoalPose(0, 0, 0);
      wx.showToast({ title: '已发送：返回原点', icon: 'success' });
    }
  },

  // 停止导航 — 取消 Nav2 目标 + 恢复语音控制
  onStopNavigation: function() {
    if (!this.data.connected) return;
    ros.cancelNavigation();
    ros.sendUserIdle();
    this.setData({ navigating: false });
    getApp().globalData.navigating = false;
    clearTimeout(this._navTimeout);
    this._navTimeout = null;
    clearInterval(this._poseSaveInterval);
    this._poseSaveInterval = null;
    if (this._renderer) {
      this._renderer.clearPlan();
    }
    // 🔧 停止导航后重置地图状态，为下次加载做准备（解决第二次导航加载问题）
    // 注意：不重置 mapLoaded 为 false，保留当前地图显示
    // 但清除导航相关状态
    wx.showToast({ title: '已停止导航', icon: 'none' });
  },

  /** 启动导航超时定时器（120秒无 nav_status 则自动兜底） */
  _startNavTimeout: function() {
    var self = this;
    clearTimeout(this._navTimeout);
    this._navTimeout = setTimeout(function() {
      if (self.data.navigating) {
        console.warn('[map] navigation timeout (120s), auto-reset');
        self.setData({ navigating: false });
        getApp().globalData.navigating = false;
        ros.sendUserIdle();
        clearInterval(self._poseSaveInterval);
        self._poseSaveInterval = null;
        if (self._renderer) {
          self._renderer.clearPlan();
        }
        wx.showToast({ title: '导航超时已自动取消', icon: 'none', duration: 3000 });
      }
      self._navTimeout = null;
    }, 120000);
    // 导航中每10秒保存当前AMCL位姿，防止断电丢失
    clearInterval(this._poseSaveInterval);
    this._poseSaveInterval = setInterval(function() {
      if (!self.data.navigating) return;
      var cs = getApp().globalData.carState || {};
      var mapName = self.data.currentMapName;
      if (mapName && (cs.mapX != null || cs.mapY != null)) {
        storage.saveLastKnownPose(mapName, cs.mapX, cs.mapY, cs.mapYaw);
      }
    }, 10000);
  },

  // ============ 建图模式摇杆控制 ============

  onMappingJoystickChange: function(e) {
    if (!this.data.connected || !this.data.mappingActive) return;
    var x = e.detail.x, y = e.detail.y;
    var app = getApp();
    var p = {
      wheelbase: app.globalData.carParams.wheelbase,
      maxSpeed: MAPPING_SPEED,
      maxSteerAngle: app.globalData.carParams.maxSteerAngle,
      currentSpeedLimit: MAPPING_SPEED
    };
    var m = ackermann.joystickToMotion(x, y, p);

    // 节流发送
    var now = Date.now();
    if (now - this._mappingLastSend < 80) return;
    this._mappingLastSend = now;
    ros.sendMotion(m.vx, m.steer, m.omega);
  },

  // 自动适配
  onAutoFit: function() {
    if (this._renderer) {
      this._renderer.autoFit();
      this._renderer.setFollowCar(false);
      this.setData({ followCar: false });
    }
  },

  onToggleFollow: function() {
    if (!this._renderer) return;
    var follow = !this._renderer.getFollowCar();
    this._renderer.setFollowCar(follow);
    this.setData({ followCar: follow });
  },

  onClearTrail: function() {
    if (this._renderer) {
      this._renderer.clearTrail();
      wx.showToast({ title: '轨迹已清除', icon: 'success' });
    }
  }
});
