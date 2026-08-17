// pages/map/map.js
var ros = require('../../utils/rosbridge');
var storage = require('../../utils/storage');
var voiceRuntime = require('../../utils/voiceRuntime');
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
    navLoadState: 'idle',
    navigationSessionId: '',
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
    waypointNameError: '',
    newExplainText: '',
    editingWaypointId: '',
    waypointPoseText: '',
    waypointYawDeg: 0,
    editingWaypointNeedsCalibration: false,
    icons: ['📍', '🏠', '⚡', '🎯', '🅿️', '📌'],
    selectedIcon: '📍',
    // 导览路线
    tourRoutes: [],
    showRouteList: false,
    showRouteEditor: false,
    editingRouteId: '',
    routeName: '',
    routeNameError: '',
    routeEditorPoints: [],
    guideStatus: { state: 'idle', index: 0, total: 0, waypointName: '', reason: '' },
    guideVisible: false,
    // 地图列表
    mapList: [],
    showMapPicker: false,
    // 保存地图弹窗
    showSaveMap: false,
    newMapName: '',
    mapNameError: '',
    followCar: false,
    // 导航状态
    navigating: false,  // 是否正在导航中
    localizationPose: null,
    localizationStatus: 'idle',
    localizationPickMode: false,
    showLocalizationConfirm: false,
    showLocalizationEditor: false,
    localizationX: '0.00',
    localizationY: '0.00',
    localizationYawDeg: 0,
    // 导航栏适配
    navHeight: 88,
    menuBtnRight: 110
  },

  _renderer: null,
  _canvas: null,
  _offscreen: null,
  _mapSubscribed: false,
  _pendingWaypointPos: null,
  _mappingSessionKey: null,
  _mappingLastSend: 0,
  _offscreenRetryCount: 0,
  _canvasReady: false,
  _navTimeout: null,  // 导航超时定时器
  _poseSaveInterval: null,  // 导航中定期保存位姿定时器
  _mappingLocalizationCaptured: false,
  _mappingStartedAt: 0,
  _initialPoseTimers: null,
  _localizationSentAt: 0,
  _localizationSamples: null,
  _localizationAttempts: 0,
  _mapLoadSequence: 0,
  _pendingMapLoad: null,
  _guideReadyToken: 0,
  _guideCatalogRetryTimer: null,
  _guideCatalogRetryKey: '',

  _invalidateNavigationContext: function(stopGuide) {
    var app = getApp();
    if (app.globalData.mapState) {
      app.globalData.mapState.loaded = false;
      app.globalData.mapState.mapName = '';
      app.globalData.mapState.localizationReady = false;
      app.globalData.mapState.sessionId = '';
    }
    if (ros.clearNavigationCache) ros.clearNavigationCache();
    if (ros.connected) {
      if (stopGuide) ros.sendGuideCommand('stop');
      voiceRuntime.clearGuideContext();
    }
  },

  _activateNavigationMap: function(mapName, sessionId, localizationReady) {
    var app = getApp();
    if (!app.globalData.mapState) return;
    app.globalData.mapState.loaded = true;
    app.globalData.mapState.mapName = mapName;
    app.globalData.mapState.localizationReady = localizationReady === true;
    app.globalData.mapState.sessionId = sessionId || '';
    if (localizationReady) voiceRuntime.pushGuideContext();
    else voiceRuntime.clearGuideContext();
  },

  onLoad: function() {
    this._renderer = new MapRenderer();
    this._loadWaypoints();
    this._loadMapList();
    this._loadTourRoutes();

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
    this._restoreNavigationMapScope();
    this._loadWaypoints();
    this._loadMapList();
    this._loadTourRoutes();
    this._syncRemoteMaps();

    // TabBar 高亮
    if (typeof this.getTabBar === 'function' && this.getTabBar()) {
      this.getTabBar().setData({ selected: 2 });
    }

    // 从 globalData 读取最新位置（确保切页后数据不丢失）
    var cs = getApp().globalData.carState;
    var fresh = this._hasFreshMapPose();
    this.setData({
      currentX: fresh ? cs.mapX.toFixed(2) : '--',
      currentY: fresh ? cs.mapY.toFixed(2) : '--',
      currentYaw: fresh ? (cs.mapYaw * 180 / Math.PI).toFixed(1) : '--'
    });

    // 更新渲染器中的小车位置
    if (this._renderer && fresh) {
      this._renderer.updateCarPose(cs.mapX, cs.mapY, cs.mapYaw);
    } else if (this._renderer) {
      this._renderer.clearCarPose();
    }

    // 注册数据监听器（多监听器模式，不会覆盖其他页面的回调）
    ros.addListener(LISTENER_ID, function(data) { self._onData(data); });
    ros.addStateListener(LISTENER_ID, function(s) {
      self.setData({ connected: s === 'ready' });
      if (s === 'ready') {
        ros.subscribeGuideStatus(LISTENER_ID);
        self._syncGuideCatalog();
        self._syncRemoteMaps();
      }
    });
    ros.subscribeGuideStatus(LISTENER_ID);
    var cachedGuide = ros.getCachedData && ros.getCachedData('guide_status');
    if (cachedGuide && cachedGuide.status) this._handleGuideStatus(cachedGuide.status);
    var cachedPlan = ros.getCachedData && ros.getCachedData('plan');
    var activeMapState = getApp().globalData.mapState || {};
    if (cachedPlan && cachedPlan.poses && this._renderer &&
        activeMapState.loaded && activeMapState.localizationReady &&
        activeMapState.mapName === this.data.currentMapName) {
      this._renderer.updatePlan(cachedPlan.poses);
    }

    // 🔧 无条件订阅地图（先设标志，连接后自动订阅）
    // 避免页面加载时 WebSocket 未连接导致订阅被跳过
    if (!this._mapSubscribed) {
      this._subscribeMap();
    }
    if (this._pendingMapLoad && this.data.navLoadState === 'starting' &&
        this._pendingMapLoad.serviceSettled) {
      ros.refreshMapSubscription();
      this._scheduleMapSubscriptionRetry(this._pendingMapLoad.id);
    }
    // 订阅 AMCL 位姿（Nav2 运行时获取 map 帧精确位置）
    if (ros.connected) {
      ros.subscribeAmclPose();
    }
    // 🔧 恢复导航路径订阅（onHide 会取消，切页回来需重新订阅）
    if (ros.connected && this.data.mapLoaded) {
      ros.subscribePlan();
      ros.subscribeGuideStatus(LISTENER_ID);
    }

    // 主动初始化 Canvas（不依赖 bindready）
    this._initCanvasIfNeeded();

    // 🔧 切页返回时：如果渲染器有地图数据，触发重绘恢复显示
    if (this._renderer && this._renderer._mapData && this._canvasReady) {
      this._renderer._requestRender();
    }
    this._consumePendingMapAction();
  },

  _restoreNavigationMapScope: function() {
    if (this.data.mode === 'mapping') return;
    var state = getApp().globalData.mapState || {};
    var mapName = String(state.mapName || '');
    if (!mapName || this.data.currentMapName === mapName) return;
    // Page instances can be recreated while navigation remains active. Restore
    // the map scope before loading storage-backed markers, otherwise the empty
    // scope clears the waypoint layer and leaves only the transient red goal.
    this.setData({
      currentMapName: mapName,
      navigationSessionId: String(state.sessionId || ''),
      navLoadState: state.localizationReady ? 'localization_ready' :
        (state.loaded ? 'map_ready' : this.data.navLoadState)
    });
  },

  _consumePendingMapAction: function() {
    var app = getApp();
    var action = app.globalData.pendingMapAction;
    if (!action || action.type !== 'manageRoutes' || !action.mapName) return;
    app.globalData.pendingMapAction = null;
    var mapChanged = this.data.currentMapName !== action.mapName;
    if (mapChanged && this._renderer) this._renderer.reset();
    var self = this;
    this.setData({
      mode: 'nav', modeLabel: '导航模式', currentMapName: action.mapName,
      mapLoaded: mapChanged ? false : this.data.mapLoaded
    }, function() {
      self._loadWaypoints();
      self._loadTourRoutes();
      self.setData({ showRouteList: true });
    });
  },

  onHide: function() {
    // 🔧 导航中保留数据监听器和 navStatus 订阅 — 页面隐藏后仍需检测导航完成
    // 同时保留 _navTimeout 作为兜底（不清除）
    if (!this.data.navigating) {
      ros.removeListener(LISTENER_ID);
      ros.removeStateListener(LISTENER_ID);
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
      this._mappingManualActive = false;
    }
  },

  onUnload: function() {
    this._mapLoadSequence++;
    this._pendingMapLoad = null;
    ros.removeListener(LISTENER_ID);
    ros.removeStateListener(LISTENER_ID);
    ros.unsubscribeAmclPose();
    ros.unsubscribePlan();
    ros.unsubscribeGuideStatus(LISTENER_ID);
    // 清理超时定时器
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    this._clearInitialPoseTimers();
    this._guideReadyToken++;
    clearInterval(this._guideCatalogRetryTimer);
    this._guideCatalogRetryTimer = null;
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
        self._restoreMapOverlays();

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
          self._restoreMapOverlays();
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
    if (this.data.localizationPickMode) {
      var existingAnchor = storage.getLocalizationPose(this.data.currentMapName);
      this.setData({
        localizationPickMode: false,
        showLocalizationEditor: true,
        localizationX: worldPos.x.toFixed(2),
        localizationY: worldPos.y.toFixed(2),
        localizationYawDeg: existingAnchor ? Math.round(existingAnchor.yaw * 180 / Math.PI) : 0
      });
      return;
    }
    this._pendingWaypointPos = { x: worldPos.x, y: worldPos.y };

    if (this.data.mode === 'nav' && this.data.mapLoaded) {
      var self = this;
      wx.showActionSheet({
        itemList: ['🎯 导航到这里', '📌 添加点位'],
        success: function(res) {
          if (res.tapIndex === 0) {
            if (!self._ensureLocalizationReady()) return;
            var cs = getApp().globalData.carState;
            // 🔧 计算朝向目标点的方向角，而非使用小车当前朝向
            // 这样 Nav2 会规划一条朝向目标的路径，避免到达后原地旋转
            var carX = cs.mapX;
            var carY = cs.mapY;
            var dx = worldPos.x - carX;
            var dy = worldPos.y - carY;
            var yaw = Math.sqrt(dx * dx + dy * dy) > 0.05 ? Math.atan2(dy, dx) : cs.mapYaw;
            if (self._renderer) {
              self._renderer.clearPlan();
              self._renderer.setGoal(worldPos.x, worldPos.y);
            }
            self._startSingleGuide({
              id: 'free_' + Date.now(), name: '地图目标点',
              x: worldPos.x, y: worldPos.y, yaw: yaw, explainText: ''
            });
            wx.showToast({ title: '已发送目标点', icon: 'success' });
          } else if (res.tapIndex === 1) {
            if (!self._hasFreshMapPose()) {
              wx.showToast({ title: '地图定位数据未就绪', icon: 'none' });
              return;
            }
            var mapYaw = getApp().globalData.carState.mapYaw || 0;
            self.setData({
              showAdd: true, newName: '', waypointNameError: '', newExplainText: '', editingWaypointId: '',
              selectedIcon: '📍',
              waypointYawDeg: Math.round(mapYaw * 180 / Math.PI),
              editingWaypointNeedsCalibration: false,
              waypointPoseText: '(' + worldPos.x.toFixed(2) + ', ' + worldPos.y.toFixed(2) + ')'
            });
          }
        }
      });
    } else {
      // 建图模式直接添加点位
      if (!this._hasFreshMapPose()) {
        wx.showToast({ title: '地图定位数据未就绪', icon: 'none' });
        return;
      }
      var yawDeg = Math.round((getApp().globalData.carState.mapYaw || 0) * 180 / Math.PI);
      this.setData({
        showAdd: true, newName: '', waypointNameError: '', newExplainText: '', editingWaypointId: '',
        selectedIcon: '📍', waypointYawDeg: yawDeg,
        editingWaypointNeedsCalibration: false,
        waypointPoseText: '(' + worldPos.x.toFixed(2) + ', ' + worldPos.y.toFixed(2) + ')'
      });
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

  _hasFreshMapPose: function() {
    return ros.hasFreshMapPose(2000);
  },

  _getFreshMapToOdom: function() {
    var transform = getApp().globalData.carState.mapToOdom;
    if (!transform || Date.now() - Number(transform.receivedAt || 0) > 2000) return null;
    return transform;
  },

  _clearInitialPoseTimers: function() {
    var timers = this._initialPoseTimers || [];
    for (var i = 0; i < timers.length; i++) clearTimeout(timers[i]);
    this._initialPoseTimers = [];
  },

  _captureMappingLocalization: function() {
    if (!this.data.mappingActive || !this.data.mapLoaded ||
        this._mappingLocalizationCaptured || !this._mappingSessionKey ||
        !this._hasFreshMapPose()) return;
    var cs = getApp().globalData.carState || {};
    var draft = storage.getLocalizationPose(this._mappingSessionKey);
    var projected = draft && storage.transformOdomPose(
      draft.capturedOdomPose, this._getFreshMapToOdom());
    if (!projected && Date.now() - this._mappingStartedAt <= 3000) {
      projected = { x: cs.mapX, y: cs.mapY, yaw: cs.mapYaw };
    }
    if (!projected) return;
    storage.saveLocalizationPose(this._mappingSessionKey, {
      x: projected.x, y: projected.y, yaw: projected.yaw,
      capturedOdomPose: draft && draft.capturedOdomPose,
      source: 'mapping_start', draft: true
    });
    this._mappingLocalizationCaptured = true;
  },

  // ============ 数据处理 ============

  _onData: function(data) {
    var app = getApp();
    switch (data.type) {
      case 'odom':
        app.globalData.carState.x = data.x;
        app.globalData.carState.y = data.y;
        app.globalData.carState.yaw = data.yaw;
        app.globalData.carState.vx = data.vx;
        break;
      case 'map':
        if (this._renderer) {
          this._renderer.updateMap(data);
          var info = this._renderer.getMapInfo();
          var count = this.data.mapUpdateCount + 1;
          var hasData = !!info.hasData;
          var pendingLoad = this.data.mode === 'nav' ? this._pendingMapLoad : null;
          var commitsPendingMap = hasData && pendingLoad && pendingLoad.serviceSettled &&
            !pendingLoad.mapReceived &&
            pendingLoad.id === this._mapLoadSequence;
          if (commitsPendingMap) pendingLoad.mapReceived = true;
          var mapUpdate = {
            mapLoaded: this.data.mapLoaded || hasData,
            mapInfo: info.width + '×' + info.height + ' | ' + (info.resolution * 100).toFixed(1) + 'cm/px',
            mapUpdateCount: count
          };
          if (commitsPendingMap) {
            mapUpdate.currentMapName = pendingLoad.mapName;
            mapUpdate.navLoadState = 'map_ready';
          }
          var self = this;
          this.setData(mapUpdate, function() {
            if (commitsPendingMap) self._finishNavigationMapLoad(pendingLoad);
          });
          if (app.globalData.mapState) {
            app.globalData.mapState.loaded = mapUpdate.mapLoaded;
            if (commitsPendingMap) app.globalData.mapState.mapName = pendingLoad.mapName;
          }
          // 🔧 首帧地图数据到达时，自动居中并开启跟踪（建图和导航模式都适用）
          if (hasData && count === 1) {
            this._renderer.autoFit();
            this._renderer.setFollowCar(true);
            this.setData({ followCar: true });
          }
          if (hasData) this._captureMappingLocalization();
          if (hasData) this._restoreMapOverlays();
        }
        break;
      case 'feature_status':
        this._handleFeatureStatus(data.data);
        break;
      case 'amcl_pose':
        // AMCL is retained for diagnostics; /map_pose is the coordinate source.
        break;
      case 'map_pose':
        this.setData({
          currentX: data.x.toFixed(2),
          currentY: data.y.toFixed(2),
          currentYaw: (data.yaw * 180 / Math.PI).toFixed(1)
        });
        if (this._renderer) this._renderer.updateCarPose(data.x, data.y, data.yaw);
        this._captureMappingLocalization();
        if (this.data.localizationStatus === 'locating' &&
            data.receivedAt >= this._localizationSentAt + 500 &&
            this._recordLocalizationSample(data)) {
          this._clearInitialPoseTimers();
          this._localizationAttempts = 0;
          this.setData({
            localizationStatus: 'ready',
            navLoadState: this.data.mode === 'nav' ? 'localization_ready' : this.data.navLoadState
          });
          if (this.data.mode === 'nav' && this.data.currentMapName && this.data.navigationSessionId) {
            this._activateNavigationMap(
              this.data.currentMapName, this.data.navigationSessionId, true);
          }
          wx.showToast({ title: '定位完成', icon: 'success' });
        }
        break;
      case 'plan':
        // Nav2 全局规划路径 — 更新渲染器显示导航路径线
        if (this._renderer) {
          this._renderer.updatePlan(data.poses);
        }
        break;
      case 'nav_status':
        // Arrival is decided by tour_guide's ActionClient result, not this
        // historical Nav2 status array.
        break;
      case 'guide_status':
        this._handleGuideStatus(data.status || {});
        break;
      case 'guide_catalog_status':
        this._handleGuideCatalogStatus(data.status || {});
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

  _handleGuideStatus: function(status) {
    var mapState = getApp().globalData.mapState || {};
    if (!mapState.loaded || !mapState.localizationReady ||
        !status.mapName || !status.sessionId ||
        status.mapName !== mapState.mapName ||
        status.sessionId !== mapState.sessionId) return;
    var labels = {
      starting: '准备导航', navigating: '前往中', explaining: '讲解中', waiting_next: '等待下一站',
      waiting_clearance: '等待人员让行 ' + Number(status.promptCount || 0) + '/3',
      paused: '已暂停', failed: '需要处理', completed: '已完成', stopped: '已停止'
    };
    if (status.reason === 'person_blocking_path') {
      status.reason = '前方人员占用行驶路径，车辆已停车';
    } else if (status.reason === 'person_blocked_after_3_prompts') {
      status.reason = '人员持续阻挡，本次导航失败';
    } else if (status.reason === 'person_cleared') {
      status.reason = '人员已离开，正在恢复导航';
    }
    status.displayIndex = Math.min((status.index || 0) + 1, status.total || 0);
    status.label = labels[status.state] || '空闲';
    var taskActive = [
      'starting', 'navigating', 'explaining', 'waiting_next',
      'waiting_clearance', 'paused', 'failed'
    ].indexOf(status.state) >= 0;
    this.setData({
      guideStatus: status,
      guideVisible: taskActive,
      navigating: taskActive
    });
    var app = getApp();
    app.globalData.guideStatus = status;
    app.globalData.navigating = taskActive;
    // Keep persistent markers independent of the active red navigation goal.
    this._restoreMapOverlays();

    if (!taskActive) {
      clearTimeout(this._navTimeout);
      this._navTimeout = null;
      clearInterval(this._poseSaveInterval);
      this._poseSaveInterval = null;
      if (this._renderer) this._renderer.clearPlan();
      if (status.state === 'completed') {
        var cs = app.globalData.carState || {};
        if (this.data.currentMapName && (cs.mapX != null || cs.mapY != null)) {
          storage.saveLastKnownPose(this.data.currentMapName, cs.mapX, cs.mapY, cs.mapYaw);
        }
        wx.showToast({ title: '导览已完成', icon: 'success' });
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
          this._invalidateNavigationContext(true);
          this.setData({ mode: 'mapping', modeLabel: '建图模式' });
        }.bind(this)
      });
      return;
    }
    this._invalidateNavigationContext(true);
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
    this._invalidateNavigationContext(true);
    this._mapLoadSequence++;
    this._pendingMapLoad = null;
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    wx.hideLoading();
    this._clearInitialPoseTimers();
    ros.clearMapPose();
    this._mappingLocalizationCaptured = false;
    this._mappingStartedAt = Date.now();
    this._mappingSessionKey = '__mapping__:' + Date.now() + ':' + Math.floor(Math.random() * 10000);
    storage.deleteStaleMappingWaypoints(this._mappingSessionKey);
    var startState = getApp().globalData.carState || {};
    storage.saveLocalizationPose(this._mappingSessionKey, {
      x: 0, y: 0, yaw: 0,
      capturedOdomPose: {
        x: Number(startState.x) || 0,
        y: Number(startState.y) || 0,
        yaw: Number(startState.yaw) || 0
      },
      source: 'mapping_start', draft: true
    });
    // 重置渲染器状态，清除旧地图
    if (this._renderer) {
      this._renderer.reset();
      this._renderer.setMappingActive(true);
    }
    this.setData({ mapLoaded: false, navLoadState: 'idle', mapUpdateCount: 0 });

    // 订阅地图话题
    this._subscribeMap();

    // 🔧 如果正在导航中，先停止导航再启动建图（避免 Nav2 和 SLAM 冲突）
    if (this.data.navigating) {
      ros.cancelNavigation();
      clearTimeout(this._navTimeout);
      this._navTimeout = null;
      clearInterval(this._poseSaveInterval);
      this._poseSaveInterval = null;
      this.setData({ navigating: false });
      getApp().globalData.navigating = false;
    }
    // 只通过 r3plus_manager 启动 SLAM（会自动清理冲突节点和残留进程）
    ros.startSlam(function(res) {
      if (res && (res.success === true || res.result === true || res.result === 0)) {
        self.setData({ mappingActive: true });
        ros.sendUserActive();
        // 通知机器人端用户正在遥控，暂停语音控制的运动指令避免 /cmd_vel 冲突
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
    if (ros.connected) {
      ros.emergencyStop();
      ros.publishUserControl('idle');
    }
    this._mappingManualActive = false;

    // 完成停止后的清理工作（重置渲染器、切回导航模式）
    var finishStop = function() {
      self._discardMappingDraft();
      self.setData({ mappingActive: false, mapUpdateCount: 0, mapLoaded: false });
      if (self._renderer) {
        self._renderer.setMappingActive(false);
        self._renderer.reset();
      }
      // 🔧 取消地图话题订阅，避免后台持续接收无用数据
      // 清理超时定时器
      clearTimeout(self._mapLoadTimeout);
      self._mapLoadTimeout = null;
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
            self.setData({ showSaveMap: true, newMapName: '', mapNameError: '' });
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

  _discardMappingDraft: function() {
    if (!this._mappingSessionKey) return;
    storage.deleteWaypointsByMap(this._mappingSessionKey);
    this._mappingSessionKey = null;
    this._loadWaypoints();
  },

  // ============ 地图管理 ============

  onShowMapPicker: function() {
    this._loadMapList();
    this.setData({ showMapPicker: true });
    this._syncRemoteMaps();
  },

  onRefreshMapList: function() {
    if (!ros.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }
    this._syncRemoteMaps();
  },

  _syncRemoteMaps: function() {
    var self = this;
    if (!ros.connected || this._remoteMapSyncInFlight) return;
    this._remoteMapSyncInFlight = true;
    ros.listRemoteMaps(function(res) {
      self._remoteMapSyncInFlight = false;
      if (!res || !res.success) {
        console.warn('[map] remote map sync failed:', res && res.message);
        return;
      }
      var changes = storage.reconcileRemoteMaps(res.items);
      var removed = changes.removedMapNames || [];
      var activeName = self.data.currentMapName ||
        ((getApp().globalData.mapState || {}).mapName || '');
      if (removed.indexOf(activeName) >= 0) {
        self._invalidateNavigationContext(true);
        self.setData({
          currentMapName: null, navigationSessionId: '', mapLoaded: false,
          localizationStatus: 'idle', navLoadState: 'idle', navigating: false
        });
      }
      self._loadMapList();
      self._loadWaypoints();
      self._loadTourRoutes();
      self._syncGuideCatalog();
    });
  },

  _deleteMapFromRobot: function(mapItem) {
    var self = this;
    if (this.data.mappingActive) {
      wx.showToast({ title: '建图中不能删除地图', icon: 'none' });
      return;
    }
    if (!ros.connected) {
      wx.showToast({ title: '请先连接小车再删除地图', icon: 'none' });
      return;
    }
    var activeMapName = this.data.currentMapName ||
      ((getApp().globalData.mapState || {}).mapName || '');
    var deleteRemote = function() {
      wx.showLoading({ title: '正在删除地图...', mask: true });
      ros.deleteRemoteMap(mapItem.mapName, function(result) {
        wx.hideLoading();
        if (!result || !result.success) {
          wx.showToast({
            title: (result && result.message) || '车端地图删除失败',
            icon: 'none', duration: 3000
          });
          return;
        }
        storage.deleteMapDataByName(mapItem.mapName);
        self._loadMapList();
        self._loadWaypoints();
        self._loadTourRoutes();
        self._syncGuideCatalog();
        wx.showToast({ title: '地图已删除', icon: 'success' });
      });
    };
    if (mapItem.mapName !== activeMapName) {
      deleteRemote();
      return;
    }
    self._invalidateNavigationContext(true);
    self.setData({
      currentMapName: null, navigationSessionId: '', mapLoaded: false,
      localizationStatus: 'idle', navLoadState: 'idle', navigating: false
    });
    ros.terminateNode('navigation', function(stopResult) {
      var values = stopResult && stopResult.values ? stopResult.values : stopResult;
      if (values && values.success === false) {
        wx.showToast({ title: values.message || '请先停止导航', icon: 'none' });
        return;
      }
      deleteRemote();
    });
  },

  onHideMapPicker: function() {
    this.setData({ showMapPicker: false });
  },

  _scheduleMapSubscriptionRetry: function(loadId) {
    var self = this;
    clearTimeout(this._mapLoadTimeout);
    var retry = function() {
      var pending = self._pendingMapLoad;
      if (!pending || pending.id !== loadId || loadId !== self._mapLoadSequence ||
          self.data.navLoadState !== 'starting') return;
      ros.refreshMapSubscription();
      self._mapSubscribed = true;
      pending.retryCount = (pending.retryCount || 0) + 1;
      if (pending.retryCount === 8 && !pending.waitNoticeShown) {
        pending.waitNoticeShown = true;
        wx.hideLoading();
        wx.showToast({ title: '地图仍在加载，请稍候', icon: 'none', duration: 3000 });
      }
      self._mapLoadTimeout = setTimeout(retry, pending.retryCount < 8 ? 6000 : 8000);
    };
    // rosbridge on the robot derives QoS from publishers already present at
    // subscription creation. map_server publishes /map shortly after Nav2
    // starts, so subscribing earlier produces a volatile subscription
    // that cannot receive the cached map frame.
    this._mapLoadTimeout = setTimeout(retry, 4000);
  },

  _finishNavigationMapLoad: function(load) {
    if (!load || load.id !== this._mapLoadSequence) return;
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    this._pendingMapLoad = null;
    wx.hideLoading();
    storage.saveLastMap(load.mapName);
    this._activateNavigationMap(load.mapName, load.sessionId, false);
    var self = this;
    this.setData({
      showMapPicker: false,
      currentMapName: load.mapName,
      navigationSessionId: load.sessionId,
      mapLoaded: true,
      navLoadState: 'map_ready'
    }, function() {
      // Bind the map scope before rebuilding persistent waypoint markers.
      self._loadWaypoints();
      self._loadTourRoutes();
    });
    ros.subscribeAmclPose();
    ros.subscribePlan();
    ros.subscribeGuideStatus(LISTENER_ID);
    this._prepareLocalization(load.mapName);
    wx.showToast({ title: '地图已加载，请确认定位', icon: 'none', duration: 3000 });
  },

  _rejectNavigationMapLoad: function(loadId, message) {
    if (loadId !== this._mapLoadSequence) return;
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    this._pendingMapLoad = null;
    wx.hideLoading();
    if (this._renderer) this._renderer.reset();
    this._invalidateNavigationContext(true);
    this.setData({
      showMapPicker: false,
      currentMapName: null,
      navigationSessionId: '',
      mapLoaded: false,
      navLoadState: 'rejected',
      mapUpdateCount: 0
    });
    var title = (message || '').indexOf('Map file not found') >= 0 ?
      '地图文件不存在，请删除后重新建图' : (message || '导航启动失败，请重试');
    wx.showToast({ title: title, icon: 'none', duration: 4000 });
  },

  onSelectMap: function(e) {
    var self = this;
    var idx = e.currentTarget.dataset.index;
    var mapItem = this.data.mapList[idx];
    if (!mapItem) return;
    // The manager starts pose-graph localization with this map's own mapping
    // start, never with odom or a previous navigation session.
    var launchLocalizationPose = this._getOrCreateLocalizationPose(mapItem.mapName);

    if (!this.data.connected) {
      wx.showToast({ title: '请先连接小车', icon: 'none' });
      return;
    }

    var loadId = ++this._mapLoadSequence;
    clearTimeout(this._mapLoadTimeout);
    this._mapLoadTimeout = null;
    this._pendingMapLoad = {
      id: loadId,
      mapName: mapItem.mapName,
      sessionId: 'nav_' + Date.now() + '_' + loadId,
      startedAt: Date.now(),
      retryCount: 0,
      mapReceived: false,
      serviceSettled: false
    };

    // 加载前重置渲染器和页面状态，旧请求回调由 loadId 自动失效。
    if (this._renderer) {
      this._renderer.reset();
    }
    this._clearInitialPoseTimers();
    ros.clearMapPose();
    this._localizationSamples = [];
    this._localizationAttempts = 0;
    this.setData({
      // Bind the selected map immediately. The OccupancyGrid may arrive
      // later, but point and navigation state must already have a map scope.
      currentMapName: mapItem.mapName, mapLoaded: false, mapUpdateCount: 0,
      navLoadState: 'starting', showMapPicker: false,
      localizationPose: null, localizationStatus: 'idle',
      localizationPickMode: false, showLocalizationConfirm: false
    });
    this._invalidateNavigationContext(true);
    this._loadWaypoints();
    this._loadTourRoutes();

    // Keep the stream active while navigation starts so the first map frame
    // cannot arrive before the page subscribes.
    this._subscribeMap();
    wx.showLoading({ title: '加载地图并启动导航...', mask: true });
    // loadMap 内部会通过 r3plus_manager 传入地图路径启动导航
    ros.loadMap(mapItem.mapName, {
      localizationPose: launchLocalizationPose
    }, function(res) {
      if (loadId !== self._mapLoadSequence || self.data.navLoadState === 'map_ready' ||
          self.data.navLoadState === 'localization_ready') return;
      if (res && res.success === false && !res.pending) {
        self._rejectNavigationMapLoad(loadId, res.message);
        return;
      }
      if (self._pendingMapLoad && self._pendingMapLoad.id === loadId) {
        self._pendingMapLoad.serviceSettled = true;
      }
      if (res && res.pending) {
        wx.hideLoading();
        wx.showToast({ title: '导航仍在启动，请稍候', icon: 'none', duration: 3000 });
      } else {
        wx.showLoading({ title: '等待地图数据...', mask: true });
      }
      ros.refreshMapSubscription();
      self._mapSubscribed = true;
      self._scheduleMapSubscriptionRetry(loadId);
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
          self._deleteMapFromRobot(mapItem);
          return;
          if (mapItem.mapName === getApp().globalData.mapState.mapName) {
            self._invalidateNavigationContext(true);
            self.setData({
              currentMapName: null, navigationSessionId: '', mapLoaded: false,
              localizationStatus: 'idle', navLoadState: 'idle'
            });
          }
          storage.deleteMap(mapItem.id);
          // 🔧 同时删除该地图关联的所有点位
          if (mapItem.mapName) {
            storage.deleteWaypointsByMap(mapItem.mapName);
          }
          self._loadMapList();
          self._loadWaypoints();
          self._loadTourRoutes();
        }
      }
    });
  },

  // 保存地图弹窗
  onSaveMapInput: function(e) {
    var value = e.detail.value;
    var conflict = storage.findMapByName(value);
    this.setData({
      newMapName: value,
      mapNameError: conflict ? '地图名称已存在' : ''
    });
  },

  onSaveMapConfirm: function() {
    var self = this;
    var name = storage.normalizeName(this.data.newMapName);
    if (!name) { wx.showToast({ title: '请输入地图名称', icon: 'none' }); return; }
    if (storage.findMapByName(name)) {
      this.setData({ mapNameError: '地图名称已存在' });
      wx.showToast({ title: '地图名称已存在', icon: 'none' });
      return;
    }

    var doSave = function() {
      wx.showLoading({ title: '保存中...', mask: true });
      // 🔧 修复：此时 SLAM 还活着，/slam_toolbox/save_map 服务可用
      // 🔧 文件名安全化：使用 map_时间戳 作为 ROS 端文件名，避免中文/空格问题
      var safeMapName = 'map_' + Date.now();
      ros.saveMap(safeMapName, function(res) {
        wx.hideLoading();
        // slam_toolbox SaveMap response: RESULT_SUCCESS is exactly 0.
        if (!res || (res.result !== 0 && res.result !== true)) {
          wx.showToast({ title: '地图保存失败，请重试', icon: 'none', duration: 3000 });
          return;
        }

        if (!storage.addMap({
          name: name,
          mapName: safeMapName,
          localizationEngine: 'slam_toolbox',
          poseGraphName: safeMapName
        })) {
          self.setData({ mapNameError: '地图名称已存在' });
          wx.showToast({ title: '地图名称已存在', icon: 'none' });
          return;
        }
        storage.saveLastMap(safeMapName);
        // Finalize only this mapping session. Mapping-time points stay
        // provisional until recaptured against the saved map.
        if (self._mappingSessionKey) {
          storage.finalizeMappingData(
            self._mappingSessionKey, safeMapName);
        }
        self._mappingSessionKey = null;
        self.setData({ showSaveMap: false, currentMapName: safeMapName });
        var app = getApp();
        if (app.globalData.mapState) app.globalData.mapState.mapName = safeMapName;
        self._loadMapList();
        self._loadWaypoints();
        self._loadTourRoutes();
        wx.showToast({ title: '地图已保存', icon: 'success' });

        // Stop SLAM only after the map files were confirmed saved.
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
            self.setData({ mode: 'nav', modeLabel: '导航模式' });
          });
        }
      });
    };

    doSave();
  },

  onSaveMapCancel: function() {
    this._discardMappingDraft();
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

  _refreshWaypointLayer: function() {
    if (!this._renderer) return;
    // Rendering must read storage directly. setData is asynchronous and guide
    // status updates can otherwise leave the canvas with only the active goal.
    var mapName = this.data.mode === 'mapping' && this._mappingSessionKey ?
      this._mappingSessionKey : this.data.currentMapName;
    // Mapping drafts are not part of the saved-map list. Read them by their
    // session key, while navigation uses the map-aware legacy-safe accessor.
    var stored = mapName ?
      (this.data.mode === 'mapping' && this._mappingSessionKey ?
        storage.getWaypoints(mapName) : storage.getWaypointsForMap(mapName)) : [];
    var drawable = [];
    for (var i = 0; i < stored.length; i++) {
      var item = stored[i] || {};
      if (item.x === null || item.x === undefined || item.x === '' ||
          item.y === null || item.y === undefined || item.y === '') continue;
      var x = Number(item.x);
      var y = Number(item.y);
      if (!isFinite(x) || !isFinite(y)) continue;
      var yaw = Number(item.yaw);
      drawable.push({
        id: item.id,
        name: item.name,
        x: x,
        y: y,
        yaw: isFinite(yaw) ? yaw : 0,
        needsCalibration: item.calibrationState === 'needs_recalibration',
        isDraft: item.calibrationState === 'draft' || item.draft === true
      });
    }
    this._renderer.updateWaypoints(drawable);
  },

  _restoreMapOverlays: function() {
    if (!this._renderer) return;
    this._refreshWaypointLayer();

    // A renderer reset happens while selecting a map. ROS may not publish a
    // second pose immediately, so restore the marker from its fresh cache.
    var car = getApp().globalData.carState || {};
    if (this._hasFreshMapPose()) {
      this._renderer.updateCarPose(car.mapX, car.mapY, car.mapYaw);
    } else {
      this._renderer.clearCarPose();
    }

    var mapState = getApp().globalData.mapState || {};
    var cachedPlan = ros.getCachedData && ros.getCachedData('plan');
    if (cachedPlan && cachedPlan.poses && this.data.mode === 'nav' &&
        mapState.loaded && mapState.mapName === this.data.currentMapName) {
      this._renderer.updatePlan(cachedPlan.poses);
    }
  },

  _loadWaypoints: function() {
    var mapName = this.data.currentMapName;
    var raw;
    if (this.data.mode === 'mapping' && this._mappingSessionKey) {
      raw = storage.getWaypoints(this._mappingSessionKey);
    } else if (mapName) {
      raw = storage.getWaypointsForMap(mapName);
    } else {
      raw = [];
    }
    var list = [];
    for (var k = 0; k < raw.length; k++) {
      var w = raw[k];
      var x = Number(w.x);
      var y = Number(w.y);
      var yaw = Number(w.yaw);
      var drawable = isFinite(x) && isFinite(y);
      if (!isFinite(yaw)) yaw = 0;
      list.push({
        id: w.id, name: w.name, icon: w.icon, time: w.time,
        xStr: drawable ? x.toFixed(2) : '--',
        yStr: drawable ? y.toFixed(2) : '--',
        yawStr: (yaw * 180 / Math.PI).toFixed(1),
        x: x, y: y, yaw: yaw, drawable: drawable,
        mapName: w.mapName || null,
        explainText: w.explainText || '',
        hasExplain: !!(w.explainText && w.explainText.trim()),
        poseVersion: w.poseVersion,
        frameId: w.frameId,
        calibrationState: w.calibrationState || 'needs_recalibration',
        needsCalibration: w.calibrationState === 'needs_recalibration',
        isDraft: w.calibrationState === 'draft' || w.draft === true,
        capturedOdomPose: w.capturedOdomPose || null
      });
    }
    this.setData({ waypoints: list });
    this._restoreMapOverlays();
    this._syncGuideCatalog();
  },

  _loadTourRoutes: function() {
    var mapName = this.data.currentMapName;
    var routes = mapName ? storage.getTourRoutes(mapName) : [];
    var waypointMap = {};
    var allWaypoints = storage.getWaypoints();
    for (var i = 0; i < allWaypoints.length; i++) waypointMap[allWaypoints[i].id] = allWaypoints[i];
    var viewRoutes = [];
    for (var r = 0; r < routes.length; r++) {
      var route = routes[r];
      var names = [];
      var ids = route.waypointIds || [];
      for (var j = 0; j < ids.length; j++) {
        if (waypointMap[ids[j]]) names.push(waypointMap[ids[j]].name);
      }
      viewRoutes.push({
        id: route.id, name: route.name, mapName: route.mapName,
        waypointIds: ids, pointCount: names.length, pointNames: names.join(' → '),
        createdAt: route.createdAt, updatedAt: route.updatedAt
      });
    }
    this.setData({ tourRoutes: viewRoutes });
    this._syncGuideCatalog();
  },

  _syncGuideCatalog: function() {
    voiceRuntime.pushGuideContext();
    voiceRuntime.pushTTSConfig();
    var state = getApp().globalData.mapState || {};
    if (!state.loaded || !state.localizationReady || !state.mapName || !state.sessionId) {
      clearInterval(this._guideCatalogRetryTimer);
      this._guideCatalogRetryTimer = null;
      this._guideCatalogRetryKey = '';
      return;
    }
    var key = state.mapName + ':' + state.sessionId;
    if (this._guideCatalogRetryTimer && this._guideCatalogRetryKey === key) return;
    clearInterval(this._guideCatalogRetryTimer);
    this._guideCatalogRetryKey = key;
    var self = this;
    var attempts = 0;
    this._guideCatalogRetryTimer = setInterval(function() {
      attempts++;
      var cached = ros.getCachedData && ros.getCachedData('guide_catalog_status');
      var status = cached && cached.status;
      if (status && status.accepted === true &&
          status.mapName === state.mapName && status.sessionId === state.sessionId) {
        self._handleGuideCatalogStatus(status);
        return;
      }
      if (attempts >= 20) {
        clearInterval(self._guideCatalogRetryTimer);
        self._guideCatalogRetryTimer = null;
        return;
      }
      voiceRuntime.pushGuideContext();
    }, 1000);
  },

  _handleGuideCatalogStatus: function(status) {
    var state = getApp().globalData.mapState || {};
    if (!status || status.accepted !== true ||
        status.mapName !== state.mapName || status.sessionId !== state.sessionId) return;
    clearInterval(this._guideCatalogRetryTimer);
    this._guideCatalogRetryTimer = null;
    this._guideCatalogRetryKey = status.mapName + ':' + status.sessionId;
  },

  _ensureGuideReady: function(callback) {
    var self = this;
    var token = ++this._guideReadyToken;
    var deadline = Date.now() + 40000;
    var poll = function() {
      if (token !== self._guideReadyToken) return;
      var cached = ros.getCachedData && ros.getCachedData('guide_status');
      var status = cached && cached.status;
      var alive = status && status.instanceId &&
        Date.now() - Number(status.receivedAt || status.aliveAt || 0) <= 3500;
      if (alive && status.navReady === true) {
        callback(true, status);
        return;
      }
      if (Date.now() >= deadline) {
        callback(false, status || {});
        return;
      }
      setTimeout(poll, 250);
    };
    ros.startFeature('guide', function(result) {
      var values = result && (result.values || result);
      if (values && values.success === false) {
        callback(false, { reason: values.message || '导览控制器启动失败' });
        return;
      }
      poll();
    });
  },

  _prepareLocalization: function(mapName) {
    var anchor = this._getOrCreateLocalizationPose(mapName);
    anchor = this._repairOutOfBoundsLocalization(mapName, anchor);
    var valid = this._isValidLocalizationPose(anchor) && this._isPoseInsideMap(anchor);
    this.setData({
      localizationPose: valid ? this._formatLocalizationPose(anchor) : null,
      localizationStatus: valid ? 'needs_confirm' : 'invalid',
      localizationPickMode: false,
      showLocalizationConfirm: true
    });
  },

  _isValidLocalizationPose: function(anchor) {
    return !!anchor && isFinite(Number(anchor.x)) &&
      isFinite(Number(anchor.y)) && isFinite(Number(anchor.yaw));
  },

  _isPoseInsideMap: function(pose) {
    if (!this._renderer || !pose) return false;
    var info = this._renderer.getMapInfo();
    if (!info || !info.hasData || !info.width || !info.height || !info.resolution) return false;
    var minX = Number(info.originX) || 0;
    var minY = Number(info.originY) || 0;
    var maxX = minX + Number(info.width) * Number(info.resolution);
    var maxY = minY + Number(info.height) * Number(info.resolution);
    var x = Number(pose.x);
    var y = Number(pose.y);
    return isFinite(x) && isFinite(y) && x >= minX && x <= maxX && y >= minY && y <= maxY;
  },

  _repairOutOfBoundsLocalization: function(mapName, anchor) {
    if (!this._isValidLocalizationPose(anchor) || this._isPoseInsideMap(anchor)) return anchor;
    if (anchor.source === 'manual') return anchor;
    var repaired = {
      x: 0,
      y: 0,
      yaw: Number(anchor.yaw) || 0,
      source: 'mapping_start_repaired',
      poseVersion: 3
    };
    if (!this._isPoseInsideMap(repaired)) return anchor;
    storage.saveLocalizationPose(mapName, repaired);
    return storage.getLocalizationPose(mapName);
  },

  _normalizeLocalizationAngle: function(angle) {
    var normalized = Number(angle) || 0;
    while (normalized > Math.PI) normalized -= 2 * Math.PI;
    while (normalized < -Math.PI) normalized += 2 * Math.PI;
    return normalized;
  },

  _isLocalizationCandidate: function(pose) {
    if (!this._isPoseInsideMap(pose)) return false;
    var anchor = this.data.localizationPose;
    if (!this._isValidLocalizationPose(anchor)) return false;
    var dx = Number(pose.x) - Number(anchor.x);
    var dy = Number(pose.y) - Number(anchor.y);
    var yawError = Math.abs(this._normalizeLocalizationAngle(
      Number(pose.yaw) - Number(anchor.yaw)));
    return Math.sqrt(dx * dx + dy * dy) <= 1.2 && yawError <= Math.PI / 4;
  },

  _recordLocalizationSample: function(pose) {
    if (!this._isLocalizationCandidate(pose)) {
      this._localizationSamples = [];
      return false;
    }
    var now = Number(pose.receivedAt) || Date.now();
    var samples = this._localizationSamples || [];
    samples.push({ x: Number(pose.x), y: Number(pose.y), yaw: Number(pose.yaw), at: now });
    while (samples.length && now - samples[0].at > 1100) samples.shift();
    this._localizationSamples = samples;
    if (samples.length < 8 || now - samples[0].at < 700) return false;

    var meanX = 0;
    var meanY = 0;
    var sinYaw = 0;
    var cosYaw = 0;
    for (var i = 0; i < samples.length; i++) {
      meanX += samples[i].x;
      meanY += samples[i].y;
      sinYaw += Math.sin(samples[i].yaw);
      cosYaw += Math.cos(samples[i].yaw);
    }
    meanX /= samples.length;
    meanY /= samples.length;
    var meanYaw = Math.atan2(sinYaw, cosYaw);
    for (var j = 0; j < samples.length; j++) {
      var sampleDx = samples[j].x - meanX;
      var sampleDy = samples[j].y - meanY;
      if (Math.sqrt(sampleDx * sampleDx + sampleDy * sampleDy) > 0.12 ||
          Math.abs(this._normalizeLocalizationAngle(samples[j].yaw - meanYaw)) > Math.PI / 18) {
        return false;
      }
    }
    return true;
  },

  _getOrCreateLocalizationPose: function(mapName) {
    if (!mapName) return null;
    var anchor = storage.getLocalizationPose(mapName);
    if (anchor) {
      if (!anchor.source) {
        anchor.source = 'mapping_start';
        storage.saveLocalizationPose(mapName, anchor);
        anchor = storage.getLocalizationPose(mapName);
      }
      return anchor;
    }
    anchor = {
      mapName: mapName, x: 0, y: 0, yaw: 0,
      source: 'legacy_origin', poseVersion: 2
    };
    storage.saveLocalizationPose(mapName, anchor);
    return storage.getLocalizationPose(mapName);
  },

  _ensureLocalizationReady: function() {
    if (this.data.mode !== 'nav') return true;
    if (this.data.localizationStatus === 'ready') return true;
    var anchor = this._getOrCreateLocalizationPose(this.data.currentMapName);
    anchor = this._repairOutOfBoundsLocalization(this.data.currentMapName, anchor);
    if (!this._isValidLocalizationPose(anchor) || !this._isPoseInsideMap(anchor)) {
      wx.showToast({ title: '建图起点超出地图范围', icon: 'none' });
      return false;
    }
    this.setData({
      localizationPose: this._formatLocalizationPose(anchor),
      showLocalizationConfirm: true,
      localizationStatus: 'needs_confirm'
    });
    return false;
  },

  onShowLocalizationConfirm: function() {
    if (!this.data.currentMapName) {
      wx.showToast({ title: '请先加载地图', icon: 'none' });
      return;
    }
    var anchor = this._getOrCreateLocalizationPose(this.data.currentMapName);
    anchor = this._repairOutOfBoundsLocalization(this.data.currentMapName, anchor);
    if (!this._isValidLocalizationPose(anchor) || !this._isPoseInsideMap(anchor)) {
      wx.showToast({ title: '建图起点超出地图范围', icon: 'none' });
      return;
    }
    this.setData({ localizationPose: this._formatLocalizationPose(anchor), showLocalizationConfirm: true });
  },

  _formatLocalizationPose: function(anchor) {
    return {
      mapName: anchor.mapName,
      x: Number(anchor.x) || 0,
      y: Number(anchor.y) || 0,
      yaw: Number(anchor.yaw) || 0,
      source: anchor.source || 'manual',
      sourceLabel: anchor.source === 'legacy_origin' ? '旧地图建图原点' :
        (anchor.source === 'manual' ? '手动修正点' :
          (anchor.source === 'mapping_start_repaired' ? '自动修复的建图起点' : '建图起始点')),
      xStr: (Number(anchor.x) || 0).toFixed(2),
      yStr: (Number(anchor.y) || 0).toFixed(2),
      yawStr: ((Number(anchor.yaw) || 0) * 180 / Math.PI).toFixed(1)
    };
  },

  onHideLocalizationConfirm: function() {
    this.setData({ showLocalizationConfirm: false });
  },

  onConfirmLocalization: function() {
    var self = this;
    var anchor = this.data.localizationPose || storage.getLocalizationPose(this.data.currentMapName);
    if (!this.data.mapLoaded) {
      wx.showToast({ title: '地图数据尚未加载', icon: 'none' });
      return;
    }
    if (!this._isValidLocalizationPose(anchor) || !this._isPoseInsideMap(anchor)) {
      wx.showToast({ title: '建图起点超出地图范围', icon: 'none' });
      return;
    }
    this._clearInitialPoseTimers();
    ros.clearMapPose();
    this._localizationSamples = [];
    this._localizationAttempts += 1;
    this._localizationSentAt = Date.now();
    this._activateNavigationMap(
      this.data.currentMapName, this.data.navigationSessionId, false);
    this.setData({ showLocalizationConfirm: false, localizationStatus: 'locating' });
    var send = function() {
      if (self.data.localizationStatus !== 'locating') return;
      ros.sendInitialPose(anchor.x, anchor.y, anchor.yaw);
    };
    send();
    this._initialPoseTimers = [
      setTimeout(send, 1000),
      setTimeout(send, 2000),
      setTimeout(function() {
        if (self.data.localizationStatus === 'locating') {
          self.setData({ localizationStatus: self._localizationAttempts >= 3 ? 'failed' : 'recovery' });
          wx.showToast({ title: '定位未确认，请检查车辆位置', icon: 'none' });
        }
      }, 7000)
    ];
  },

  onStartLocalizationPick: function() {
    if (!this.data.currentMapName || !this.data.mapLoaded) {
      wx.showToast({ title: '请先加载地图', icon: 'none' });
      return;
    }
    this.setData({
      showLocalizationConfirm: false,
      localizationPickMode: true,
      localizationStatus: 'missing'
    });
    wx.showToast({ title: '请长按地图选择定位点', icon: 'none' });
  },

  onHideLocalizationEditor: function() {
    this.setData({ showLocalizationEditor: false, localizationPickMode: true });
  },

  onLocalizationYawChange: function(e) {
    this.setData({ localizationYawDeg: Number(e.detail.value) || 0 });
  },

  onSaveLocalization: function() {
    var mapName = this.data.currentMapName;
    var pose = {
      x: Number(this.data.localizationX),
      y: Number(this.data.localizationY),
      yaw: Number(this.data.localizationYawDeg) * Math.PI / 180,
      source: 'manual'
    };
    storage.saveLocalizationPose(mapName, pose);
    var saved = storage.getLocalizationPose(mapName);
    this.setData({
      showLocalizationEditor: false,
      localizationPickMode: false,
      localizationPose: this._formatLocalizationPose(saved),
      localizationStatus: 'needs_confirm',
      showLocalizationConfirm: true
    });
  },

  _loadMapList: function() {
    var raw = storage.getMapList();
    this.setData({ mapList: raw });
  },

  _canCaptureFinalMapPose: function() {
    if (this.data.mode !== 'nav') {
      wx.showToast({ title: '请在导航模式下重新采集', icon: 'none' });
      return false;
    }
    if (this.data.navLoadState === 'starting') {
      wx.showToast({ title: '导航仍在启动，请稍候', icon: 'none' });
      return false;
    }
    if (!this.data.mapLoaded) {
      wx.showToast({ title: '地图数据尚未加载', icon: 'none' });
      return false;
    }
    if (!this.data.currentMapName) {
      wx.showToast({ title: '当前地图未绑定，请重新加载', icon: 'none' });
      return false;
    }
    if (!this._ensureLocalizationReady()) return false;
    if (!this._hasFreshMapPose()) {
      wx.showToast({ title: '地图定位数据未就绪', icon: 'none' });
      return false;
    }
    return true;
  },

  onShowAdd: function() {
    if (this.data.mode === 'mapping' && (!this.data.mappingActive || !this._mappingSessionKey)) {
      wx.showToast({ title: '请先开始建图', icon: 'none' });
      return;
    }
    if (this.data.mode === 'nav') {
      if (!this._canCaptureFinalMapPose()) return;
    } else if (!this._hasFreshMapPose()) {
      wx.showToast({ title: '地图定位数据未就绪', icon: 'none' });
      return;
    }
    var cs = getApp().globalData.carState;
    this._pendingWaypointPos = null; // 从当前位置保存
    // 建图模式下关闭点位列表弹窗
    if (this.data.showWaypointList) {
      this.setData({ showWaypointList: false });
    }
    this.setData({
      showAdd: true,
      newName: '',
      waypointNameError: '',
      newExplainText: '',
      editingWaypointId: '',
      selectedIcon: '📍',
      waypointYawDeg: Math.round(cs.mapYaw * 180 / Math.PI),
      editingWaypointNeedsCalibration: false,
      waypointPoseText: '(' + this.data.currentX + ', ' + this.data.currentY + ') θ=' + this.data.currentYaw + '°'
    });
  },

  onHideAdd: function() { this.setData({ showAdd: false }); },
  onModalMaskTap: function() {},
  onModalContentTap: function() {},
  _getWaypointNameScope: function() {
    if (this.data.editingWaypointId) {
      var all = storage.getWaypoints();
      for (var i = 0; i < all.length; i++) {
        if (all[i].id === this.data.editingWaypointId) return all[i].mapName || null;
      }
    }
    return this.data.mode === 'mapping' && this._mappingSessionKey ?
      this._mappingSessionKey : (this.data.currentMapName || null);
  },
  onNameInput: function(e) {
    var value = e.detail.value;
    var conflict = storage.findWaypointByName(
      value, this._getWaypointNameScope(), this.data.editingWaypointId);
    this.setData({
      newName: value,
      waypointNameError: conflict ? '当前地图中已存在同名点位' : ''
    });
  },
  onExplainInput: function(e) { this.setData({ newExplainText: e.detail.value }); },
  onIconSelect: function(e) { this.setData({ selectedIcon: this.data.icons[e.currentTarget.dataset.index] }); },
  onWaypointYawChange: function(e) { this.setData({ waypointYawDeg: Number(e.detail.value) || 0 }); },

  onEditWaypoint: function(e) {
    var wp = this.data.waypoints[e.currentTarget.dataset.index];
    this.setData({
      showWaypointList: false,
      showAdd: true,
      editingWaypointId: wp.id,
      newName: wp.name,
      waypointNameError: '',
      newExplainText: wp.explainText || '',
      selectedIcon: wp.icon || '📍',
      waypointYawDeg: Math.round(wp.yaw * 180 / Math.PI),
      editingWaypointNeedsCalibration: !!wp.needsCalibration,
      waypointPoseText: '(' + wp.xStr + ', ' + wp.yStr + ') θ=' + wp.yawStr + '°'
    });
  },

  onSave: function() {
    var normalizedName = storage.normalizeName(this.data.newName);
    if (!normalizedName) { wx.showToast({ title: '请输入名称', icon: 'none' }); return; }
    if (storage.findWaypointByName(
        normalizedName, this._getWaypointNameScope(), this.data.editingWaypointId)) {
      this.setData({ waypointNameError: '当前地图中已存在同名点位' });
      wx.showToast({ title: '点位名称已存在', icon: 'none' });
      return;
    }

    if (this.data.editingWaypointId) {
      var editedYaw = Number(this.data.waypointYawDeg) * Math.PI / 180;
      var existingPoints = storage.getWaypoints();
      var previous = null;
      for (var ep = 0; ep < existingPoints.length; ep++) {
        if (existingPoints[ep].id === this.data.editingWaypointId) previous = existingPoints[ep];
      }
      var updates = {
        name: normalizedName,
        icon: this.data.selectedIcon,
        explainText: (this.data.newExplainText || '').trim(),
        yaw: editedYaw
      };
      if (previous && previous.captureMode === 'current_pose') {
        updates.yawOffset = (Number(previous.yawOffset) || 0) + editedYaw - (Number(previous.yaw) || 0);
      }
      if (!storage.updateWaypoint(this.data.editingWaypointId, updates)) {
        this.setData({ waypointNameError: '当前地图中已存在同名点位' });
        return;
      }
      this.setData({ showAdd: false, editingWaypointId: '' });
      this._loadWaypoints();
      this._loadTourRoutes();
      wx.showToast({ title: '已更新', icon: 'success' });
      return;
    }

    var x, y;
    var yaw = Number(this.data.waypointYawDeg) * Math.PI / 180;
    var cs = getApp().globalData.carState;
    if (this.data.mode === 'nav') {
      if (!this._canCaptureFinalMapPose()) return;
    } else if (!this._hasFreshMapPose()) {
      wx.showToast({ title: '地图定位数据未就绪', icon: 'none' });
      return;
    }
    if (this._pendingWaypointPos) {
      // 从地图长按位置保存 — 坐标已在 map 帧下（由 screenToWorld 转换）
      x = this._pendingWaypointPos.x;
      y = this._pendingWaypointPos.y;
    } else {
      x = cs.mapX;
      y = cs.mapY;
    }

    var currentMapName = this.data.mode === 'mapping' && this._mappingSessionKey
      ? this._mappingSessionKey : (this.data.currentMapName || null);
    var savedWaypoint = storage.addWaypoint({
      name: normalizedName,
      icon: this.data.selectedIcon,
      x: x, y: y, yaw: yaw,
      mapName: currentMapName,
      explainText: (this.data.newExplainText || '').trim(),
      frameId: 'map',
      poseVersion: 2,
      calibrationState: this.data.mode === 'mapping' ? 'draft' : 'valid',
      captureMode: this._pendingWaypointPos ? 'map_tap' : 'current_pose',
      yawOffset: this._pendingWaypointPos ? 0 : yaw - cs.mapYaw,
      capturedOdomPose: this._pendingWaypointPos ? null : {
        x: cs.x || 0, y: cs.y || 0, yaw: cs.yaw || 0
      }
    });
    if (!savedWaypoint) {
      this.setData({ waypointNameError: '当前地图中已存在同名点位' });
      return;
    }
    this.setData({ showAdd: false, waypointNameError: '' });
    this._loadWaypoints();
    this._loadTourRoutes();
    this._syncGuideCatalog();
    wx.showToast({ title: '已保存' });
  },

  onRecalibrateWaypoint: function() {
    if (!this.data.editingWaypointId) return;
    if (!this._canCaptureFinalMapPose()) return;
    var cs = getApp().globalData.carState;
    storage.updateWaypoint(this.data.editingWaypointId, {
      x: cs.mapX, y: cs.mapY, yaw: cs.mapYaw,
      frameId: 'map', poseVersion: 2, calibrationState: 'valid',
      captureMode: 'current_pose',
      yawOffset: 0,
      capturedOdomPose: { x: cs.x || 0, y: cs.y || 0, yaw: cs.yaw || 0 }
    });
    this.setData({ showAdd: false, editingWaypointId: '', editingWaypointNeedsCalibration: false });
    this._loadWaypoints();
    this._loadTourRoutes();
    wx.showToast({ title: '位置已重新采集', icon: 'success' });
  },

  _startSingleGuide: function(wp) {
    if (!this._ensureLocalizationReady()) return false;
    if (wp.calibrationState === 'needs_recalibration') {
      wx.showToast({ title: '该点位需要重新采集', icon: 'none' });
      return false;
    }
    var mapName = this.data.currentMapName || wp.mapName || '';
    var self = this;
    this.setData({
      navigating: true,
      guideVisible: true,
      guideStatus: {
        requestId: '', state: 'starting', label: '等待导览控制器',
        mapName: mapName, sessionId: this.data.navigationSessionId,
        waypointName: wp.name || '目标点', index: 0, displayIndex: 1, total: 1, reason: ''
      }
    });
    getApp().globalData.navigating = true;
    this._ensureGuideReady(function(ready, status) {
      if (!ready) {
        self.setData({ navigating: false, guideVisible: true,
          guideStatus: Object.assign({}, self.data.guideStatus, {
            state: 'failed', label: '导览控制器未就绪',
            reason: status.reason || 'Nav2 Action Server 未就绪'
          })
        });
        getApp().globalData.navigating = false;
        wx.showToast({ title: status.reason || '导览控制器未就绪', icon: 'none' });
        return;
      }
      var requestId = ros.sendGuideCommand('start_single', {
        mapName: mapName,
        sessionId: self.data.navigationSessionId,
        guideConfig: storage.getTourGuideConfig(mapName), waypoint: {
          id: wp.id || ('point_' + Date.now()),
          name: wp.name || '目标点',
          x: Number(wp.x) || 0,
          y: Number(wp.y) || 0,
          yaw: Number(wp.yaw) || 0,
          explainText: wp.explainText || '',
          calibrationState: wp.calibrationState || 'valid'
        }
      });
      self.setData({ guideStatus: Object.assign({}, self.data.guideStatus, {
        requestId: requestId, label: '准备导航'
      }) });
    });
    return true;
  },

  // 前往点位
  onGoTo: function(e) {
    var wp = this.data.waypoints[e.currentTarget.dataset.index];
    var self = this;
    if (!this.data.connected) { wx.showToast({ title: '请先连接小车', icon: 'none' }); return; }
    if (!this.data.mapLoaded) { wx.showToast({ title: '请先加载地图', icon: 'none' }); return; }
    if (wp.needsCalibration) { wx.showToast({ title: '请先重新采集该点位', icon: 'none' }); return; }
    if (!this._ensureLocalizationReady()) return;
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
          self._startSingleGuide(wp);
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
      success: function(r) {
        if (r.confirm) {
          storage.deleteWaypoint(wp.id);
          self._loadWaypoints();
          self._loadTourRoutes();
        }
      }
    });
  },

  // 回原点
  // 回原点固定为地图坐标 (0, 0, 0)，不复用定位点或普通点位。
  onGoHome: function() {
    if (!this.data.connected) { wx.showToast({ title: '请先连接小车', icon: 'none' }); return; }
    if (!this.data.mapLoaded) { wx.showToast({ title: '请先加载地图', icon: 'none' }); return; }
    if (!this._ensureLocalizationReady()) return;
    if (this._renderer) {
      this._renderer.clearPlan();
      this._renderer.setGoal(0, 0);
    }
    this._startSingleGuide({
      id: 'origin', name: '原点', x: 0, y: 0, yaw: 0,
      explainText: '', calibrationState: 'valid'
    });
    wx.showToast({ title: '已发送：返回原点', icon: 'success' });
  },

  // 停止导航 — 取消 Nav2 目标 + 恢复语音控制
  onStopNavigation: function() {
    if (!this.data.connected) return;
    ros.sendGuideCommand('stop');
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

  // ============ 展厅导览路线 ============

  onShowRoutes: function() {
    if (!this.data.currentMapName) {
      wx.showToast({ title: '请先加载已保存地图', icon: 'none' });
      return;
    }
    this._loadTourRoutes();
    this.setData({ showRouteList: true });
  },

  onHideRoutes: function() { this.setData({ showRouteList: false }); },

  _buildRouteEditorPoints: function(waypointIds) {
    var orderMap = {};
    for (var i = 0; i < waypointIds.length; i++) orderMap[waypointIds[i]] = i + 1;
    var points = [];
    for (var j = 0; j < this.data.waypoints.length; j++) {
      var wp = this.data.waypoints[j];
      points.push({
        id: wp.id, name: wp.name, icon: wp.icon,
        hasExplain: wp.hasExplain,
        needsCalibration: wp.needsCalibration,
        selected: !!orderMap[wp.id], order: orderMap[wp.id] || 0
      });
    }
    return points;
  },

  onNewRoute: function() {
    if (!this.data.waypoints.length) {
      wx.showToast({ title: '请先保存点位', icon: 'none' });
      return;
    }
    this.setData({
      showRouteList: false, showRouteEditor: true,
      editingRouteId: '', routeName: '', routeNameError: '',
      routeEditorPoints: this._buildRouteEditorPoints([])
    });
  },

  onEditRoute: function(e) {
    var route = this.data.tourRoutes[e.currentTarget.dataset.index];
    this.setData({
      showRouteList: false, showRouteEditor: true,
      editingRouteId: route.id, routeName: route.name,
      routeNameError: '',
      routeEditorPoints: this._buildRouteEditorPoints(route.waypointIds || [])
    });
  },

  onHideRouteEditor: function() {
    this.setData({ showRouteEditor: false, editingRouteId: '' });
  },

  onRouteNameInput: function(e) {
    var value = e.detail.value;
    var conflict = storage.findTourRouteByName(
      value, this.data.currentMapName, this.data.editingRouteId);
    this.setData({
      routeName: value,
      routeNameError: conflict ? '当前地图中已存在同名路线' : ''
    });
  },

  _normalizeRoutePoints: function(points) {
    var selected = points.filter(function(point) { return point.selected; });
    selected.sort(function(a, b) { return a.order - b.order; });
    for (var i = 0; i < selected.length; i++) selected[i].order = i + 1;
    return points;
  },

  onToggleRoutePoint: function(e) {
    var index = e.currentTarget.dataset.index;
    var points = this.data.routeEditorPoints.slice();
    var point = points[index];
    if (point.selected) {
      point.selected = false;
      point.order = 0;
    } else {
      var maxOrder = 0;
      for (var i = 0; i < points.length; i++) maxOrder = Math.max(maxOrder, points[i].order || 0);
      point.selected = true;
      point.order = maxOrder + 1;
    }
    this.setData({ routeEditorPoints: this._normalizeRoutePoints(points) });
  },

  _moveRoutePoint: function(index, delta) {
    var points = this.data.routeEditorPoints.slice();
    var point = points[index];
    if (!point || !point.selected) return;
    var selected = points.filter(function(item) { return item.selected; });
    selected.sort(function(a, b) { return a.order - b.order; });
    var position = -1;
    for (var i = 0; i < selected.length; i++) if (selected[i].id === point.id) position = i;
    var target = position + delta;
    if (position < 0 || target < 0 || target >= selected.length) return;
    var oldOrder = selected[position].order;
    selected[position].order = selected[target].order;
    selected[target].order = oldOrder;
    this.setData({ routeEditorPoints: points });
  },

  onRoutePointUp: function(e) { this._moveRoutePoint(e.currentTarget.dataset.index, -1); },
  onRoutePointDown: function(e) { this._moveRoutePoint(e.currentTarget.dataset.index, 1); },

  onSaveRoute: function() {
    var name = storage.normalizeName(this.data.routeName);
    if (!name) { wx.showToast({ title: '请输入路线名称', icon: 'none' }); return; }
    if (storage.findTourRouteByName(name, this.data.currentMapName, this.data.editingRouteId)) {
      this.setData({ routeNameError: '当前地图中已存在同名路线' });
      wx.showToast({ title: '路线名称已存在', icon: 'none' });
      return;
    }
    var selected = this.data.routeEditorPoints.filter(function(point) { return point.selected; });
    selected.sort(function(a, b) { return a.order - b.order; });
    if (!selected.length) { wx.showToast({ title: '至少选择一个点位', icon: 'none' }); return; }
    var waypointIds = selected.map(function(point) { return point.id; });
    var saved = false;
    if (this.data.editingRouteId) {
      saved = storage.updateTourRoute(this.data.editingRouteId, { name: name, waypointIds: waypointIds });
    } else {
      saved = !!storage.addTourRoute({ name: name, mapName: this.data.currentMapName, waypointIds: waypointIds });
    }
    if (!saved) {
      this.setData({ routeNameError: '当前地图中已存在同名路线' });
      return;
    }
    this.setData({ showRouteEditor: false, editingRouteId: '', routeNameError: '' });
    this._loadTourRoutes();
    wx.showToast({ title: '路线已保存', icon: 'success' });
  },

  onDeleteRoute: function(e) {
    var route = this.data.tourRoutes[e.currentTarget.dataset.index];
    var self = this;
    wx.showModal({
      title: '删除路线', content: '确认删除“' + route.name + '”？',
      confirmText: '删除', confirmColor: '#ff4757',
      success: function(result) {
        if (!result.confirm) return;
        storage.deleteTourRoute(route.id);
        self._loadTourRoutes();
      }
    });
  },

  onStartRoute: function(e) {
    if (!this.data.connected || !this.data.mapLoaded) {
      wx.showToast({ title: '请先连接并加载地图', icon: 'none' });
      return;
    }
    if (!this._ensureLocalizationReady()) return;
    var route = this.data.tourRoutes[e.currentTarget.dataset.index];
    var waypointMap = {};
    var all = storage.getWaypoints(this.data.currentMapName);
    for (var i = 0; i < all.length; i++) waypointMap[all[i].id] = all[i];
    var routeWaypoints = [];
    for (var j = 0; j < route.waypointIds.length; j++) {
      if (waypointMap[route.waypointIds[j]]) routeWaypoints.push(waypointMap[route.waypointIds[j]]);
    }
    if (!routeWaypoints.length || routeWaypoints.length !== route.waypointIds.length) {
      wx.showToast({ title: '路线中存在无效点位，请编辑路线', icon: 'none' });
      return;
    }
    for (var k = 0; k < routeWaypoints.length; k++) {
      if (routeWaypoints[k].calibrationState === 'needs_recalibration') {
        wx.showToast({ title: '路线中有待校准点位', icon: 'none' });
        return;
      }
    }
    var self = this;
    this.setData({
      showRouteList: false, navigating: true, guideVisible: true,
      guideStatus: {
        requestId: '', state: 'starting', label: '等待导览控制器',
        mapName: this.data.currentMapName, sessionId: this.data.navigationSessionId,
        waypointName: routeWaypoints[0].name, index: 0,
        displayIndex: 1, total: routeWaypoints.length, reason: ''
      }
    });
    getApp().globalData.navigating = true;
    this._ensureGuideReady(function(ready, status) {
      if (!ready) {
        self.setData({ navigating: false, guideVisible: true,
          guideStatus: Object.assign({}, self.data.guideStatus, {
            state: 'failed', label: '导览控制器未就绪',
            reason: status.reason || 'Nav2 Action Server 未就绪'
          })
        });
        getApp().globalData.navigating = false;
        wx.showToast({ title: status.reason || '导览控制器未就绪', icon: 'none' });
        return;
      }
      var requestId = ros.sendGuideCommand('start_route', {
        routeId: route.id, mapName: self.data.currentMapName,
        sessionId: self.data.navigationSessionId,
        guideConfig: storage.getTourGuideConfig(self.data.currentMapName),
        waypoints: routeWaypoints
      });
      self.setData({ guideStatus: Object.assign({}, self.data.guideStatus, {
        requestId: requestId, label: '准备导航'
      }) });
    });
  },

  onGuidePause: function() { ros.sendGuideCommand('pause'); },
  onGuideResume: function() { ros.sendGuideCommand('resume'); },
  onGuideRetry: function() { ros.sendGuideCommand('retry'); },
  onGuideSkip: function() { ros.sendGuideCommand('skip'); },
  onGuideNext: function() { ros.sendGuideCommand('next'); },
  onGuideStop: function() { ros.sendGuideCommand('stop'); },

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
    var isMoving = Math.abs(m.vx) > 0.005 || Math.abs(m.omega) > 0.005;
    if (isMoving && !this._mappingManualActive) {
      this._mappingManualActive = true;
      ros.publishUserControl('active');
    } else if (!isMoving && this._mappingManualActive) {
      this._mappingManualActive = false;
    }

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
