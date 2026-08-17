/**
 * Canvas 地图渲染引擎 (ES5) — 精致矢量风格版
 * 
 * 渲染策略（逐像素着色 + 矢量轮廓线）：
 *   - 遍历 OccupancyGrid 数据，逐像素着色：
 *     - 已扫描空闲 (0~49)：浅色
 *     - 障碍物 (50~100)：深色
 *     - 未扫描 (-1)：深色（与背景色一致）
 *   - 用 Marching Squares 提取障碍物轮廓 → 平滑曲线描边
 *   - 轨迹：Chaikin 平滑
 *   - 图标：多层质感绘制
 */

// ============ 颜色定义 ============

var COLOR_BG = '#0e1025';           // 背景/未扫描区域
var COLOR_FREE = '#cdd8ec';         // 已扫描空闲区域
var COLOR_OCC = '#1c2040';          // 障碍物填充
var COLOR_OCC_EDGE = '#00d4f5';     // 轮廓线亮色
var COLOR_GRID = 'rgba(100,140,200,0.04)';
var COLOR_GRID_MAJOR = 'rgba(100,140,200,0.08)';
var COLOR_WAYPOINT = '#ff9f0a';
var COLOR_GOAL = '#ff453a';
var COLOR_TRAIL_OUTER = 'rgba(0,229,160,0.35)';
var COLOR_TRAIL_CORE = 'rgba(0,229,160,0.75)';
var COLOR_TRAIL_START = 'rgba(0,229,160,0.9)';
var COLOR_SCALE_BAR = 'rgba(255,255,255,0.45)';
var COLOR_SCALE_TEXT = 'rgba(255,255,255,0.55)';

// 动画时间
var _animTime = 0;
var _animFrame = null;
function _startAnimLoop() {
  if (_animFrame) return;
  function tick() {
    _animTime = Date.now() / 1000;
    _animFrame = setTimeout(tick, 50);
  }
  tick();
}
_startAnimLoop();

function MapRenderer() {
  this._canvas = null;
  this._ctx = null;
  this._dpr = 1;
  this._logicalW = 0;
  this._logicalH = 0;
  this._mapData = null;
  this._mapWidth = 0;
  this._mapHeight = 0;
  this._resolution = 0.05;
  this._originX = 0;
  this._originY = 0;

  this._scale = 0;
  this._offsetX = 0;
  this._offsetY = 0;
  this._firstMapReceived = false;

  this._carX = 0;
  this._carY = 0;
  this._carYaw = 0;
  this._hasCarPose = false;

  this._trail = [];
  this._maxTrailLen = 500;

  this._waypoints = [];
  this._goalX = null;
  this._goalY = null;
  this._planPoints = [];

  this._touchStartX = 0;
  this._touchStartY = 0;
  this._touchStartOffsetX = 0;
  this._touchStartOffsetY = 0;
  this._lastPinchDist = 0;
  this._isPinching = false;

  this._velocityX = 0;
  this._velocityY = 0;
  this._inertiaTimer = null;
  this._lastMoveTime = 0;
  this._lastMoveX = 0;
  this._lastMoveY = 0;

  this._lastTapTime = 0;
  this._lastTapX = 0;
  this._lastTapY = 0;

  this._followCar = false;
  this._mappingActive = false;

  this._renderPending = false;
  this._renderTimer = null;

  // 矢量化数据
  this._occEdgeSegs = null;      // 障碍物边缘线段（Marching Squares 原始输出）
  this._occEdgeSegsSmooth = null; // 平滑后的边缘线段
  this._mapDirty = true;
}

MapRenderer.prototype.reset = function() {
  this._mapData = null;
  this._mapWidth = 0;
  this._mapHeight = 0;
  this._resolution = 0.05;
  this._originX = 0;
  this._originY = 0;
  this._firstMapReceived = false;
  this._occEdgeSegs = null;
  this._occEdgeSegsSmooth = null;
  this._mapDirty = true;
  this._scale = 0;
  this._offsetX = 0;
  this._offsetY = 0;
  this._goalX = null;
  this._goalY = null;
  this._planPoints = [];
  this._trail = [];
  this._hasCarPose = false;
  this._requestRender();
};

MapRenderer.prototype.init = function(canvas, logicalW, logicalH, dpr) {
  this._canvas = canvas;
  this._ctx = canvas.getContext('2d');
  this._dpr = dpr || 1;
  this._logicalW = logicalW || (canvas.width / this._dpr);
  this._logicalH = logicalH || (canvas.height / this._dpr);
  if (this._firstMapReceived && this._scale === 0) {
    this._autoFit();
  }
  this._requestRender();
};

MapRenderer.prototype.setOffscreen = function() {};
MapRenderer.prototype.enableFallback = function() {};

// ============ 地图数据更新 ============

MapRenderer.prototype.updateMap = function(mapMsg) {
  var info = mapMsg.info || {};
  this._resolution = info.resolution || 0.05;
  this._mapWidth = info.width || 0;
  this._mapHeight = info.height || 0;

  var origin = info.origin || {};
  var originPos = origin.position || {};
  this._originX = originPos.x || 0;
  this._originY = originPos.y || 0;

  var rawData = mapMsg.data;
  if (typeof rawData === 'string') {
    rawData = this._base64ToInt8Array(rawData);
  }
  this._mapData = rawData;
  this._mapDirty = true;

  if (!this._firstMapReceived && this._mapWidth > 0) {
    this._firstMapReceived = true;
    this._autoFit();
  }
  this._requestRender();
};

MapRenderer.prototype._base64ToInt8Array = function(b64str) {
  try {
    // 微信小程序优先使用 wx.base64ToArrayBuffer（高效且稳定）
    if (typeof wx !== 'undefined' && wx.base64ToArrayBuffer) {
      var ab = wx.base64ToArrayBuffer(b64str);
      return new Int8Array(ab);
    }
    // 纯 JS base64 解码回退（atob 在微信小程序中不可用）
    var lookup = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';
    var len = b64str.length;
    // 去除 padding 的 '='
    var padLen = 0;
    if (b64str.charAt(len - 1) === '=') padLen++;
    if (b64str.charAt(len - 2) === '=') padLen++;
    var byteLen = (len * 3 / 4) - padLen;
    var arr = new Int8Array(byteLen);
    var byteIdx = 0;
    for (var i = 0; i < len; i += 4) {
      var enc1 = lookup.indexOf(b64str.charAt(i));
      var enc2 = lookup.indexOf(b64str.charAt(i + 1));
      var enc3 = b64str.charAt(i + 2) === '=' ? 0 : lookup.indexOf(b64str.charAt(i + 2));
      var enc4 = b64str.charAt(i + 3) === '=' ? 0 : lookup.indexOf(b64str.charAt(i + 3));
      var chr1 = (enc1 << 2) | (enc2 >> 4);
      var chr2 = ((enc2 & 15) << 4) | (enc3 >> 2);
      var chr3 = ((enc3 & 3) << 6) | enc4;
      arr[byteIdx++] = chr1;
      if (byteIdx < byteLen) arr[byteIdx++] = chr2;
      if (byteIdx < byteLen) arr[byteIdx++] = chr3;
    }
    return arr;
  } catch (e) {
    console.warn('[MapRenderer] base64 decode failed:', e);
    return [];
  }
};

// ============ 小车 / 点位 / 目标 ============

MapRenderer.prototype.updateCarPose = function(x, y, yaw) {
  if (!isFinite(Number(x)) || !isFinite(Number(y)) || !isFinite(Number(yaw))) return;
  this._carX = x;
  this._carY = y;
  this._carYaw = yaw;
  this._hasCarPose = true;

  var last = this._trail.length > 0 ? this._trail[this._trail.length - 1] : null;
  if (!last) {
    this._trail.push({ x: x, y: y });
  } else if (last === null) {
    // 上一个点是断点标记，直接添加新点
    this._trail.push({ x: x, y: y });
  } else {
    var dx = x - last.x;
    var dy = y - last.y;
    var dist = Math.sqrt(dx * dx + dy * dy);
    if (dist > 0.01) {
      // 🔧 跳变检测：AMCL 重定位时距离突然跳变，插入 null 断点避免乱线
      if (dist > 0.3) {
        this._trail.push(null); // 断点标记
        this._trail.push({ x: x, y: y });
      } else if (dist > 0.1) {
        var steps = Math.ceil(dist / 0.05);
        for (var s = 1; s < steps; s++) {
          var t = s / steps;
          this._trail.push({ x: last.x + dx * t, y: last.y + dy * t });
        }
        this._trail.push({ x: x, y: y });
      } else {
        this._trail.push({ x: x, y: y });
      }
      // 裁剪长度
      while (this._trail.length > this._maxTrailLen) {
        this._trail.shift();
      }
    }
  }

  if (this._followCar && this._scale > 0) {
    var mapPos = this.worldToMap(x, y);
    var screenPos = this.mapToScreen(mapPos.px, mapPos.py);
    var cx = this._logicalW / 2;
    var cy = this._logicalH / 2;
    var ddx = cx - screenPos.sx;
    var ddy = cy - screenPos.sy;
    if (Math.abs(ddx) > 2 || Math.abs(ddy) > 2) {
      this._offsetX += ddx * 0.3;
      this._offsetY += ddy * 0.3;
    }
  }
  this._requestRender();
};

MapRenderer.prototype.clearCarPose = function() {
  this._hasCarPose = false;
  this._trail = [];
  this._requestRender();
};

MapRenderer.prototype.updateWaypoints = function(waypoints) {
  this._waypoints = (waypoints || []).filter(function(waypoint) {
    return waypoint && isFinite(Number(waypoint.x)) && isFinite(Number(waypoint.y));
  });
  this._requestRender();
};

MapRenderer.prototype.setGoal = function(x, y) {
  this._goalX = x;
  this._goalY = y;
  this._requestRender();
};

MapRenderer.prototype.updatePlan = function(poses) {
  this._planPoints = poses || [];
  this._requestRender();
};

MapRenderer.prototype.clearPlan = function() {
  this._planPoints = [];
  this._requestRender();
};

MapRenderer.prototype.setFollowCar = function(follow) {
  this._followCar = follow;
  if (follow && this._scale > 0) {
    var mapPos = this.worldToMap(this._carX, this._carY);
    var screenPos = this.mapToScreen(mapPos.px, mapPos.py);
    this._offsetX += this._logicalW / 2 - screenPos.sx;
    this._offsetY += this._logicalH / 2 - screenPos.sy;
    this._requestRender();
  }
};

MapRenderer.prototype.getFollowCar = function() { return this._followCar; };

MapRenderer.prototype.setMappingActive = function(active) {
  this._mappingActive = !!active;
};

MapRenderer.prototype.clearTrail = function() {
  this._trail = [];
  this._requestRender();
};

// ============ 坐标转换 ============

MapRenderer.prototype.worldToMap = function(wx, wy) {
  return {
    px: (wx - this._originX) / this._resolution,
    py: (wy - this._originY) / this._resolution
  };
};

MapRenderer.prototype.mapToWorld = function(px, py) {
  return {
    x: px * this._resolution + this._originX,
    y: py * this._resolution + this._originY
  };
};

MapRenderer.prototype.mapToScreen = function(px, py) {
  return {
    sx: px * this._scale + this._offsetX,
    sy: (this._mapHeight - 1 - py) * this._scale + this._offsetY
  };
};

MapRenderer.prototype.screenToMap = function(sx, sy) {
  return {
    px: (sx - this._offsetX) / this._scale,
    py: this._mapHeight - 1 - (sy - this._offsetY) / this._scale
  };
};

MapRenderer.prototype.screenToWorld = function(sx, sy) {
  var map = this.screenToMap(sx, sy);
  return this.mapToWorld(map.px, map.py);
};

// ============ 触摸交互 ============

MapRenderer.prototype.onTouchStart = function(touches) {
  this._stopInertia();
  if (touches.length === 1) {
    this._isPinching = false;
    this._touchStartX = touches[0].x;
    this._touchStartY = touches[0].y;
    this._touchStartOffsetX = this._offsetX;
    this._touchStartOffsetY = this._offsetY;
    this._lastMoveX = touches[0].x;
    this._lastMoveY = touches[0].y;
    this._lastMoveTime = Date.now();
  } else if (touches.length === 2) {
    this._isPinching = true;
    this._lastPinchDist = this._getPinchDist(touches);
  }
};

MapRenderer.prototype.onTouchMove = function(touches) {
  if (touches.length === 1 && !this._isPinching) {
    var dx = touches[0].x - this._touchStartX;
    var dy = touches[0].y - this._touchStartY;
    this._offsetX = this._touchStartOffsetX + dx;
    this._offsetY = this._touchStartOffsetY + dy;
    var now = Date.now();
    var dt = now - this._lastMoveTime;
    if (dt > 0) {
      this._velocityX = (touches[0].x - this._lastMoveX) / dt * 16;
      this._velocityY = (touches[0].y - this._lastMoveY) / dt * 16;
    }
    this._lastMoveX = touches[0].x;
    this._lastMoveY = touches[0].y;
    this._lastMoveTime = now;
    this._followCar = false;
    this._requestRender();
  } else if (touches.length === 2) {
    this._isPinching = true;
    var dist = this._getPinchDist(touches);
    if (this._lastPinchDist > 0) {
      var scaleFactor = dist / this._lastPinchDist;
      var newScale = this._scale * scaleFactor;
      newScale = Math.max(0.3, Math.min(15, newScale));
      var cx = (touches[0].x + touches[1].x) / 2;
      var cy = (touches[0].y + touches[1].y) / 2;
      this._offsetX = cx - (cx - this._offsetX) * (newScale / this._scale);
      this._offsetY = cy - (cy - this._offsetY) * (newScale / this._scale);
      this._scale = newScale;
      this._requestRender();
    }
    this._lastPinchDist = dist;
  }
};

MapRenderer.prototype.onTouchEnd = function(touches) {
  if (touches.length < 2) {
    this._isPinching = false;
    this._lastPinchDist = 0;
  }
  if (touches.length === 1) {
    this._touchStartX = touches[0].x;
    this._touchStartY = touches[0].y;
    this._touchStartOffsetX = this._offsetX;
    this._touchStartOffsetY = this._offsetY;
    this._startInertia();
  }
};

MapRenderer.prototype.onDoubleTap = function(x, y) {
  var newScale = this._scale * 1.6;
  newScale = Math.min(15, newScale);
  this._offsetX = x - (x - this._offsetX) * (newScale / this._scale);
  this._offsetY = y - (y - this._offsetY) * (newScale / this._scale);
  this._scale = newScale;
  this._followCar = false;
  this._requestRender();
};

MapRenderer.prototype._startInertia = function() {
  if (Math.abs(this._velocityX) < 0.5 && Math.abs(this._velocityY) < 0.5) return;
  var self = this;
  var friction = 0.92;
  function step() {
    self._velocityX *= friction;
    self._velocityY *= friction;
    if (Math.abs(self._velocityX) < 0.3 && Math.abs(self._velocityY) < 0.3) {
      self._stopInertia();
      return;
    }
    self._offsetX += self._velocityX;
    self._offsetY += self._velocityY;
    self._requestRender();
    self._inertiaTimer = setTimeout(step, 16);
  }
  this._inertiaTimer = setTimeout(step, 16);
};

MapRenderer.prototype._stopInertia = function() {
  if (this._inertiaTimer) {
    clearTimeout(this._inertiaTimer);
    this._inertiaTimer = null;
  }
  this._velocityX = 0;
  this._velocityY = 0;
};

MapRenderer.prototype.autoFit = function() {
  this._autoFit();
  this._requestRender();
};

// ============ 矢量化：提取边缘线段 ============

MapRenderer.prototype._vectorize = function() {
  var w = this._mapWidth;
  var h = this._mapHeight;
  var data = this._mapData;
  if (!data || w <= 0 || h <= 0) return;

  // 构建障碍物二值图
  var occBin = new Uint8Array(w * h);
  for (var i = 0; i < w * h; i++) {
    occBin[i] = (data[i] >= 50) ? 1 : 0;
  }

  // Marching Squares 提取所有边缘线段
  this._occEdgeSegs = [];
  for (var y = 0; y < h - 1; y++) {
    for (var x = 0; x < w - 1; x++) {
      var tl = occBin[y * w + x];
      var tr = occBin[y * w + x + 1];
      var br = occBin[(y + 1) * w + x + 1];
      var bl = occBin[(y + 1) * w + x];

      var caseIdx = (tl << 3) | (tr << 2) | (br << 1) | bl;
      var segs = _msCaseSegments(caseIdx, x, y);
      for (var s = 0; s < segs.length; s++) {
        this._occEdgeSegs.push(segs[s]);
      }
    }
  }

  // 对所有边缘线段做 Laplacian 平滑（2 轮）
  this._occEdgeSegsSmooth = _smoothSegments(this._occEdgeSegs, 2);

  this._mapDirty = false;
};

/**
 * 对线段集合做 Laplacian 平滑
 * 建立端点邻接关系，对共享端点的线段进行平滑
 */
function _smoothSegments(segs, iterations) {
  if (!segs || segs.length === 0) return [];

  // 收集所有端点
  var ptMap = {};  // key -> { x, y, count, sumX, sumY }
  for (var i = 0; i < segs.length; i++) {
    var s = segs[i];
    _addPt(ptMap, s.x1, s.y1);
    _addPt(ptMap, s.x2, s.y2);
    // 记录邻接：x1 连 x2，x2 连 x1
    _addAdj(ptMap, s.x1, s.y1, s.x2, s.y2);
    _addAdj(ptMap, s.x2, s.y2, s.x1, s.y1);
  }

  // 多轮平滑：每个端点向其邻接端点的均值移动
  for (var iter = 0; iter < iterations; iter++) {
    var newPositions = {};
    for (var key in ptMap) {
      var pt = ptMap[key];
      var adj = pt.adj || [];
      if (adj.length === 0) {
        newPositions[key] = { x: pt.x, y: pt.y };
      } else {
        var sumX = 0, sumY = 0;
        for (var a = 0; a < adj.length; a++) {
          var ak = adj[a];
          var ap = ptMap[ak];
          if (ap) { sumX += ap.x; sumY += ap.y; }
        }
        var avgX = sumX / adj.length;
        var avgY = sumY / adj.length;
        // 权重 0.5：当前位置和邻域均值的混合
        newPositions[key] = {
          x: pt.x * 0.5 + avgX * 0.5,
          y: pt.y * 0.5 + avgY * 0.5
        };
      }
    }
    // 更新位置
    for (var k in newPositions) {
      ptMap[k].x = newPositions[k].x;
      ptMap[k].y = newPositions[k].y;
    }
  }

  // 用平滑后的端点重建线段
  var result = [];
  for (var j = 0; j < segs.length; j++) {
    var seg = segs[j];
    var k1 = _ptKey(seg.x1, seg.y1);
    var k2 = _ptKey(seg.x2, seg.y2);
    var p1 = ptMap[k1] || { x: seg.x1, y: seg.y1 };
    var p2 = ptMap[k2] || { x: seg.x2, y: seg.y2 };
    result.push({ x1: p1.x, y1: p1.y, x2: p2.x, y2: p2.y });
  }
  return result;
}

function _ptKey(x, y) {
  return x.toFixed(2) + ',' + y.toFixed(2);
}

function _addPt(ptMap, x, y) {
  var k = _ptKey(x, y);
  if (!ptMap[k]) {
    ptMap[k] = { x: x, y: y, adj: [] };
  }
}

function _addAdj(ptMap, x1, y1, x2, y2) {
  var k1 = _ptKey(x1, y1);
  var k2 = _ptKey(x2, y2);
  if (ptMap[k1].adj.indexOf(k2) === -1) {
    ptMap[k1].adj.push(k2);
  }
}

/**
 * Marching Squares: 根据 case 返回轮廓线段
 */
function _msCaseSegments(caseIdx, cx, cy) {
  var segs = [];

  function topMid() { return { x: cx + 0.5, y: cy }; }
  function rightMid() { return { x: cx + 1, y: cy + 0.5 }; }
  function bottomMid() { return { x: cx + 0.5, y: cy + 1 }; }
  function leftMid() { return { x: cx, y: cy + 0.5 }; }

  function addSeg(p1, p2) {
    segs.push({ x1: p1.x, y1: p1.y, x2: p2.x, y2: p2.y });
  }

  switch (caseIdx) {
    case 0: break;
    case 1: addSeg(leftMid(), bottomMid()); break;
    case 2: addSeg(bottomMid(), rightMid()); break;
    case 3: addSeg(leftMid(), rightMid()); break;
    case 4: addSeg(topMid(), rightMid()); break;
    case 5: addSeg(topMid(), leftMid()); addSeg(bottomMid(), rightMid()); break;
    case 6: addSeg(topMid(), bottomMid()); break;
    case 7: addSeg(topMid(), leftMid()); break;
    case 8: addSeg(leftMid(), topMid()); break;
    case 9: addSeg(bottomMid(), topMid()); break;
    case 10: addSeg(rightMid(), topMid()); addSeg(leftMid(), bottomMid()); break;
    case 11: addSeg(rightMid(), topMid()); break;
    case 12: addSeg(rightMid(), leftMid()); break;
    case 13: addSeg(rightMid(), bottomMid()); break;
    case 14: addSeg(bottomMid(), leftMid()); break;
    case 15: break;
  }

  return segs;
}

// ============ 自动适配 ============

MapRenderer.prototype._autoFit = function() {
  if (!this._logicalW || !this._logicalH || this._mapWidth <= 0) return;
  var scaleX = this._logicalW / this._mapWidth;
  var scaleY = this._logicalH / this._mapHeight;
  this._scale = Math.min(scaleX, scaleY) * 0.92;
  this._offsetX = (this._logicalW - this._mapWidth * this._scale) / 2;
  this._offsetY = (this._logicalH - this._mapHeight * this._scale) / 2;
};

// ============ 渲染控制 ============

MapRenderer.prototype._requestRender = function() {
  if (this._renderPending) return;
  this._renderPending = true;
  var self = this;
  this._renderTimer = setTimeout(function() {
    self._renderPending = false;
    self._render();
  }, 50);
};

MapRenderer.prototype._render = function() {
  if (!this._ctx || !this._canvas) return;

  var ctx = this._ctx;
  var dpr = this._dpr;

  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = COLOR_BG;
  ctx.fillRect(0, 0, this._logicalW, this._logicalH);

  // 🔧 无地图数据时，建图模式仍绘制小车（等待数据时也能看到小车位置）
  if (!this._mapData || this._mapWidth <= 0) {
    if (this._mappingActive) {
      var t = _animTime;
      var s = 12;

      ctx.save();
      ctx.translate(this._logicalW / 2, this._logicalH / 2);

      // 外圈脉冲光环
      var pulseR = s * 1.8 + Math.sin(t * 2) * 2;
      var pulseAlpha = 0.12 + Math.sin(t * 2) * 0.06;
      ctx.strokeStyle = 'rgba(0,229,160,' + pulseAlpha + ')';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.arc(0, 0, pulseR, 0, Math.PI * 2);
      ctx.stroke();

      // 内圈光晕
      ctx.fillStyle = 'rgba(0,229,160,0.12)';
      ctx.beginPath();
      ctx.arc(0, 0, s * 1.3, 0, Math.PI * 2);
      ctx.fill();

      // 旋转到小车方向
      ctx.rotate(-this._carYaw + Math.PI / 2);

      this._drawCarShape(ctx, s);

      // 方向短线
      ctx.strokeStyle = 'rgba(0,229,160,0.5)';
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(0, -s * 1.2 - 1);
      ctx.lineTo(0, -s * 1.2 - s * 2);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.restore();

      // 提示文字
      ctx.fillStyle = 'rgba(255,255,255,0.2)';
      ctx.font = '12px -apple-system, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('等待建图数据...', this._logicalW / 2, this._logicalH / 2 + 40);
      ctx.textBaseline = 'alphabetic';
    }
    return;
  }

  if (this._mapDirty) {
    this._vectorize();
  }

  if (this._scale <= 0) return;

  // 1. 逐像素着色地图区域
  this._drawMapPixels(ctx);
  // 2. 网格线
  this._drawGrid(ctx);
  // 3. 障碍物边缘线
  this._drawContourLines(ctx);
  // 4. 轨迹
  this._drawTrail(ctx);
  // 4.5 导航规划路径
  this._drawPlan(ctx);
  // 5. 当前目标先绘制，保证同坐标的已保存点位和名称不会被盖住。
  this._drawGoal(ctx);
  // 6. 点位
  this._drawWaypoints(ctx);
  // 7. 小车
  this._drawCar(ctx);
  // 8. 比例尺
  this._drawScaleBar(ctx);
  // 9. 坐标轴
  this._drawCoordLabels(ctx);
};

// ============ 逐像素着色 ============

MapRenderer.prototype._drawMapPixels = function(ctx) {
  var scale = this._scale;
  var ox = this._offsetX;
  var oy = this._offsetY;
  var w = this._mapWidth;
  var h = this._mapHeight;
  var data = this._mapData;
  if (!data) return;

  // 计算可见区域（只绘制屏幕内的像素）
  var vMinPx = Math.max(0, Math.floor(-ox / scale));
  var vMaxPx = Math.min(w - 1, Math.ceil((this._logicalW - ox) / scale));
  var vMinPy_screen = oy;
  var vMaxPy_screen = oy + h * scale;
  // 不做精细裁剪，直接绘制整个地图（性能可接受，因为 fillRect 很快）

  // 遍历每个像素，按类别批量绘制
  // 先绘制所有空闲像素，再绘制所有障碍物像素
  // 未扫描像素(-1)不需要绘制（背景色已经是深色）

  var pixelW = Math.ceil(scale) + 0.5;  // 每个像素的屏幕宽度，+0.5 避免缝隙

  // 绘制空闲区域（已扫描）
  ctx.fillStyle = COLOR_FREE;
  for (var y = 0; y < h; y++) {
    var screenY = oy + (h - 1 - y) * scale;
    // 跳过屏幕外的行
    if (screenY + pixelW < 0 || screenY > this._logicalH) continue;

    // 合并连续的空闲像素为一条水平线，减少 fillRect 调用次数
    var runStart = -1;
    for (var x = 0; x <= w; x++) {
      var isFree = (x < w && data[y * w + x] >= 0 && data[y * w + x] < 50);
      if (isFree) {
        if (runStart === -1) runStart = x;
      } else {
        if (runStart !== -1) {
          var sx = ox + runStart * scale;
          var sw = (x - runStart) * scale;
          ctx.fillRect(sx, screenY, sw, pixelW);
          runStart = -1;
        }
      }
    }
  }

  // 绘制障碍物区域
  ctx.fillStyle = COLOR_OCC;
  for (var y2 = 0; y2 < h; y2++) {
    var screenY2 = oy + (h - 1 - y2) * scale;
    if (screenY2 + pixelW < 0 || screenY2 > this._logicalH) continue;

    var runStart2 = -1;
    for (var x2 = 0; x2 <= w; x2++) {
      var isOcc = (x2 < w && data[y2 * w + x2] >= 50);
      if (isOcc) {
        if (runStart2 === -1) runStart2 = x2;
      } else {
        if (runStart2 !== -1) {
          var sx2 = ox + runStart2 * scale;
          var sw2 = (x2 - runStart2) * scale;
          ctx.fillRect(sx2, screenY2, sw2, pixelW);
          runStart2 = -1;
        }
      }
    }
  }
};

// ============ 轮廓线（实心覆盖 + 发光） ============

MapRenderer.prototype._drawContourLines = function(ctx) {
  if (!this._occEdgeSegsSmooth || this._occEdgeSegsSmooth.length === 0) return;

  var scale = this._scale;
  var ox = this._offsetX;
  var oy = this._offsetY;
  var h = this._mapHeight;

  ctx.save();
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';

  // 第1层：实心宽线，用障碍物颜色覆盖锯齿
  ctx.strokeStyle = COLOR_OCC;
  ctx.lineWidth = Math.max(scale * 1.2, 3);
  ctx.beginPath();
  for (var i = 0; i < this._occEdgeSegsSmooth.length; i++) {
    var seg = this._occEdgeSegsSmooth[i];
    var sx1 = seg.x1 * scale + ox;
    var sy1 = (h - 1 - seg.y1) * scale + oy;
    var sx2 = seg.x2 * scale + ox;
    var sy2 = (h - 1 - seg.y2) * scale + oy;
    ctx.moveTo(sx1, sy1);
    ctx.lineTo(sx2, sy2);
  }
  ctx.stroke();

  // 第2层：同样宽度的空闲色线，在障碍物外侧覆盖空闲区域锯齿
  ctx.strokeStyle = COLOR_FREE;
  ctx.lineWidth = Math.max(scale * 1.2, 3);
  ctx.beginPath();
  for (var j = 0; j < this._occEdgeSegsSmooth.length; j++) {
    var seg2 = this._occEdgeSegsSmooth[j];
    var sx1b = seg2.x1 * scale + ox;
    var sy1b = (h - 1 - seg2.y1) * scale + oy;
    var sx2b = seg2.x2 * scale + ox;
    var sy2b = (h - 1 - seg2.y2) * scale + oy;
    ctx.moveTo(sx1b, sy1b);
    ctx.lineTo(sx2b, sy2b);
  }
  ctx.stroke();

  // 第3层：外光晕
  ctx.strokeStyle = 'rgba(0,212,245,0.12)';
  ctx.lineWidth = 5;
  ctx.beginPath();
  for (var k = 0; k < this._occEdgeSegsSmooth.length; k++) {
    var seg3 = this._occEdgeSegsSmooth[k];
    var sx1c = seg3.x1 * scale + ox;
    var sy1c = (h - 1 - seg3.y1) * scale + oy;
    var sx2c = seg3.x2 * scale + ox;
    var sy2c = (h - 1 - seg3.y2) * scale + oy;
    ctx.moveTo(sx1c, sy1c);
    ctx.lineTo(sx2c, sy2c);
  }
  ctx.stroke();

  // 第4层：亮色线
  ctx.strokeStyle = COLOR_OCC_EDGE;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  for (var m = 0; m < this._occEdgeSegsSmooth.length; m++) {
    var seg4 = this._occEdgeSegsSmooth[m];
    var sx1d = seg4.x1 * scale + ox;
    var sy1d = (h - 1 - seg4.y1) * scale + oy;
    var sx2d = seg4.x2 * scale + ox;
    var sy2d = (h - 1 - seg4.y2) * scale + oy;
    ctx.moveTo(sx1d, sy1d);
    ctx.lineTo(sx2d, sy2d);
  }
  ctx.stroke();

  ctx.restore();
};

// ============ 网格线 ============

MapRenderer.prototype._drawGrid = function(ctx) {
  if (this._resolution <= 0 || this._scale <= 0) return;
  var scale = this._scale;
  var gridPixels = 1 / this._resolution * scale;
  if (gridPixels < 15) return;
  var majorGridPixels = 5 / this._resolution * scale;

  ctx.strokeStyle = COLOR_GRID;
  ctx.lineWidth = 0.5;
  var startX = this._offsetX % gridPixels;
  for (var x = startX; x < this._logicalW; x += gridPixels) {
    ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, this._logicalH); ctx.stroke();
  }
  var startY = this._offsetY % gridPixels;
  for (var y = startY; y < this._logicalH; y += gridPixels) {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(this._logicalW, y); ctx.stroke();
  }

  if (majorGridPixels > 30) {
    ctx.strokeStyle = COLOR_GRID_MAJOR;
    ctx.lineWidth = 0.8;
    var majorStartX = this._offsetX % majorGridPixels;
    for (var mx = majorStartX; mx < this._logicalW; mx += majorGridPixels) {
      ctx.beginPath(); ctx.moveTo(mx, 0); ctx.lineTo(mx, this._logicalH); ctx.stroke();
    }
    var majorStartY = this._offsetY % majorGridPixels;
    for (var my = majorStartY; my < this._logicalH; my += majorGridPixels) {
      ctx.beginPath(); ctx.moveTo(0, my); ctx.lineTo(this._logicalW, my); ctx.stroke();
    }
  }
};

// ============ 轨迹线 ============

MapRenderer.prototype._drawTrail = function(ctx) {
  var trail = this._trail;
  if (trail.length < 2 || this._scale <= 0) return;

  // 🔧 按 null 断点分段，AMCL 跳变处断开避免乱线
  var segments = [];
  var current = [];
  for (var i = 0; i < trail.length; i++) {
    if (trail[i] === null) {
      if (current.length >= 2) segments.push(current);
      current = [];
    } else {
      current.push(trail[i]);
    }
  }
  if (current.length >= 2) segments.push(current);

  if (segments.length === 0) return;

  ctx.save();
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';

  for (var seg = 0; seg < segments.length; seg++) {
    var pts = [];
    for (var pi = 0; pi < segments[seg].length; pi++) {
      var mapPos = this.worldToMap(segments[seg][pi].x, segments[seg][pi].y);
      var screenPos = this.mapToScreen(mapPos.px, mapPos.py);
      pts.push([screenPos.sx, screenPos.sy]);
    }

    var smoothed = _chaikinSmooth(pts, 4);

    // 外层光晕
    ctx.strokeStyle = COLOR_TRAIL_OUTER;
    ctx.lineWidth = 6;
    ctx.beginPath();
    ctx.moveTo(smoothed[0][0], smoothed[0][1]);
    for (var j = 1; j < smoothed.length; j++) {
      ctx.lineTo(smoothed[j][0], smoothed[j][1]);
    }
    ctx.stroke();

    // 内层核心线
    ctx.lineWidth = 2.5;
    var gradient = ctx.createLinearGradient(
      smoothed[0][0], smoothed[0][1],
      smoothed[smoothed.length - 1][0], smoothed[smoothed.length - 1][1]
    );
    gradient.addColorStop(0, 'rgba(0,229,160,0.3)');
    gradient.addColorStop(0.5, COLOR_TRAIL_CORE);
    gradient.addColorStop(1, COLOR_TRAIL_START);
    ctx.strokeStyle = gradient;
    ctx.beginPath();
    ctx.moveTo(smoothed[0][0], smoothed[0][1]);
    for (var k = 1; k < smoothed.length; k++) {
      ctx.lineTo(smoothed[k][0], smoothed[k][1]);
    }
    ctx.stroke();
  }

  ctx.restore();

  // 起点标记
  ctx.fillStyle = COLOR_TRAIL_START;
  ctx.beginPath();
  ctx.arc(pts[0][0], pts[0][1], 4, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.5;
  ctx.stroke();
};

// ============ 导航规划路径 — 橙色虚线 ============

MapRenderer.prototype._drawPlan = function(ctx) {
  var poses = this._planPoints;
  if (!poses || poses.length < 2 || this._scale <= 0) return;

  // 降采样：路径点过多时每隔 N 个取一个，保持渲染性能
  var step = 1;
  if (poses.length > 200) step = Math.ceil(poses.length / 200);

  var pts = [];
  for (var i = 0; i < poses.length; i += step) {
    var mapPos = this.worldToMap(poses[i].x, poses[i].y);
    var screenPos = this.mapToScreen(mapPos.px, mapPos.py);
    pts.push([screenPos.sx, screenPos.sy]);
  }
  // 确保终点包含
  var lastPose = poses[poses.length - 1];
  var lastMapPos = this.worldToMap(lastPose.x, lastPose.y);
  var lastScreenPos = this.mapToScreen(lastMapPos.px, lastMapPos.py);
  var lastPt = pts[pts.length - 1];
  if (Math.abs(lastPt[0] - lastScreenPos.sx) > 1 || Math.abs(lastPt[1] - lastScreenPos.sy) > 1) {
    pts.push([lastScreenPos.sx, lastScreenPos.sy]);
  }

  // 轻微平滑
  var smoothed = _chaikinSmooth(pts, 2);

  ctx.save();
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';

  // 外层光晕
  ctx.strokeStyle = 'rgba(255,159,10,0.25)';
  ctx.lineWidth = 6;
  ctx.beginPath();
  ctx.moveTo(smoothed[0][0], smoothed[0][1]);
  for (var j = 1; j < smoothed.length; j++) {
    ctx.lineTo(smoothed[j][0], smoothed[j][1]);
  }
  ctx.stroke();

  // 核心虚线
  ctx.strokeStyle = 'rgba(255,159,10,0.85)';
  ctx.lineWidth = 2.5;
  ctx.setLineDash([8, 4]);
  ctx.beginPath();
  ctx.moveTo(smoothed[0][0], smoothed[0][1]);
  for (var k = 1; k < smoothed.length; k++) {
    ctx.lineTo(smoothed[k][0], smoothed[k][1]);
  }
  ctx.stroke();
  ctx.setLineDash([]);

  // 终点小圆点
  var endPt = smoothed[smoothed.length - 1];
  ctx.fillStyle = 'rgba(255,159,10,0.9)';
  ctx.beginPath();
  ctx.arc(endPt[0], endPt[1], 3, 0, Math.PI * 2);
  ctx.fill();

  ctx.restore();
};

function _chaikinSmooth(points, iterations) {
  var result = points;
  for (var iter = 0; iter < iterations; iter++) {
    var newPts = [];
    newPts.push(result[0]);
    for (var i = 0; i < result.length - 1; i++) {
      var p0 = result[i];
      var p1 = result[i + 1];
      newPts.push([p0[0] * 0.75 + p1[0] * 0.25, p0[1] * 0.75 + p1[1] * 0.25]);
      newPts.push([p0[0] * 0.25 + p1[0] * 0.75, p0[1] * 0.25 + p1[1] * 0.75]);
    }
    newPts.push(result[result.length - 1]);
    result = newPts;
  }
  return result;
}

// ============ 小车 — 多层质感 ============

MapRenderer.prototype._drawCar = function(ctx) {
  if (!this._hasCarPose || this._scale <= 0) return;
  var mapPos = this.worldToMap(this._carX, this._carY);
  var screenPos = this.mapToScreen(mapPos.px, mapPos.py);

  // 🔧 小车超出可视区域时，在边缘绘制指示箭头
  var margin = 30;
  var sx = screenPos.sx;
  var sy = screenPos.sy;
  var outX = sx < margin || sx > this._logicalW - margin;
  var outY = sy < margin || sy > this._logicalH - margin;

  if (outX || outY) {
    // 在边缘绘制指示箭头
    var edgeX = Math.max(margin, Math.min(this._logicalW - margin, sx));
    var edgeY = Math.max(margin, Math.min(this._logicalH - margin, sy));
    var angle = Math.atan2(sy - this._logicalH / 2, sx - this._logicalW / 2);

    ctx.save();
    ctx.translate(edgeX, edgeY);
    ctx.rotate(angle);

    // 箭头
    ctx.fillStyle = 'rgba(0,229,160,0.8)';
    ctx.beginPath();
    ctx.moveTo(10, 0);
    ctx.lineTo(-5, -6);
    ctx.lineTo(-5, 6);
    ctx.closePath();
    ctx.fill();

    // 光晕
    ctx.fillStyle = 'rgba(0,229,160,0.15)';
    ctx.beginPath();
    ctx.arc(0, 0, 14, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();
    return;
  }

  ctx.save();
  ctx.translate(screenPos.sx, screenPos.sy);

  // 1. 外圈脉冲光环（呼吸动画）
  var t = _animTime;
  var s = 12;
  var pulseR = s * 1.8 + Math.sin(t * 2) * 2;
  var pulseAlpha = 0.12 + Math.sin(t * 2) * 0.06;
  ctx.strokeStyle = 'rgba(0,229,160,' + pulseAlpha + ')';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(0, 0, pulseR, 0, Math.PI * 2);
  ctx.stroke();

  // 2. 内圈光晕（实心淡色圆底）
  ctx.fillStyle = 'rgba(0,229,160,0.12)';
  ctx.beginPath();
  ctx.arc(0, 0, s * 1.3, 0, Math.PI * 2);
  ctx.fill();

  // 旋转到小车方向
  ctx.rotate(-this._carYaw + Math.PI / 2);

  this._drawCarShape(ctx, s);

  // 5. 方向短线（车头延伸，精致虚线）
  ctx.strokeStyle = 'rgba(0,229,160,0.5)';
  ctx.lineWidth = 1;
  ctx.setLineDash([3, 3]);
  ctx.beginPath();
  ctx.moveTo(0, -s * 1.2 - 1);
  ctx.lineTo(0, -s * 1.2 - s * 2);
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.restore();
};

/** 绘制小车箭头形状（调用前已 translate+rotate） */
MapRenderer.prototype._drawCarShape = function(ctx, s) {
  var tipY = -s * 1.2;
  var wingY = s * 0.6;
  var wingX = s * 0.6;
  var tailY = s * 0.3;

  // 车身阴影
  ctx.fillStyle = 'rgba(0,0,0,0.15)';
  ctx.beginPath();
  ctx.moveTo(0.8, tipY + 1.2);
  ctx.lineTo(-wingX + 0.8, wingY + 1.2);
  ctx.quadraticCurveTo(-s * 0.15 + 0.8, tailY + 1.2, 0 + 0.8, wingY + 1.2);
  ctx.quadraticCurveTo(s * 0.15 + 0.8, tailY + 1.2, wingX + 0.8, wingY + 1.2);
  ctx.closePath();
  ctx.fill();

  // 车身主体 — 渐变
  var bodyGrad = ctx.createLinearGradient(0, tipY, 0, wingY);
  bodyGrad.addColorStop(0, '#00ffc8');
  bodyGrad.addColorStop(0.6, '#00e5a0');
  bodyGrad.addColorStop(1, '#00c080');
  ctx.fillStyle = bodyGrad;
  ctx.beginPath();
  ctx.moveTo(0, tipY);
  ctx.lineTo(-wingX, wingY);
  ctx.quadraticCurveTo(-s * 0.15, tailY, 0, wingY);
  ctx.quadraticCurveTo(s * 0.15, tailY, wingX, wingY);
  ctx.closePath();
  ctx.fill();

  // 车身边框
  ctx.strokeStyle = 'rgba(255,255,255,0.7)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, tipY);
  ctx.lineTo(-wingX, wingY);
  ctx.quadraticCurveTo(-s * 0.15, tailY, 0, wingY);
  ctx.quadraticCurveTo(s * 0.15, tailY, wingX, wingY);
  ctx.closePath();
  ctx.stroke();

  // 中心白点
  ctx.fillStyle = '#ffffff';
  ctx.beginPath();
  ctx.arc(0, 0, 1.8, 0, Math.PI * 2);
  ctx.fill();
};

// ============ 点位 — 小圆点标记 ============

MapRenderer.prototype._drawWaypoints = function(ctx) {
  if (this._scale <= 0) return;
  var wps = this._waypoints;

  for (var i = 0; i < wps.length; i++) {
    var wp = wps[i];
    var mapPos = this.worldToMap(wp.x, wp.y);
    var sp = this.mapToScreen(mapPos.px, mapPos.py);

    // Persistent waypoint state is visible on the map even before calibration.
    var r = 4;
    var markerColor = wp.isDraft ? '#8f7cff' :
      (wp.needsCalibration ? '#f6ad3c' : '#24d69a');
    ctx.fillStyle = markerColor;
    ctx.beginPath();
    ctx.arc(sp.sx, sp.sy, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = 'rgba(255,255,255,0.92)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(sp.sx, sp.sy, r, 0, Math.PI * 2);
    ctx.stroke();

    // Direction marker: derive the screen vector from a map-frame yaw so the
    // Y-axis inversion used by the canvas cannot mirror the saved heading.
    var headingWorld = {
      x: wp.x + Math.cos(Number(wp.yaw) || 0) * 0.3,
      y: wp.y + Math.sin(Number(wp.yaw) || 0) * 0.3
    };
    var headingMap = this.worldToMap(headingWorld.x, headingWorld.y);
    var headingScreen = this.mapToScreen(headingMap.px, headingMap.py);
    var hdx = headingScreen.sx - sp.sx;
    var hdy = headingScreen.sy - sp.sy;
    var hlen = Math.sqrt(hdx * hdx + hdy * hdy) || 1;
    var arrowLen = 12;
    var ax = sp.sx + hdx / hlen * arrowLen;
    var ay = sp.sy + hdy / hlen * arrowLen;
    ctx.strokeStyle = markerColor;
    ctx.fillStyle = ctx.strokeStyle;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(sp.sx, sp.sy);
    ctx.lineTo(ax, ay);
    ctx.stroke();
    var angle = Math.atan2(hdy, hdx);
    ctx.beginPath();
    ctx.moveTo(ax, ay);
    ctx.lineTo(ax - 5 * Math.cos(angle - 0.55), ay - 5 * Math.sin(angle - 0.55));
    ctx.lineTo(ax - 5 * Math.cos(angle + 0.55), ay - 5 * Math.sin(angle + 0.55));
    ctx.closePath();
    ctx.fill();

    // 名称标签
    if (wp.name) {
      ctx.font = '10px -apple-system, sans-serif';
      var textW = ctx.measureText(wp.name).width;
      var lx = sp.sx - textW / 2;
      var ly = sp.sy - 14;
      var pad = 4;
      ctx.fillStyle = 'rgba(0,0,0,0.5)';
      ctx.beginPath();
      ctx.roundRect(lx - pad + 0.5, ly - 10 + 0.5, textW + pad * 2, 15, 4);
      ctx.fill();
      ctx.fillStyle = '#fff';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(wp.name, lx, ly - 2);
      ctx.textBaseline = 'alphabetic';
    }
  }
};

// ============ 目标点 — 靶心样式 ============

MapRenderer.prototype._drawGoal = function(ctx) {
  if (this._goalX === null || this._goalY === null || this._scale <= 0) return;
  var mapPos = this.worldToMap(this._goalX, this._goalY);
  var sp = this.mapToScreen(mapPos.px, mapPos.py);
  var s = 14;
  var t = _animTime;

  // 1. 外层脉冲
  var pulseR = s * 2.5 + Math.sin(t * 3) * 3;
  ctx.strokeStyle = 'rgba(255,69,58,0.1)';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(sp.sx, sp.sy, pulseR, 0, Math.PI * 2);
  ctx.stroke();

  // 2. 中层脉冲
  var pulse2R = s * 1.7 + Math.sin(t * 4) * 2;
  ctx.strokeStyle = 'rgba(255,69,58,0.2)';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(sp.sx, sp.sy, pulse2R, 0, Math.PI * 2);
  ctx.stroke();

  // 3. 十字准星
  ctx.strokeStyle = COLOR_GOAL;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(sp.sx - s, sp.sy); ctx.lineTo(sp.sx - s * 0.35, sp.sy);
  ctx.moveTo(sp.sx + s * 0.35, sp.sy); ctx.lineTo(sp.sx + s, sp.sy);
  ctx.moveTo(sp.sx, sp.sy - s); ctx.lineTo(sp.sx, sp.sy - s * 0.35);
  ctx.moveTo(sp.sx, sp.sy + s * 0.35); ctx.lineTo(sp.sx, sp.sy + s);
  ctx.stroke();

  // 4. 外圈
  ctx.strokeStyle = COLOR_GOAL;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(sp.sx, sp.sy, s, 0, Math.PI * 2);
  ctx.stroke();

  // 5. 内圈
  ctx.strokeStyle = 'rgba(255,69,58,0.5)';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(sp.sx, sp.sy, s * 0.55, 0, Math.PI * 2);
  ctx.stroke();

  // 6. 中心点 — 渐变
  var goalGrad = ctx.createRadialGradient(sp.sx - 1, sp.sy - 1, 0, sp.sx, sp.sy, 4);
  goalGrad.addColorStop(0, '#ff8a80');
  goalGrad.addColorStop(1, COLOR_GOAL);
  ctx.fillStyle = goalGrad;
  ctx.beginPath();
  ctx.arc(sp.sx, sp.sy, 4, 0, Math.PI * 2);
  ctx.fill();

  // 7. 中心高光
  ctx.fillStyle = 'rgba(255,255,255,0.5)';
  ctx.beginPath();
  ctx.arc(sp.sx - 1, sp.sy - 1, 1.5, 0, Math.PI * 2);
  ctx.fill();
};

// ============ 比例尺 ============

MapRenderer.prototype._drawScaleBar = function(ctx) {
  if (this._scale <= 0 || this._resolution <= 0) return;
  var targetPixels = 80;
  var metersPerPixel = this._resolution / this._scale;
  var targetMeters = targetPixels * metersPerPixel;
  var niceValues = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50];
  var niceMeters = niceValues[0];
  for (var i = 0; i < niceValues.length; i++) {
    if (niceValues[i] <= targetMeters) niceMeters = niceValues[i];
  }
  var barPixels = niceMeters / metersPerPixel;
  var barX = 16;
  var barY = this._logicalH - 20;

  ctx.fillStyle = 'rgba(0,0,0,0.4)';
  ctx.beginPath();
  ctx.roundRect(barX - 4, barY - 18, barPixels + 8, 24, 4);
  ctx.fill();

  ctx.strokeStyle = COLOR_SCALE_BAR;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(barX, barY); ctx.lineTo(barX + barPixels, barY);
  ctx.moveTo(barX, barY - 4); ctx.lineTo(barX, barY + 4);
  ctx.moveTo(barX + barPixels, barY - 4); ctx.lineTo(barX + barPixels, barY + 4);
  ctx.stroke();

  ctx.fillStyle = COLOR_SCALE_TEXT;
  ctx.font = '10px -apple-system, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'bottom';
  var label = niceMeters >= 1 ? niceMeters + 'm' : (niceMeters * 100) + 'cm';
  ctx.fillText(label, barX + barPixels / 2, barY - 5);
  ctx.textBaseline = 'alphabetic';
};

// ============ 坐标轴标注 ============

MapRenderer.prototype._drawCoordLabels = function(ctx) {
  if (this._scale <= 0 || this._resolution <= 0) return;
  var stepMeters = 1;
  var stepPixels = stepMeters / this._resolution * this._scale;
  while (stepPixels < 60) { stepMeters *= 2; stepPixels = stepMeters / this._resolution * this._scale; }
  while (stepPixels > 200) { stepMeters /= 2; stepPixels = stepMeters / this._resolution * this._scale; }

  ctx.font = '9px -apple-system, sans-serif';
  ctx.fillStyle = 'rgba(255,255,255,0.25)';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';

  var startX = Math.ceil(this._originX / stepMeters) * stepMeters;
  for (var wx = startX; ; wx += stepMeters) {
    var mpx = (wx - this._originX) / this._resolution;
    var sx = mpx * this._scale + this._offsetX;
    if (sx > this._logicalW) break;
    if (sx < 0) continue;
    var label = wx.toFixed(wx === Math.round(wx) ? 0 : 1) + 'm';
    ctx.fillText(label, sx, this._logicalH - 6);
  }
};

// ============ 辅助 ============

MapRenderer.prototype._getPinchDist = function(touches) {
  if (touches.length < 2) return 0;
  var dx = touches[0].x - touches[1].x;
  var dy = touches[0].y - touches[1].y;
  return Math.sqrt(dx * dx + dy * dy);
};

MapRenderer.prototype.getScale = function() { return this._scale; };

MapRenderer.prototype.getMapInfo = function() {
  return {
    width: this._mapWidth,
    height: this._mapHeight,
    resolution: this._resolution,
    originX: this._originX,
    originY: this._originY,
    hasData: !!this._mapData && this._mapWidth > 0
  };
};

module.exports = MapRenderer;
