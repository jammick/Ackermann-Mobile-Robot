/**
 * 本地存储封装 (ES5)
 */

var STORAGE_KEYS = {
  CAR_PARAMS: 'carParams',
  WAYPOINTS: 'waypoints',
  TOUR_ROUTES: 'tourRoutes',
  TOUR_GUIDE_CONFIGS: 'tourGuideConfigs',
  LOCALIZATION_POSES: 'localizationPoses',
  LAST_DEVICE: 'lastDevice',
  JOYSTICK_SENSITIVITY: 'joystickSensitivity',
  CONTROL_MODE: 'controlMode',
  MAP_LIST: 'mapList',
  LAST_MAP: 'lastMap',
  FEATURE_STATES: 'featureStates',
  VOICE_PREFERENCE: 'voicePreference',
  VOICE_CONFIG: 'voiceConfig',
  TTS_CONFIG: 'ttsConfig',
  FIXED_DIALOGUES: 'fixedDialogues',
  EXHIBIT_CATALOG: 'exhibitCatalog',
  EXHIBIT_OCR_CATALOG: 'exhibitOcrCatalog',
  LAST_KNOWN_POSE: 'lastKnownPose',
  DATA_SCHEMA_VERSION: 'dataSchemaVersion'
};

var DATA_SCHEMA_VERSION = 2;

var DEFAULT_VOICE_CONFIG = {
  personality: 'friendly',
  language: 'zh',
  llmApiKey: '',
  llmModel: 'doubao-seed-evolving',
  llmModelMigrationVersion: 1,
  webSearchEnabled: true,
  cmdDuration: 2.0,
  vx: 0.3,
  wz: 0.5,
  wakeupEnabled: true,
  wakeupWord: '你好小车',
  wakeupAliases: ''
};

var DEFAULT_TTS_CONFIG = {
  speaker: 'Vivi',
  speed: 0,
  volume: 0,
  ttsApiKey: ''
};

function get(key, defaultVal) {
  try {
    var val = wx.getStorageSync(key);
    // wx.getStorageSync returns '' when key doesn't exist
    // Use typeof check to distinguish empty string from missing key
    if (val !== '' && val !== undefined && val !== null) {
      return val;
    }
    // Key doesn't exist or is empty — return default
    // But if defaultVal is a falsy primitive (0, false, ''), preserve it
    return (defaultVal !== undefined && defaultVal !== null) ? defaultVal : null;
  } catch (e) {
    return (defaultVal !== undefined && defaultVal !== null) ? defaultVal : null;
  }
}

function set(key, val) {
  try {
    wx.setStorageSync(key, val);
    return true;
  } catch (e) {
    return false;
  }
}

// ============ 点位 ============

/**
 * 获取点位列表
 * @param {string|null} mapName - 按地图名过滤；null 返回未关联地图的点位；undefined 返回全部
 */
function normalizeAngle(yaw) {
  yaw = Number(yaw) || 0;
  while (yaw > Math.PI) yaw -= Math.PI * 2;
  while (yaw < -Math.PI) yaw += Math.PI * 2;
  return yaw;
}

function normalizeName(name) {
  return String(name || '').trim().replace(/\s+/g, ' ');
}

function nameKey(name) {
  return normalizeName(name).toLowerCase();
}

function makeUniqueName(name, used) {
  var base = normalizeName(name) || '未命名';
  var candidate = base;
  var suffix = 2;
  while (used[nameKey(candidate)]) {
    candidate = base + ' (' + suffix + ')';
    suffix++;
  }
  used[nameKey(candidate)] = true;
  return candidate;
}

function findNameConflict(list, name, mapName, excludeId) {
  var key = nameKey(name);
  if (!key) return null;
  for (var i = 0; i < list.length; i++) {
    var item = list[i];
    if (excludeId && String(item.id) === String(excludeId)) continue;
    if (mapName !== undefined && String(item.mapName || '') !== String(mapName || '')) continue;
    if (nameKey(item.name) === key) return item;
  }
  return null;
}

function transformOdomPose(pose, transform) {
  if (!pose || !transform) return null;
  var c = Math.cos(Number(transform.yaw) || 0);
  var s = Math.sin(Number(transform.yaw) || 0);
  var ox = Number(pose.x) || 0;
  var oy = Number(pose.y) || 0;
  return {
    x: (Number(transform.x) || 0) + c * ox - s * oy,
    y: (Number(transform.y) || 0) + s * ox + c * oy,
    yaw: normalizeAngle((Number(transform.yaw) || 0) + (Number(pose.yaw) || 0))
  };
}

function normalizeWaypoint(waypoint) {
  var changed = false;
  if (waypoint.explainText === undefined || waypoint.explainText === null) {
    waypoint.explainText = '';
    changed = true;
  }
  if (!waypoint.icon) {
    waypoint.icon = '📍';
    changed = true;
  }
  if (Number(waypoint.poseVersion) !== 2) {
    waypoint.poseVersion = Number(waypoint.poseVersion) || 1;
    waypoint.frameId = waypoint.frameId || 'unknown';
    waypoint.calibrationState = 'needs_recalibration';
    changed = true;
  } else {
    if (waypoint.frameId !== 'map') { waypoint.frameId = 'map'; changed = true; }
    if (!waypoint.calibrationState) { waypoint.calibrationState = 'valid'; changed = true; }
  }
  return changed;
}

function getWaypoints(mapName) {
  var all = get(STORAGE_KEYS.WAYPOINTS, []);
  var changed = false;
  for (var n = 0; n < all.length; n++) {
    if (normalizeWaypoint(all[n])) changed = true;
  }
  if (changed) set(STORAGE_KEYS.WAYPOINTS, all);
  if (mapName === undefined) return all;  // 不传参数 → 返回全部
  // 传 mapName → 只返回属于该地图的点位（null 匹配 mapName 为 null/undefined/空字符串的点位）
  var filtered = [];
  for (var i = 0; i < all.length; i++) {
    var wp = all[i];
    if (mapName === null) {
      // 返回未关联地图的点位
      if (!wp.mapName) filtered.push(wp);
    } else {
      if (wp.mapName === mapName) filtered.push(wp);
    }
  }
  return filtered;
}

function addWaypoint(waypoint) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  waypoint.name = normalizeName(waypoint.name);
  if (!waypoint.name || findNameConflict(list, waypoint.name, waypoint.mapName)) return null;
  waypoint.id = waypoint.id || (Date.now().toString() + '_' + Math.floor(Math.random() * 10000));
  waypoint.time = new Date().toLocaleString();
  normalizeWaypoint(waypoint);
  list.unshift(waypoint);
  set(STORAGE_KEYS.WAYPOINTS, list);
  return waypoint;
}

function updateWaypoint(id, updates) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  for (var i = 0; i < list.length; i++) {
    if (list[i].id === id) {
      var nextMapName = updates.hasOwnProperty('mapName') ? updates.mapName : list[i].mapName;
      var nextName = updates.hasOwnProperty('name') ? normalizeName(updates.name) : list[i].name;
      if (!nextName || findNameConflict(list, nextName, nextMapName, id)) return false;
      if (updates.hasOwnProperty('name')) updates.name = nextName;
      for (var k in updates) {
        if (updates.hasOwnProperty(k)) {
          list[i][k] = updates[k];
        }
      }
      set(STORAGE_KEYS.WAYPOINTS, list);
      return true;
    }
  }
  return false;
}

function deleteWaypoint(id) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  var filtered = [];
  for (var i = 0; i < list.length; i++) {
    if (list[i].id !== id) filtered.push(list[i]);
  }
  set(STORAGE_KEYS.WAYPOINTS, filtered);
  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  for (var r = 0; r < routes.length; r++) {
    var waypointIds = routes[r].waypointIds || [];
    routes[r].waypointIds = waypointIds.filter(function(wpId) { return wpId !== id; });
    routes[r].updatedAt = Date.now();
  }
  set(STORAGE_KEYS.TOUR_ROUTES, routes);
  return filtered.length < list.length;
}

/**
 * 删除指定地图的所有点位（删除地图时一并调用）
 * @param {string} mapName - ROS 地图名
 */
function deleteWaypointsByMap(mapName) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  var filtered = [];
  for (var i = 0; i < list.length; i++) {
    if (list[i].mapName !== mapName) filtered.push(list[i]);
  }
  set(STORAGE_KEYS.WAYPOINTS, filtered);
  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  var keptRoutes = [];
  for (var r = 0; r < routes.length; r++) {
    if (routes[r].mapName !== mapName) keptRoutes.push(routes[r]);
  }
  set(STORAGE_KEYS.TOUR_ROUTES, keptRoutes);
  deleteLocalizationPose(mapName);
  return filtered.length < list.length;
}

function finalizeMappingData(sessionKey, newMapName) {
  if (!sessionKey || !newMapName) return false;
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  for (var i = 0; i < list.length; i++) {
    if (list[i].mapName !== sessionKey) continue;
    // A final map->odom transform cannot correct historical odometry after
    // SLAM loop closures. Keep this pose provisional until it is recaptured.
    list[i].mapName = newMapName;
    list[i].frameId = 'map';
    list[i].poseVersion = 2;
    list[i].calibrationState = 'needs_recalibration';
  }
  set(STORAGE_KEYS.WAYPOINTS, list);

  var poses = get(STORAGE_KEYS.LOCALIZATION_POSES, {});
  var draft = poses[sessionKey];
  if (draft) {
    // The draft was captured against the map transform near mapping start.
    // A final map->odom transform belongs to a different point in time and
    // would shift the historical start pose after odometry drift/loop closure.
    var anchor = draft;
    poses[newMapName] = {
      mapName: newMapName,
      x: Number(anchor.x) || 0,
      y: Number(anchor.y) || 0,
      yaw: normalizeAngle(anchor.yaw),
      source: draft.source || 'mapping_start',
      poseVersion: 3,
      updatedAt: Date.now()
    };
    delete poses[sessionKey];
    set(STORAGE_KEYS.LOCALIZATION_POSES, poses);
  }
  return true;
}

function saveLocalizationPose(mapName, pose) {
  if (!mapName || !pose) return false;
  var all = get(STORAGE_KEYS.LOCALIZATION_POSES, {});
  all[mapName] = {
    mapName: mapName,
    x: Number(pose.x) || 0,
    y: Number(pose.y) || 0,
    yaw: normalizeAngle(pose.yaw),
    source: pose.source || 'manual',
    poseVersion: 2,
    updatedAt: Date.now(),
    capturedOdomPose: pose.capturedOdomPose || null,
    draft: !!pose.draft
  };
  return set(STORAGE_KEYS.LOCALIZATION_POSES, all);
}

function getLocalizationPose(mapName) {
  if (!mapName) return null;
  var all = get(STORAGE_KEYS.LOCALIZATION_POSES, {});
  return all[mapName] || null;
}

function deleteLocalizationPose(mapName) {
  if (!mapName) return false;
  var all = get(STORAGE_KEYS.LOCALIZATION_POSES, {});
  if (!all.hasOwnProperty(mapName)) return false;
  delete all[mapName];
  return set(STORAGE_KEYS.LOCALIZATION_POSES, all);
}

/**
 * 批量更新点位的 mapName（建图保存后，将临时点位关联到新地图）
 * @param {string|null} oldMapName - 旧的 mapName（通常为 null，表示未关联）
 * @param {string} newMapName - 新的 mapName
 */
function updateWaypointMapName(oldMapName, newMapName) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  for (var i = 0; i < list.length; i++) {
    if (oldMapName === null && !list[i].mapName) {
      list[i].mapName = newMapName;
    } else if (list[i].mapName === oldMapName) {
      list[i].mapName = newMapName;
    }
  }
  set(STORAGE_KEYS.WAYPOINTS, list);
}

function deleteStaleMappingWaypoints(exceptMapName) {
  var prefix = '__mapping__:';
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  var kept = [];
  for (var i = 0; i < list.length; i++) {
    var mapName = String(list[i].mapName || '');
    if (mapName.indexOf(prefix) === 0 && mapName !== exceptMapName) continue;
    kept.push(list[i]);
  }
  set(STORAGE_KEYS.WAYPOINTS, kept);
  var poses = get(STORAGE_KEYS.LOCALIZATION_POSES, {});
  for (var key in poses) {
    if (poses.hasOwnProperty(key) && key.indexOf(prefix) === 0 && key !== exceptMapName) {
      delete poses[key];
    }
  }
  set(STORAGE_KEYS.LOCALIZATION_POSES, poses);
  return list.length - kept.length;
}

/**
 * 设置指定点位为导航起点（同一地图只能有一个起点）
 * @param {string} id - 点位 ID
 * @param {string} mapName - 所属地图名
 */
function setStartPose(id, mapName) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  for (var i = 0; i < list.length; i++) {
    // 同一地图的其他起点先清除
    if (list[i].mapName === mapName && list[i].isStartPose) {
      list[i].isStartPose = false;
    }
    // 设置指定点位为起点
    if (list[i].id === id) {
      list[i].isStartPose = true;
    }
  }
  set(STORAGE_KEYS.WAYPOINTS, list);
}

/**
 * 获取指定地图的导航起点点位
 * @param {string} mapName - 地图名
 * @returns {Object|null} 起点点位，不存在则返回 null
 */
function getStartPose(mapName) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  for (var i = 0; i < list.length; i++) {
    if (list[i].mapName === mapName && list[i].isStartPose) {
      return list[i];
    }
  }
  return null;
}

// ============ 导览路线 ============

function getTourRoutes(mapName) {
  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  if (mapName === undefined) return routes;
  var filtered = [];
  for (var i = 0; i < routes.length; i++) {
    if (routes[i].mapName === mapName) filtered.push(routes[i]);
  }
  return filtered;
}

/**
 * Return waypoints for a map and repair legacy map aliases in place.
 * Older builds stored the display name or local map id, while navigation
 * scopes data by the ROS map file name (map_xxx).
 */
function getWaypointsForMap(mapName) {
  if (!mapName) return [];
  var all = get(STORAGE_KEYS.WAYPOINTS, []);
  var maps = getMapList();
  var aliases = {};
  aliases[String(mapName)] = true;
  for (var m = 0; m < maps.length; m++) {
    if (maps[m].mapName !== mapName) continue;
    if (maps[m].name) aliases[String(maps[m].name)] = true;
    if (maps[m].id) aliases[String(maps[m].id)] = true;
    break;
  }
  var allowUnscoped = maps.length === 1;
  var result = [];
  var changed = false;
  for (var i = 0; i < all.length; i++) {
    var waypoint = all[i];
    var scope = String(waypoint.mapName || '');
    if (!aliases[scope] && !(allowUnscoped && !scope)) continue;
    if (waypoint.mapName !== mapName) {
      waypoint.mapName = mapName;
      changed = true;
    }
    if (normalizeWaypoint(waypoint)) changed = true;
    result.push(waypoint);
  }
  if (changed) set(STORAGE_KEYS.WAYPOINTS, all);
  return result;
}

function addTourRoute(route) {
  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  route.name = normalizeName(route.name);
  if (!route.name || findNameConflict(routes, route.name, route.mapName)) return null;
  var now = Date.now();
  route.id = route.id || ('route_' + now + '_' + Math.floor(Math.random() * 10000));
  route.createdAt = now;
  route.updatedAt = now;
  route.waypointIds = route.waypointIds || [];
  routes.unshift(route);
  set(STORAGE_KEYS.TOUR_ROUTES, routes);
  return route;
}

function updateTourRoute(id, updates) {
  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  for (var i = 0; i < routes.length; i++) {
    if (routes[i].id === id) {
      var nextMapName = updates.hasOwnProperty('mapName') ? updates.mapName : routes[i].mapName;
      var nextName = updates.hasOwnProperty('name') ? normalizeName(updates.name) : routes[i].name;
      if (!nextName || findNameConflict(routes, nextName, nextMapName, id)) return false;
      if (updates.hasOwnProperty('name')) updates.name = nextName;
      for (var key in updates) {
        if (updates.hasOwnProperty(key)) routes[i][key] = updates[key];
      }
      routes[i].updatedAt = Date.now();
      set(STORAGE_KEYS.TOUR_ROUTES, routes);
      return true;
    }
  }
  return false;
}

function deleteTourRoute(id) {
  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  var filtered = routes.filter(function(route) { return route.id !== id; });
  set(STORAGE_KEYS.TOUR_ROUTES, filtered);
  if (filtered.length < routes.length) {
    var configs = get(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, {});
    for (var mapName in configs) {
      if (configs.hasOwnProperty(mapName) && configs[mapName].defaultRouteId === id) {
        configs[mapName].defaultRouteId = '';
      }
    }
    set(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, configs);
  }
  return filtered.length < routes.length;
}

var DEFAULT_TOUR_GUIDE_CONFIG = {
  narrationEnabled: true,
  advanceMode: 'voice_confirm',
  autoAdvance: false,
  advanceDelay: 1,
  defaultRouteId: ''
};

function normalizeTourGuideConfig(config) {
  config = config || {};
  var delay = Number(config.advanceDelay);
  if (!isFinite(delay)) delay = DEFAULT_TOUR_GUIDE_CONFIG.advanceDelay;
  delay = Math.max(0, Math.min(10, Math.round(delay)));
  var mode = String(config.advanceMode || '');
  if (['auto', 'voice_confirm', 'manual'].indexOf(mode) < 0) {
    if (config.hasOwnProperty('autoAdvance')) {
      mode = config.autoAdvance === false ? 'manual' : 'auto';
    } else {
      mode = DEFAULT_TOUR_GUIDE_CONFIG.advanceMode;
    }
  }
  return {
    narrationEnabled: config.narrationEnabled !== false,
    advanceMode: mode,
    autoAdvance: mode === 'auto',
    advanceDelay: delay,
    defaultRouteId: String(config.defaultRouteId || '')
  };
}

function getTourGuideConfig(mapName) {
  if (!mapName) return normalizeTourGuideConfig();
  var all = get(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, {});
  return normalizeTourGuideConfig(all[mapName]);
}

function getTourGuideConfigs() {
  var stored = get(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, {});
  var normalized = {};
  for (var mapName in stored) {
    if (stored.hasOwnProperty(mapName)) normalized[mapName] = normalizeTourGuideConfig(stored[mapName]);
  }
  return normalized;
}

function saveTourGuideConfig(mapName, config) {
  if (!mapName) return false;
  var all = get(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, {});
  all[mapName] = normalizeTourGuideConfig(config);
  return set(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, all);
}

function deleteTourGuideConfig(mapName) {
  if (!mapName) return false;
  var all = get(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, {});
  if (!all.hasOwnProperty(mapName)) return false;
  delete all[mapName];
  return set(STORAGE_KEYS.TOUR_GUIDE_CONFIGS, all);
}

// ============ 车辆参数 ============

function getCarParams() {
  return get(STORAGE_KEYS.CAR_PARAMS, {
    wheelbase: 0.1433,
    maxSpeed: 1.5,
    maxSteerAngle: 30,
    servoCenter: 130,
    speedLevel: 0
  });
}

function saveCarParams(params) {
  return set(STORAGE_KEYS.CAR_PARAMS, params);
}

// ============ 设备 ============

function getLastDevice() {
  return get(STORAGE_KEYS.LAST_DEVICE, null);
}

function saveLastDevice(device) {
  return set(STORAGE_KEYS.LAST_DEVICE, device);
}

// ============ 地图列表 ============

/**
 * 获取已保存的地图列表
 * @returns {Array} [{ name: '地图名', time: '保存时间', mapName: 'ROS地图名' }]
 */
function getMapList() {
  return get(STORAGE_KEYS.MAP_LIST, []);
}

/**
 * 添加地图到列表
 * @param {Object} mapInfo - { name: '显示名', mapName: 'ROS地图名' }
 * @param {boolean} overwrite - 是否覆盖同名地图（默认 false）
 */
function addMap(mapInfo) {
  var list = getMapList();
  mapInfo.name = normalizeName(mapInfo.name);
  if (!mapInfo.name || findNameConflict(list, mapInfo.name)) return null;
  mapInfo.id = Date.now().toString();
  mapInfo.time = new Date().toLocaleString();
  list.unshift(mapInfo);
  set(STORAGE_KEYS.MAP_LIST, list);
  return mapInfo;
}

/**
 * 检查地图名是否已存在
 * @param {string} name - 地图显示名
 * @returns {Object|null} 已存在的地图条目，不存在则返回 null
 */
function findMapByName(name, excludeId) {
  return findNameConflict(getMapList(), name, undefined, excludeId);
}

function findWaypointByName(name, mapName, excludeId) {
  return findNameConflict(get(STORAGE_KEYS.WAYPOINTS, []), name, mapName, excludeId);
}

function findTourRouteByName(name, mapName, excludeId) {
  return findNameConflict(get(STORAGE_KEYS.TOUR_ROUTES, []), name, mapName, excludeId);
}

/**
 * 删除地图
 * @param {string} id - 地图ID
 */
function deleteMap(id) {
  var list = getMapList();
  var filtered = [];
  var removedMapName = '';
  for (var i = 0; i < list.length; i++) {
    if (list[i].id !== id) filtered.push(list[i]);
    else removedMapName = list[i].mapName || '';
  }
  set(STORAGE_KEYS.MAP_LIST, filtered);
  if (removedMapName) {
    deleteTourGuideConfig(removedMapName);
    deleteWaypointsByMap(removedMapName);
    deleteLocalizationPose(removedMapName);
  }
  return filtered.length < list.length;
}

function deleteMapDataByName(mapName) {
  if (!mapName) return false;
  var list = getMapList();
  var filtered = [];
  var removed = false;
  for (var i = 0; i < list.length; i++) {
    if (list[i].mapName === mapName) removed = true;
    else filtered.push(list[i]);
  }
  if (removed) set(STORAGE_KEYS.MAP_LIST, filtered);

  deleteTourGuideConfig(mapName);
  deleteWaypointsByMap(mapName);
  deleteLocalizationPose(mapName);

  var lastKnown = get(STORAGE_KEYS.LAST_KNOWN_POSE, {});
  if (lastKnown.hasOwnProperty(mapName)) {
    delete lastKnown[mapName];
    set(STORAGE_KEYS.LAST_KNOWN_POSE, lastKnown);
  }
  if (getLastMap() === mapName) set(STORAGE_KEYS.LAST_MAP, '');
  return removed;
}

function reconcileRemoteMaps(remoteMaps) {
  var remoteByName = {};
  var items = Array.isArray(remoteMaps) ? remoteMaps : [];
  for (var i = 0; i < items.length; i++) {
    var remote = items[i] || {};
    var mapName = String(remote.mapName || '').trim();
    if (mapName) remoteByName[mapName] = remote;
  }

  var localMaps = getMapList();
  var removedMapNames = [];
  for (var j = 0; j < localMaps.length; j++) {
    var localMapName = String(localMaps[j].mapName || '').trim();
    if (localMapName && !remoteByName[localMapName]) {
      removedMapNames.push(localMapName);
    }
  }
  for (var r = 0; r < removedMapNames.length; r++) {
    deleteMapDataByName(removedMapNames[r]);
  }

  var remaining = getMapList();
  var knownByMapName = {};
  for (var k = 0; k < remaining.length; k++) {
    var knownName = String(remaining[k].mapName || '');
    knownByMapName[knownName] = true;
    var remoteExisting = remoteByName[knownName];
    if (remoteExisting) {
      remaining[k].localizationEngine = String(
        remoteExisting.localizationEngine || 'amcl');
      remaining[k].poseGraphName = String(remoteExisting.poseGraphName || '');
      remaining[k].poseGraphError = String(remoteExisting.poseGraphError || '');
      remaining[k].yamlMtime = Number(remoteExisting.yamlMtime) || 0;
    }
  }
  set(STORAGE_KEYS.MAP_LIST, remaining);
  var importedMapNames = [];
  for (var remoteName in remoteByName) {
    if (!remoteByName.hasOwnProperty(remoteName) || knownByMapName[remoteName]) continue;
    var remoteItem = remoteByName[remoteName];
    var displayName = remoteName;
    if (findMapByName(displayName)) {
      var usedNames = {};
      var currentMaps = getMapList();
      for (var m = 0; m < currentMaps.length; m++) {
        usedNames[nameKey(currentMaps[m].name)] = true;
      }
      displayName = makeUniqueName(displayName, usedNames);
    }
    var imported = addMap({
      name: displayName,
      mapName: remoteName,
      time: remoteItem.yamlMtime ? new Date(Number(remoteItem.yamlMtime)).toLocaleString() : new Date().toLocaleString(),
      yamlMtime: Number(remoteItem.yamlMtime) || 0,
      imageName: String(remoteItem.imageName || ''),
      imageBytes: Number(remoteItem.imageBytes) || 0,
      localizationEngine: String(remoteItem.localizationEngine || 'amcl'),
      poseGraphName: String(remoteItem.poseGraphName || ''),
      poseGraphError: String(remoteItem.poseGraphError || '')
    });
    if (imported) importedMapNames.push(remoteName);
  }
  return { removedMapNames: removedMapNames, importedMapNames: importedMapNames };
}

/**
 * 获取上次加载的地图名
 */
function getLastMap() {
  return get(STORAGE_KEYS.LAST_MAP, null);
}

/**
 * 保存上次加载的地图名
 */
function saveLastMap(mapName) {
  return set(STORAGE_KEYS.LAST_MAP, mapName);
}

// ============ 功能状态 ============

/**
 * 获取功能状态
 * @returns {Object} { follow: false, gesture: false, voice: false, vision: false }
 */
function getFeatureStates() {
  return get(STORAGE_KEYS.FEATURE_STATES, {
    follow: false,
    gesture: false,
    voice: false,
    vision: false
  });
}

/**
 * 保存功能状态
 */
function saveFeatureStates(states) {
  return set(STORAGE_KEYS.FEATURE_STATES, states);
}

/**
 * 更新单个功能状态
 * @param {string} feature - 功能名 (follow/gesture/voice/vision)
 * @param {boolean} active - 是否激活
 */
function updateFeatureState(feature, active) {
  var states = getFeatureStates();
  states[feature] = active;
  saveFeatureStates(states);
  return states;
}

function getVoicePreference() {
  var stored = get(STORAGE_KEYS.VOICE_PREFERENCE, null);
  if (!stored || typeof stored !== 'object') {
    var legacy = getFeatureStates();
    stored = { enabled: !!legacy.voice, version: 1, updatedAt: Date.now() };
    set(STORAGE_KEYS.VOICE_PREFERENCE, stored);
  }
  return {
    enabled: stored.enabled === true,
    version: 1,
    updatedAt: Number(stored.updatedAt) || 0
  };
}

function saveVoicePreference(enabled) {
  var preference = { enabled: enabled === true, version: 1, updatedAt: Date.now() };
  set(STORAGE_KEYS.VOICE_PREFERENCE, preference);
  return preference;
}

var EXHIBIT_MODEL_CLASSES = {
  0: { modelLabel: '\u98ce\u94c3\u6302\u4ef6', displayName: '\u98ce\u94c3\u6302\u4ef6' },
  1: { modelLabel: '\u8770\u86c7\u4ed4', displayName: '\u8770\u86c7\u4ed4' }
};

function normalizeExhibitItem(item, classId) {
  var modelClass = EXHIBIT_MODEL_CLASSES[classId];
  var displayName = normalizeName(item && (item.displayName || item.name)) || modelClass.displayName;
  return {
    classId: classId,
    modelLabel: modelClass.modelLabel,
    displayName: displayName,
    name: displayName,
    explainText: String((item && item.explainText) || '').slice(0, 2000),
    enabled: !item || item.enabled !== false,
    threshold: Math.max(0.05, Math.min(0.99, Number(item && item.threshold) || 0.65))
  };
}

function getExhibitCatalogV2() {
  var stored = get(STORAGE_KEYS.EXHIBIT_CATALOG, []);
  var byId = {};
  for (var i = 0; i < stored.length; i++) {
    if (stored[i] && EXHIBIT_MODEL_CLASSES.hasOwnProperty(Number(stored[i].classId))) {
      byId[String(stored[i].classId)] = stored[i];
    }
  }
  var items = [0, 1].map(function(classId) {
    return normalizeExhibitItem(byId[String(classId)], classId);
  });
  var needsMigration = !Array.isArray(stored) || stored.length !== items.length;
  for (var j = 0; j < items.length && !needsMigration; j++) {
    var saved = byId[String(items[j].classId)] || {};
    needsMigration = saved.modelLabel !== items[j].modelLabel ||
      saved.displayName !== items[j].displayName || saved.name !== items[j].name;
  }
  if (needsMigration) set(STORAGE_KEYS.EXHIBIT_CATALOG, items);
  return items;
}

function getExhibitCatalog() {
  return getExhibitCatalogV2();
}

function saveExhibitCatalogV2(items) {
  var byId = {};
  for (var i = 0; i < (items || []).length; i++) {
    var item = items[i] || {};
    var classId = Number(item.classId);
    if (EXHIBIT_MODEL_CLASSES.hasOwnProperty(classId)) byId[String(classId)] = item;
  }
  return set(STORAGE_KEYS.EXHIBIT_CATALOG, [0, 1].map(function(classId) {
    return normalizeExhibitItem(byId[String(classId)], classId);
  }));
}

function saveExhibitCatalog(items) {
  return saveExhibitCatalogV2(items);
}

// OCR exhibit records are intentionally independent from ML class IDs. A
// physical label identifies one exhibit, while a model class can cover many.
var EXHIBIT_CODE_PATTERN = /^[A-Z][A-Z0-9]{0,7}-[0-9]{3}$/;

function normalizeExhibitCode(code) {
  return String(code || '').trim().toUpperCase().replace(/\s+/g, '');
}

function isValidExhibitCode(code) {
  return EXHIBIT_CODE_PATTERN.test(normalizeExhibitCode(code));
}

function normalizeOcrExhibitItem(item) {
  item = item || {};
  var code = normalizeExhibitCode(item.code);
  var name = normalizeName(item.name);
  var aliases = Array.isArray(item.aliases) ? item.aliases : [];
  var normalizedAliases = [];
  var seenAliases = {};
  for (var i = 0; i < aliases.length; i++) {
    var alias = normalizeName(aliases[i]);
    var key = nameKey(alias);
    if (alias && !seenAliases[key]) {
      seenAliases[key] = true;
      normalizedAliases.push(alias);
    }
  }
  return {
    id: String(item.id || ('exhibit_' + code.replace(/[^A-Z0-9]/g, '_'))),
    code: code,
    name: name,
    mapName: normalizeName(item.mapName),
    aliases: normalizedAliases,
    aliasesText: normalizedAliases.join('、'),
    explainText: String(item.explainText || '').trim().slice(0, 2000),
    enabled: item.enabled !== false,
    updatedAt: Number(item.updatedAt) || Date.now()
  };
}

function getOcrExhibitCatalog() {
  var stored = get(STORAGE_KEYS.EXHIBIT_OCR_CATALOG, []);
  if (!Array.isArray(stored)) stored = [];
  var items = [];
  var usedCodes = {};
  for (var i = 0; i < stored.length; i++) {
    var item = normalizeOcrExhibitItem(stored[i]);
    if (!isValidExhibitCode(item.code) || usedCodes[item.code]) continue;
    usedCodes[item.code] = true;
    items.push(item);
  }
  return items;
}

function findOcrExhibitByCode(code) {
  var normalized = normalizeExhibitCode(code);
  var items = getOcrExhibitCatalog();
  for (var i = 0; i < items.length; i++) {
    if (items[i].code === normalized) return items[i];
  }
  return null;
}

function saveOcrExhibitCatalog(items) {
  var normalized = [];
  var usedCodes = {};
  for (var i = 0; i < (items || []).length; i++) {
    var item = normalizeOcrExhibitItem(items[i]);
    if (!isValidExhibitCode(item.code) || usedCodes[item.code]) return false;
    usedCodes[item.code] = true;
    normalized.push(item);
  }
  return set(STORAGE_KEYS.EXHIBIT_OCR_CATALOG, normalized);
}

// ============ 语音控制配置 ============

/**
 * 获取语音控制配置
 * @returns {Object} { personality, language, llmApiKey, llmModel, cmdDuration, vx, wz }
 */
function getVoiceConfig() {
  var stored = get(STORAGE_KEYS.VOICE_CONFIG, {});
  var normalized = Object.assign({}, DEFAULT_VOICE_CONFIG, stored || {});
  // Ackermann previously overwrote the user's model with an account-dependent
  // example model. Revert that migration once, then preserve every user value.
  if ((!stored || Number(stored.llmModelMigrationVersion) !== 1) &&
      normalized.llmModel === 'doubao-seed-2-0-lite-260215') {
    normalized.llmModel = 'doubao-seed-evolving';
  }
  normalized.llmModel = String(normalized.llmModel || DEFAULT_VOICE_CONFIG.llmModel).trim();
  normalized.llmModelMigrationVersion = 1;
  normalized.webSearchEnabled = normalized.webSearchEnabled !== false;
  normalized.wakeupEnabled = normalized.wakeupEnabled !== false;
  normalized.wakeupAliases = String(normalized.wakeupAliases || '');
  set(STORAGE_KEYS.VOICE_CONFIG, normalized);
  return normalized;
}

/**
 * 保存语音控制配置
 */
function saveVoiceConfig(config) {
  return set(STORAGE_KEYS.VOICE_CONFIG, config);
}

// ============ TTS 配置 ============

/**
 * 获取 TTS 配置
 * @returns {Object} { speaker, speed, volume, ttsApiKey }
 */
function getTTSConfig() {
  var stored = get(STORAGE_KEYS.TTS_CONFIG, {});
  var normalized = Object.assign({}, DEFAULT_TTS_CONFIG, stored || {});
  set(STORAGE_KEYS.TTS_CONFIG, normalized);
  return normalized;
}

/**
 * 保存 TTS 配置
 */
function saveTTSConfig(config) {
  return set(STORAGE_KEYS.TTS_CONFIG, config);
}

// ============ 固定对话 ============

/**
 * 获取固定对话列表
 * @returns {Array} [{ trigger: '触发词', response: '回复', action: '' }]
 */
function getFixedDialogues() {
  var list = get(STORAGE_KEYS.FIXED_DIALOGUES, []);
  var changed = false;
  for (var i = 0; i < list.length; i++) {
    if (list[i].action === 'slam') {
      list[i].action = '';
      changed = true;
    }
  }
  if (changed) set(STORAGE_KEYS.FIXED_DIALOGUES, list);
  return list;
}

/**
 * 添加固定对话
 */
function addFixedDialogue(entry) {
  var list = getFixedDialogues();
  entry.id = Date.now().toString();
  list.push(entry);
  set(STORAGE_KEYS.FIXED_DIALOGUES, list);
  return list;
}

/**
 * 删除固定对话
 */
function deleteFixedDialogue(id) {
  var list = getFixedDialogues();
  var filtered = [];
  for (var i = 0; i < list.length; i++) {
    if (list[i].id !== id) filtered.push(list[i]);
  }
  set(STORAGE_KEYS.FIXED_DIALOGUES, filtered);
  return filtered;
}

/**
 * 保存整个固定对话列表
 */
function saveFixedDialogues(list) {
  var sanitized = Array.isArray(list) ? list : [];
  for (var i = 0; i < sanitized.length; i++) {
    if (sanitized[i] && sanitized[i].action === 'slam') sanitized[i].action = '';
  }
  return set(STORAGE_KEYS.FIXED_DIALOGUES, sanitized);
}

// ============ 上次已知位姿（导航结束后保存，下次启动时用于初始化 AMCL） ============

/**
 * 保存上次已知位姿（导航结束时调用）
 * @param {string} mapName - 地图名
 * @param {number} x - map 坐标系 x (m)
 * @param {number} y - map 坐标系 y (m)
 * @param {number} yaw - map 坐标系 yaw (rad)
 */
function saveLastKnownPose(mapName, x, y, yaw) {
  var all = get(STORAGE_KEYS.LAST_KNOWN_POSE, {});
  all[mapName] = { x: x, y: y, yaw: yaw, time: Date.now() };
  set(STORAGE_KEYS.LAST_KNOWN_POSE, all);
}

/**
 * 获取上次已知位姿
 * @param {string} mapName - 地图名
 * @returns {Object|null} { x, y, yaw, time } 或 null
 */
function getLastKnownPose(mapName) {
  var all = get(STORAGE_KEYS.LAST_KNOWN_POSE, {});
  return all[mapName] || null;
}

function migrateData() {
  var maps = get(STORAGE_KEYS.MAP_LIST, []);
  var mapUsed = {};
  var changed = false;
  for (var i = maps.length - 1; i >= 0; i--) {
    var mapName = makeUniqueName(maps[i].name, mapUsed);
    if (maps[i].name !== mapName) { maps[i].name = mapName; changed = true; }
  }
  if (changed) set(STORAGE_KEYS.MAP_LIST, maps);

  var waypoints = get(STORAGE_KEYS.WAYPOINTS, []);
  var waypointUsed = {};
  changed = false;
  for (var w = waypoints.length - 1; w >= 0; w--) {
    var waypointScope = String(waypoints[w].mapName || '');
    waypointUsed[waypointScope] = waypointUsed[waypointScope] || {};
    var waypointName = makeUniqueName(waypoints[w].name, waypointUsed[waypointScope]);
    if (waypoints[w].name !== waypointName) { waypoints[w].name = waypointName; changed = true; }
  }
  if (changed) set(STORAGE_KEYS.WAYPOINTS, waypoints);

  var routes = get(STORAGE_KEYS.TOUR_ROUTES, []);
  var routeUsed = {};
  changed = false;
  for (var r = routes.length - 1; r >= 0; r--) {
    var routeScope = String(routes[r].mapName || '');
    routeUsed[routeScope] = routeUsed[routeScope] || {};
    var routeName = makeUniqueName(routes[r].name, routeUsed[routeScope]);
    if (routes[r].name !== routeName) { routes[r].name = routeName; changed = true; }
  }
  if (changed) set(STORAGE_KEYS.TOUR_ROUTES, routes);

  getVoicePreference();
  getExhibitCatalog();
  getVoiceConfig();
  getTTSConfig();
  getFixedDialogues();
  set(STORAGE_KEYS.DATA_SCHEMA_VERSION, DATA_SCHEMA_VERSION);
  return true;
}

module.exports = {
  get: get,
  set: set,
  getWaypoints: getWaypoints,
  getWaypointsForMap: getWaypointsForMap,
  addWaypoint: addWaypoint,
  updateWaypoint: updateWaypoint,
  deleteWaypoint: deleteWaypoint,
  deleteWaypointsByMap: deleteWaypointsByMap,
  updateWaypointMapName: updateWaypointMapName,
  deleteStaleMappingWaypoints: deleteStaleMappingWaypoints,
  finalizeMappingData: finalizeMappingData,
  saveLocalizationPose: saveLocalizationPose,
  getLocalizationPose: getLocalizationPose,
  deleteLocalizationPose: deleteLocalizationPose,
  transformOdomPose: transformOdomPose,
  setStartPose: setStartPose,
  getStartPose: getStartPose,
  getTourRoutes: getTourRoutes,
  addTourRoute: addTourRoute,
  updateTourRoute: updateTourRoute,
  deleteTourRoute: deleteTourRoute,
  getTourGuideConfig: getTourGuideConfig,
  getTourGuideConfigs: getTourGuideConfigs,
  saveTourGuideConfig: saveTourGuideConfig,
  deleteTourGuideConfig: deleteTourGuideConfig,
  getCarParams: getCarParams,
  saveCarParams: saveCarParams,
  getLastDevice: getLastDevice,
  saveLastDevice: saveLastDevice,
  getMapList: getMapList,
  addMap: addMap,
  findMapByName: findMapByName,
  findWaypointByName: findWaypointByName,
  findTourRouteByName: findTourRouteByName,
  deleteMap: deleteMap,
  deleteMapDataByName: deleteMapDataByName,
  reconcileRemoteMaps: reconcileRemoteMaps,
  getLastMap: getLastMap,
  saveLastMap: saveLastMap,
  getFeatureStates: getFeatureStates,
  saveFeatureStates: saveFeatureStates,
  updateFeatureState: updateFeatureState,
  getVoicePreference: getVoicePreference,
  saveVoicePreference: saveVoicePreference,
  getExhibitCatalog: getExhibitCatalog,
  saveExhibitCatalog: saveExhibitCatalog,
  getOcrExhibitCatalog: getOcrExhibitCatalog,
  saveOcrExhibitCatalog: saveOcrExhibitCatalog,
  findOcrExhibitByCode: findOcrExhibitByCode,
  normalizeExhibitCode: normalizeExhibitCode,
  isValidExhibitCode: isValidExhibitCode,
  getVoiceConfig: getVoiceConfig,
  saveVoiceConfig: saveVoiceConfig,
  getTTSConfig: getTTSConfig,
  saveTTSConfig: saveTTSConfig,
  getFixedDialogues: getFixedDialogues,
  addFixedDialogue: addFixedDialogue,
  deleteFixedDialogue: deleteFixedDialogue,
  saveFixedDialogues: saveFixedDialogues,
  saveLastKnownPose: saveLastKnownPose,
  getLastKnownPose: getLastKnownPose,
  normalizeName: normalizeName,
  migrateData: migrateData,
  STORAGE_KEYS: STORAGE_KEYS
};
