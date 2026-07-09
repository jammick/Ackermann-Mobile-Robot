/**
 * 本地存储封装 (ES5)
 */

var STORAGE_KEYS = {
  CAR_PARAMS: 'carParams',
  WAYPOINTS: 'waypoints',
  LAST_DEVICE: 'lastDevice',
  JOYSTICK_SENSITIVITY: 'joystickSensitivity',
  CONTROL_MODE: 'controlMode',
  MAP_LIST: 'mapList',
  LAST_MAP: 'lastMap',
  FEATURE_STATES: 'featureStates',
  VOICE_CONFIG: 'voiceConfig',
  TTS_CONFIG: 'ttsConfig',
  FIXED_DIALOGUES: 'fixedDialogues',
  LAST_KNOWN_POSE: 'lastKnownPose'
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
function getWaypoints(mapName) {
  var all = get(STORAGE_KEYS.WAYPOINTS, []);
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
  waypoint.id = Date.now().toString();
  waypoint.time = new Date().toLocaleString();
  list.unshift(waypoint);
  set(STORAGE_KEYS.WAYPOINTS, list);
  return waypoint;
}

function updateWaypoint(id, updates) {
  var list = get(STORAGE_KEYS.WAYPOINTS, []);
  for (var i = 0; i < list.length; i++) {
    if (list[i].id === id) {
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
  return filtered.length < list.length;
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
function addMap(mapInfo, overwrite) {
  var list = getMapList();
  // 🔧 重名检查：如果 overwrite 为 true，先删除同名旧条目
  if (overwrite) {
    var filtered = [];
    for (var j = 0; j < list.length; j++) {
      if (list[j].name !== mapInfo.name) filtered.push(list[j]);
    }
    list = filtered;
  }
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
function findMapByName(name) {
  var list = getMapList();
  for (var i = 0; i < list.length; i++) {
    if (list[i].name === name) return list[i];
  }
  return null;
}

/**
 * 删除地图
 * @param {string} id - 地图ID
 */
function deleteMap(id) {
  var list = getMapList();
  var filtered = [];
  for (var i = 0; i < list.length; i++) {
    if (list[i].id !== id) filtered.push(list[i]);
  }
  set(STORAGE_KEYS.MAP_LIST, filtered);
  return filtered.length < list.length;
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

// ============ 语音控制配置 ============

/**
 * 获取语音控制配置
 * @returns {Object} { personality, language, llmApiKey, llmModel, cmdDuration, vx, wz }
 */
function getVoiceConfig() {
  return get(STORAGE_KEYS.VOICE_CONFIG, {
    personality: 'friendly',
    language: 'zh',
    llmApiKey: '',
    llmModel: 'doubao-seed-evolving',
    cmdDuration: 2.0,
    vx: 0.3,
    wz: 0.5,
    wakeupEnabled: true,
    wakeupWord: '你好小车'
  });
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
  return get(STORAGE_KEYS.TTS_CONFIG, {
    speaker: 'Vivi',
    speed: 0,
    volume: 0,
    ttsApiKey: ''
  });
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
  return get(STORAGE_KEYS.FIXED_DIALOGUES, []);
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
  return set(STORAGE_KEYS.FIXED_DIALOGUES, list);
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

module.exports = {
  get: get,
  set: set,
  getWaypoints: getWaypoints,
  addWaypoint: addWaypoint,
  updateWaypoint: updateWaypoint,
  deleteWaypoint: deleteWaypoint,
  deleteWaypointsByMap: deleteWaypointsByMap,
  updateWaypointMapName: updateWaypointMapName,
  setStartPose: setStartPose,
  getStartPose: getStartPose,
  getCarParams: getCarParams,
  saveCarParams: saveCarParams,
  getLastDevice: getLastDevice,
  saveLastDevice: saveLastDevice,
  getMapList: getMapList,
  addMap: addMap,
  findMapByName: findMapByName,
  deleteMap: deleteMap,
  getLastMap: getLastMap,
  saveLastMap: saveLastMap,
  getFeatureStates: getFeatureStates,
  saveFeatureStates: saveFeatureStates,
  updateFeatureState: updateFeatureState,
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
  STORAGE_KEYS: STORAGE_KEYS
};
