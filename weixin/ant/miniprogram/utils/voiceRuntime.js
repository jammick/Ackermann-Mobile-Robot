var ros = require('./rosbridge');
var storage = require('./storage');
var activeConfigId = '';
var activeRevision = 0;
var sessionId = '';

var VOICE_MAP = {
  'Vivi': 'zh_female_vv_uranus_bigtts',
  '大壹': 'zh_male_dayi_saturn_bigtts',
  '儒雅逸辰': 'zh_male_ruyayichen_saturn_bigtts',
  '咪仔': 'zh_female_mizai_saturn_bigtts',
  '鸡汤女': 'zh_female_jitangnv_saturn_bigtts',
  '魅力女友': 'zh_female_meilinvyou_saturn_bigtts',
  '流畅女声': 'zh_female_santongyongns_saturn_bigtts'
};

function beginConfigSync() {
  activeRevision += 1;
  activeConfigId = 'voice_cfg_' + Date.now() + '_' + Math.floor(Math.random() * 100000);
  return activeConfigId;
}

function setSessionId(value) {
  sessionId = String(value || '');
}

function commonMetadata(configId) {
  return {
    config_id: getConfigId(configId),
    configId: getConfigId(configId),
    revision: activeRevision,
    session_id: sessionId,
    sessionId: sessionId
  };
}

function getConfigId(configId) {
  if (configId) activeConfigId = configId;
  if (!activeConfigId) beginConfigSync();
  return activeConfigId;
}

function pushVoiceConfig(configId) {
  if (!ros.connected) return;
  var vc = storage.getVoiceConfig();
  var config = Object.assign(commonMetadata(configId), {
    personality: vc.personality,
    language: vc.language,
    cmd_duration: vc.cmdDuration,
    vx: vc.vx,
    wz: vc.wz,
    wakeup_enabled: vc.wakeupEnabled !== false,
    wakeup_word: vc.wakeupWord,
    wakeup_aliases: vc.wakeupAliases || '',
    web_search_enabled: vc.webSearchEnabled !== false,
    llm_api_key: vc.llmApiKey || '',
    llm_model: vc.llmModel || 'doubao-seed-evolving',
    fixed_dialogues: storage.getFixedDialogues()
  });
  ros.publishVoiceConfig(config);
}

function pushTTSConfig(configId) {
  if (!ros.connected) return;
  var tc = storage.getTTSConfig();
  var config = Object.assign(commonMetadata(configId), {
    speaker: VOICE_MAP[tc.speaker] || tc.speaker || 'zh_female_vv_uranus_bigtts',
    speed: tc.speed,
    volume: tc.volume
  });
  if (tc.ttsApiKey) config.api_key = tc.ttsApiKey;
  ros.publishTTSConfig(config);
}

function getActiveMapState() {
  var app = getApp();
  var state = app && app.globalData && app.globalData.mapState;
  if (!state || !state.loaded || !state.localizationReady || !state.mapName || !state.sessionId) {
    return null;
  }
  return state;
}

function clearGuideContext() {
  if (!ros.connected) return;
  ros.publishGuideContext({
    mapName: '', mapLoaded: false, localizationReady: false,
    sessionId: '', defaultRouteId: ''
  });
  ros.publishWaypoints({ mapName: '', sessionId: '', items: [] });
  ros.publishTourRoutes({ mapName: '', sessionId: '', items: [] });
  ros.publishGuideConfigs({});
  ros.publishFollowContext({
    mapName: '', mapLoaded: false, localizationReady: false,
    sessionId: '', items: []
  });
}

function pushGuideContext() {
  if (!ros.connected) return false;
  var state = getActiveMapState();
  if (!state) {
    clearGuideContext();
    return false;
  }
  var mapName = state.mapName;
  var sessionId = state.sessionId;
  var guideConfig = storage.getTourGuideConfig(mapName);
  ros.publishGuideContext({
    mapName: mapName,
    mapLoaded: true,
    localizationReady: true,
    sessionId: sessionId,
    defaultRouteId: guideConfig.defaultRouteId || ''
  });
  ros.publishWaypoints({
    mapName: mapName,
    sessionId: sessionId,
    items: storage.getWaypointsForMap(mapName)
  });
  ros.publishTourRoutes({
    mapName: mapName,
    sessionId: sessionId,
    items: storage.getTourRoutes(mapName)
  });
  var configs = {};
  configs[mapName] = guideConfig;
  ros.publishGuideConfigs(configs);
  ros.publishFollowContext({
    mapName: mapName,
    mapLoaded: true,
    localizationReady: true,
    sessionId: sessionId,
    items: storage.getWaypointsForMap(mapName)
  });
  return true;
}

function pushFollowContext() {
  return pushGuideContext();
}

function pushAll(configId) {
  var id = getConfigId(configId);
  pushVoiceConfig(id);
  pushTTSConfig(id);
  pushGuideContext();
  return id;
}

module.exports = {
  VOICE_MAP: VOICE_MAP,
  beginConfigSync: beginConfigSync,
  setSessionId: setSessionId,
  getActiveConfigId: function() { return activeConfigId; },
  getActiveRevision: function() { return activeRevision; },
  pushVoiceConfig: pushVoiceConfig,
  pushTTSConfig: pushTTSConfig,
  pushGuideContext: pushGuideContext,
  pushFollowContext: pushFollowContext,
  clearGuideContext: clearGuideContext,
  pushAll: pushAll
};
