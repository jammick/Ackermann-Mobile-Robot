var ros = require('./rosbridge');

var MUSIC_PORT = 8091;

function getBaseUrl() {
  var url = String(ros._url || '');
  var match = url.match(/^wss?:\/\/(\[[^\]]+\]|[^:\/]+)(?::\d+)?/i);
  if (!match) return '';
  return 'http://' + match[1] + ':' + MUSIC_PORT;
}

function parseResponse(res) {
  var data = res && res.data;
  if (typeof data === 'string') {
    try { data = JSON.parse(data); } catch (e) { data = null; }
  }
  return data || {};
}

function request(path, method, body, callback) {
  var base = getBaseUrl();
  if (!base) {
    callback(new Error('无法获取小车地址'));
    return;
  }
  wx.request({
    url: base + path,
    method: method || 'GET',
    data: body || {},
    header: { 'content-type': 'application/json' },
    timeout: 12000,
    success: function(res) {
      var data = parseResponse(res);
      if (res.statusCode >= 200 && res.statusCode < 300 && data.success !== false) {
        callback(null, data);
      } else {
        callback(new Error(data.message || ('请求失败 ' + res.statusCode)), data);
      }
    },
    fail: function(err) {
      callback(new Error((err && err.errMsg) || '无法连接音乐服务'));
    }
  });
}

function health(callback) {
  request('/health', 'GET', null, callback);
}

function listTracks(callback) {
  request('/api/music/tracks', 'GET', null, callback);
}

function chooseAudio(callback) {
  if (!wx.chooseMessageFile) {
    callback(new Error('当前小程序环境不支持文件选择'));
    return;
  }
  wx.chooseMessageFile({
    count: 20,
    type: 'file',
    extension: ['mp3', 'wav'],
    success: function(res) {
      var files = res.tempFiles || [];
      if (!files.length) callback(new Error('没有选择文件'));
      else callback(null, files.slice(0, 20));
    },
    fail: function(err) {
      if (err && /cancel/i.test(err.errMsg || '')) return;
      callback(new Error((err && err.errMsg) || '选择文件失败'));
    }
  });
}

function upload(file, displayName, onProgress, callback) {
  var base = getBaseUrl();
  if (!base) {
    callback(new Error('无法获取小车地址'));
    return null;
  }
  var task = wx.uploadFile({
    url: base + '/api/music/upload',
    filePath: file.path || file.tempFilePath,
    name: 'file',
    formData: { name: displayName || '' },
    timeout: 120000,
    success: function(res) {
      var data = parseResponse(res);
      if (res.statusCode >= 200 && res.statusCode < 300 && data.success) {
        callback(null, data);
      } else {
        callback(new Error(data.message || '上传失败'), data);
      }
    },
    fail: function(err) {
      callback(new Error((err && err.errMsg) || '上传失败'));
    }
  });
  if (task && task.onProgressUpdate && onProgress) {
    task.onProgressUpdate(function(progress) {
      onProgress(Number(progress.progress) || 0);
    });
  }
  return task;
}

function renameTrack(id, name, callback) {
  request('/api/music/tracks/' + encodeURIComponent(id), 'PUT', { name: name }, callback);
}

function deleteTrack(id, callback) {
  request('/api/music/tracks/' + encodeURIComponent(id), 'DELETE', null, callback);
}

module.exports = {
  MUSIC_PORT: MUSIC_PORT,
  getBaseUrl: getBaseUrl,
  health: health,
  listTracks: listTracks,
  chooseAudio: chooseAudio,
  upload: upload,
  renameTrack: renameTrack,
  deleteTrack: deleteTrack
};
