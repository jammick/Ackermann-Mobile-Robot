/**
 * UDP 局域网设备发现 (ES5)
 * 
 * 发现方式：
 *   1. 主动探测：小程序向 9091 端口发送探测包 "R3PLUS_DISCOVER"
 *   2. 被动接收：监听小车返回的设备信息
 *   3. 兼容广播：同时监听小车定时广播
 *
 * 小车端 r3plus_manager 在 9091 端口：
 *   - 监听探测包并回复设备信息
 *   - 每 2 秒主动广播设备信息
 *   - 广播/回复格式: { "name":"ubuntu", "model":"展厅导览机器人", "ip":"192.168.3.183", "rosbridge_port":9090, "battery":71 }
 */

var ROBOT_PORT = 9091;        // 小车监听端口
var LISTEN_PORT = 19091;      // 小程序监听端口（避开与小车同端口）
var PROBE_MAGIC = 'R3PLUS_DISCOVER';
var SCAN_DURATION = 5000;     // 扫描时长 5 秒
var PROBE_INTERVAL = 1000;    // 每秒发一次探测

function Discovery() {
  this._udp = null;
  this._scanning = false;
  this._devices = {};
  this._scanTimer = null;
  this._probeTimer = null;
  this._onDeviceFound = null;
  this._onScanComplete = null;
}

/**
 * 设置发现设备回调
 * @param {Function} cb - function(device) 每发现一个设备调用一次
 */
Discovery.prototype.setOnDeviceFound = function(cb) {
  this._onDeviceFound = cb;
};

/**
 * 设置扫描完成回调
 * @param {Function} cb - function(deviceList) 扫描结束后调用
 */
Discovery.prototype.setOnScanComplete = function(cb) {
  this._onScanComplete = cb;
};

/**
 * 开始扫描局域网设备
 * @param {number} [duration] - 扫描时长(ms)，默认 5000
 */
Discovery.prototype.startScan = function(duration) {
  var self = this;
  if (this._scanning) return;
  this._scanning = true;
  this._devices = {};
  duration = duration || SCAN_DURATION;

  // 创建 UDP Socket
  try {
    this._udp = wx.createUDPSocket();
    // 监听不同端口，避免与小车端 9091 冲突
    this._udp.bind(LISTEN_PORT);
    this._udp.onMessage(function(res) {
      self._onUdpMessage(res);
    });
    this._udp.onError(function(err) {
      console.warn('[Discovery] UDP error:', err);
    });
  } catch (e) {
    console.warn('[Discovery] createUDPSocket failed:', e);
    this._scanning = false;
    if (this._onScanComplete) this._onScanComplete([]);
    return;
  }

  // 主动发送探测包（向广播地址 + 常见网段）
  this._sendProbe();

  // 定时重发探测
  this._probeTimer = setInterval(function() {
    self._sendProbe();
  }, PROBE_INTERVAL);

  // 扫描超时
  this._scanTimer = setTimeout(function() {
    self._stopScan();
  }, duration);
};

/**
 * 发送探测包到小车
 */
Discovery.prototype._sendProbe = function() {
  if (!this._udp) return;
  try {
    var msg = PROBE_MAGIC;
    var encoded = new TextEncoder().encode(msg);

    // 发到广播地址
    this._udp.send({
      address: '255.255.255.255',
      port: ROBOT_PORT,
      message: encoded
    });

    // 同时发到常见网段（兜底，部分路由器禁广播）
    var localIp = this._guessLocalIp();
    if (localIp) {
      var subnet = localIp.split('.').slice(0, 3).join('.');
      this._udp.send({
        address: subnet + '.255',
        port: ROBOT_PORT,
        message: encoded
      });
    }
  } catch (e) {
    // 忽略发送失败
  }
};

/**
 * 猜测本机 IP（从上次连接的设备 IP 推断网段）
 */
Discovery.prototype._guessLocalIp = function() {
  try {
    var storage = require('./storage');
    var last = storage.getLastDevice();
    if (last && last.ip) return last.ip;
  } catch (e) {}
  return null;
};

/**
 * 停止扫描
 */
Discovery.prototype._stopScan = function() {
  this._scanning = false;
  clearTimeout(this._scanTimer);
  clearInterval(this._probeTimer);

  if (this._udp) {
    try {
      this._udp.close();
    } catch (e) {}
    this._udp = null;
  }

  // 转为数组返回
  var list = [];
  for (var key in this._devices) {
    if (this._devices.hasOwnProperty(key)) {
      list.push(this._devices[key]);
    }
  }
  if (this._onScanComplete) this._onScanComplete(list);
};

/**
 * 手动停止扫描
 */
Discovery.prototype.stopScan = function() {
  this._stopScan();
};

/**
 * 是否正在扫描
 */
Discovery.prototype.isScanning = function() {
  return this._scanning;
};

/**
 * 处理收到的 UDP 消息
 */
Discovery.prototype._onUdpMessage = function(res) {
  try {
    // res.message 是 ArrayBuffer，需要解码
    var dataStr = '';
    if (typeof res.message === 'string') {
      dataStr = res.message;
    } else if (res.message instanceof ArrayBuffer) {
      var decoder = new TextDecoder('utf-8');
      dataStr = decoder.decode(res.message);
    } else {
      return;
    }

    var device = JSON.parse(dataStr);
    if (!device || !device.ip) return;

    // 用 IP 作为唯一标识去重
    var key = device.ip;
    var isNew = !this._devices.hasOwnProperty(key);
    this._devices[key] = {
      name: device.name || '未知设备',
      model: device.model || '未知型号',
      ip: device.ip,
      rosbridgePort: device.rosbridge_port || 9090,
      battery: device.battery || 0
    };

    // 每发现新设备触发回调
    if (isNew && this._onDeviceFound) {
      this._onDeviceFound(this._devices[key]);
    }
  } catch (e) {
    // 解析失败忽略
  }
};

/**
 * 获取已发现的设备列表
 */
Discovery.prototype.getDevices = function() {
  var list = [];
  for (var key in this._devices) {
    if (this._devices.hasOwnProperty(key)) {
      list.push(this._devices[key]);
    }
  }
  return list;
};

module.exports = new Discovery();
