/**
 * 阿克曼运动学计算 (ES5)
 * Ackermann 阿克曼转向小车运动学模型
 * ω = vx × tan(δ) / L
 * 
 * ROS2 标准约定：
 *   linear.x  > 0  前进, < 0 后退
 *   angular.z > 0  左转(逆时针), < 0 右转(顺时针)
 */

var DEFAULT_WHEELBASE = 0.1433;
var DEFAULT_STEER_LIMIT = 30;

function joystickToMotion(joyX, joyY, params) {
  params = params || {};
  var wheelbase = params.wheelbase || DEFAULT_WHEELBASE;
  var maxSpeed = params.maxSpeed || 1.5;
  var maxSteer = params.maxSteerAngle || DEFAULT_STEER_LIMIT;
  var speedLimit = params.currentSpeedLimit || maxSpeed;

  // 死区
  var deadzone = 0.08;
  var x = Math.abs(joyX) < deadzone ? 0 : joyX;
  var y = Math.abs(joyY) < deadzone ? 0 : joyY;

  // joyY 正=向上推=前进, joyX 正=向右推=右转
  var vx = y * speedLimit;
  // 转向角：joyX 正=右推=右转
  // ROS2标准：angular.z 负值=右转(顺时针)，所以 omega 取反
  var steer = x * maxSteer;

  var omega = 0;
  if (Math.abs(vx) > 0.02 && Math.abs(steer) > 0.5) {
    // 行驶中转向：ω = vx × tan(δ) / L，右转时 steer>0 但 angular.z 应为负
    omega = -vx * Math.tan(steer * Math.PI / 180) / wheelbase;
  } else if (Math.abs(vx) <= 0.02 && Math.abs(steer) > 0.5) {
    // 原地转向：右转(steer>0) → omega为负
    omega = -(steer / maxSteer) * 3.0;
  }

  return {
    vx: Math.max(-speedLimit, Math.min(speedLimit, vx)),
    steer: Math.max(-maxSteer, Math.min(maxSteer, steer)),
    omega: Math.max(-3.0, Math.min(3.0, omega))
  };
}

function dpadToMotion(direction, speedLimit) {
  speedLimit = speedLimit || 0.3;
  var wheelbase = DEFAULT_WHEELBASE;
  var steerAngle = 20;

  switch (direction) {
    case 'forward':
      return { vx: speedLimit, steer: 0, omega: 0 };
    case 'backward':
      return { vx: -speedLimit, steer: 0, omega: 0 };
    case 'left':
      // 左转：angular.z 正值(逆时针)
      return { vx: speedLimit * 0.6, steer: -steerAngle, omega: speedLimit * 0.6 * Math.tan(steerAngle * Math.PI / 180) / wheelbase };
    case 'right':
      // 右转：angular.z 负值(顺时针)
      return { vx: speedLimit * 0.6, steer: steerAngle, omega: -(speedLimit * 0.6 * Math.tan(steerAngle * Math.PI / 180) / wheelbase) };
    case 'forward-left':
      return { vx: speedLimit * 0.8, steer: -steerAngle, omega: speedLimit * 0.8 * Math.tan(steerAngle * Math.PI / 180) / wheelbase };
    case 'forward-right':
      return { vx: speedLimit * 0.8, steer: steerAngle, omega: -(speedLimit * 0.8 * Math.tan(steerAngle * Math.PI / 180) / wheelbase) };
    default:
      return { vx: 0, steer: 0, omega: 0 };
  }
}

module.exports = {
  joystickToMotion: joystickToMotion,
  dpadToMotion: dpadToMotion,
  DEFAULT_WHEELBASE: DEFAULT_WHEELBASE,
  DEFAULT_STEER_LIMIT: DEFAULT_STEER_LIMIT
};
