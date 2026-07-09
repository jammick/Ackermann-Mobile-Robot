// components/joystick/joystick.js
/**
 * 虚拟摇杆组件
 * 输出：-1~1 的 X/Y 偏移量
 * 优化：减小死区、无粘滞回弹、松手快速归零
 */

var DEADZONE = 0.05;

Component({
  properties: {
    size: { type: Number, value: 300 },
    knobSize: { type: Number, value: 100 },
    sensitivity: { type: Number, value: 1.0 },
    disabled: { type: Boolean, value: false }
  },

  data: {
    knobX: 0,
    knobY: 0,
    touching: false,
    joyX: 0,
    joyY: 0
  },

  lifetimes: {
    attached: function() {
      this._centerX = 0;
      this._centerY = 0;
      this._maxRadius = 0;
      this._springTimer = null;
    }
  },

  methods: {
    _initPosition: function() {
      var self = this;
      if (this._inited) return;
      var query = this.createSelectorQuery();
      query.select('.joystick-area').boundingClientRect(function(rect) {
        if (!rect) return;
        self._centerX = rect.left + rect.width / 2;
        self._centerY = rect.top + rect.height / 2;
        self._maxRadius = rect.width / 2 * 0.82;
        self._inited = true;
      }).exec();
    },

    onTouchStart: function(e) {
      if (this.data.disabled) return;
      this._initPosition();
      // 停止回弹动画
      if (this._springTimer) { clearInterval(this._springTimer); this._springTimer = null; }
      this.setData({ touching: true });
      this._handleTouch(e.touches[0]);
    },

    onTouchMove: function(e) {
      if (this.data.disabled || !this.data.touching) return;
      this._handleTouch(e.touches[0]);
    },

    onTouchEnd: function() {
      if (this.data.disabled) return;
      this.setData({ touching: false, joyX: 0, joyY: 0 });
      // 立即发送归零信号
      this.triggerEvent('change', { x: 0, y: 0 });
      // 弹性回弹动画
      this._springBack();
    },

    _springBack: function() {
      var self = this;
      var kx = this.data.knobX;
      var ky = this.data.knobY;
      if (this._springTimer) clearInterval(this._springTimer);

      this._springTimer = setInterval(function() {
        kx = kx * 0.4;
        ky = ky * 0.4;
        if (Math.abs(kx) < 0.5 && Math.abs(ky) < 0.5) {
          clearInterval(self._springTimer);
          self._springTimer = null;
          self.setData({ knobX: 0, knobY: 0 });
          return;
        }
        self.setData({ knobX: kx, knobY: ky });
      }, 16);
    },

    _handleTouch: function(touch) {
      var dx = touch.clientX - this._centerX;
      var dy = touch.clientY - this._centerY;
      var dist = Math.sqrt(dx * dx + dy * dy);
      var clampedDist = Math.min(dist, this._maxRadius);
      var angle = Math.atan2(dy, dx);

      var knobX = Math.cos(angle) * clampedDist;
      var knobY = Math.sin(angle) * clampedDist;

      // joyY: 屏幕上推为正(前进), 下推为负(后退)
      var joyX = (knobX / this._maxRadius) * this.data.sensitivity;
      var joyY = -(knobY / this._maxRadius) * this.data.sensitivity;

      // 死区处理 - 用渐变过渡避免突变
      if (Math.abs(joyX) < DEADZONE) joyX = 0;
      else if (Math.abs(joyX) < DEADZONE * 2) joyX = joyX * (Math.abs(joyX) - DEADZONE) / (DEADZONE);

      if (Math.abs(joyY) < DEADZONE) joyY = 0;
      else if (Math.abs(joyY) < DEADZONE * 2) joyY = joyY * (Math.abs(joyY) - DEADZONE) / (DEADZONE);

      joyX = Math.max(-1, Math.min(1, joyX));
      joyY = Math.max(-1, Math.min(1, joyY));

      this.setData({ knobX: knobX, knobY: knobY, joyX: joyX, joyY: joyY });
      this.triggerEvent('change', { x: joyX, y: joyY });
    },

    reset: function() {
      if (this._springTimer) { clearInterval(this._springTimer); this._springTimer = null; }
      this.setData({ knobX: 0, knobY: 0, touching: false, joyX: 0, joyY: 0 });
    }
  }
});
