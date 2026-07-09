// custom-tab-bar/index.js
Component({
  data: {
    selected: 0,
    list: [
      { pagePath: '/pages/home/home', text: '首页' },
      { pagePath: '/pages/control/control', text: '遥控' },
      { pagePath: '/pages/map/map', text: '地图' },
      { pagePath: '/pages/feature/feature', text: '功能' }
    ]
  },

  methods: {
    onTab: function(e) {
      var idx = e.currentTarget.dataset.index;
      var item = this.data.list[idx];
      wx.switchTab({ url: item.pagePath });
    }
  }
});
