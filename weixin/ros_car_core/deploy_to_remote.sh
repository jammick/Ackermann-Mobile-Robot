#!/bin/bash
echo "This legacy deployment script is disabled. Use ../tools/release_r3plus.py."
exit 2
# 部署脚本：将本地修改同步到远程机器

REMOTE_USER="sunrise"
REMOTE_HOST="192.168.43.75"
REMOTE_PASSWORD="sunrise"
REMOTE_PATH="~/ros_car/src/yahboomcar_ctrl"

echo "开始同步文件到远程机器..."

# 1. 同步 nav2.launch.py
echo "1. 同步 nav2.launch.py"
scp launch/nav2.launch.py ${REMOTE_USER}@${REMOTE_HOST}:${REMOTE_PATH}/launch/

# 2. 同步 navigate_to_pose_bt.xml
echo "2. 同步 navigate_to_pose_bt.xml"
scp behavior_trees/navigate_to_pose_bt.xml ${REMOTE_USER}@${REMOTE_HOST}:${REMOTE_PATH}/behavior_trees/navigate_to_pose_w_replanning_and_recovery_ackermann.xml

# 3. 在远程机器上重新编译
echo "3. 重新编译..."
ssh ${REMOTE_USER}@${REMOTE_HOST} << 'EOF'
cd ~/ros_car
colcon build --packages-select yahboomcar_ctrl
source install/setup.bash
echo "编译完成"
EOF

echo ""
echo "====================================="
echo "同步完成！请按以下步骤操作："
echo "====================================="
echo ""
echo "1. 连接到远程机器："
echo "   ssh ${REMOTE_USER}@${REMOTE_HOST}"
echo ""
echo "2. 验证 WallEscape 是否在运行（在启动导航后）："
echo "   ros2 node list | grep wall_escape"
echo "   ros2 action list | grep backup"
echo ""
echo "3. 重启导航服务（如果已在运行）："
echo "   ros2 service call /stop_navigation std_srvs/srv/Trigger"
echo "   sleep 2"
echo "   ros2 service call /start_navigation std_srvs/srv/Trigger"
echo ""
echo "4. 测试脱困功能："
echo "   - 让小车前往一个被障碍物阻挡的目标点"
echo "   - 观察终端日志是否出现："
echo "     * 'WallEscape v5: ENTERED'"
echo "     * 'WallEscape sampled choice: vx=...'"
echo "   - 观察小车是否开始倒车或转向脱困"
echo ""
