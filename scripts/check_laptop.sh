#!/usr/bin/env bash
# Week 1 Laptop Diagnostics — TurtleBot3 Burger (ROS 2 Humble)

echo "=== 1. OS & Kernel ==="
lsb_release -ds 2>/dev/null || grep PRETTY_NAME /etc/os-release
uname -r

echo ""
echo "=== 2. ROS 2 Environment ==="
if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"   # workspace of this copy
if [ -f "$WS_DIR/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$WS_DIR/install/setup.bash"
fi

echo "ROS_DISTRO:       ${ROS_DISTRO:-<UNSET>}"
echo "ROS_DOMAIN_ID:    ${ROS_DOMAIN_ID:-<UNSET>}"
echo "TURTLEBOT3_MODEL: ${TURTLEBOT3_MODEL:-<UNSET>}"
echo "RMW_IMPL:         ${RMW_IMPLEMENTATION:-<default>}"

echo ""
echo "=== 3. Required Packages ==="
for pkg in turtlebot3_teleop turtlebot3_gazebo turtlebot3_navigation2 nav2_bringup nav2_mppi_controller slam_toolbox rviz2; do
    if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        echo "  [OK]      $pkg"
    else
        echo "  [MISSING] $pkg"
    fi
done

echo ""
echo "=== 4. Network & Clock Sync ==="
hostname -I
timedatectl status 2>/dev/null | grep -E "Local time|Universal time|System clock synchronized|NTP service" || date -u
echo "UTC epoch: $(date -u +%s)"

echo ""
echo "=== 5. Quick Week 1 Sim Commands ==="
echo "  Terminal 1 (Sim):      ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py"
echo "  Terminal 2 (Keyboard): ros2 run turtlebot3_teleop teleop_keyboard"
echo "  Real robot check:      ros2 topic list   # expect /scan, /odom, /cmd_vel"
echo "  RViz live scan:        rviz2             # Fixed Frame: base_scan or odom, Add LaserScan -> /scan"
